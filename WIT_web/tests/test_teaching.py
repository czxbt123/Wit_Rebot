import asyncio

import pytest

from backend.services.ros_control import RosConflictError
from backend.services.teaching import TeachingPlayback


class FakeRosControl:
    def __init__(self):
        self.session_id = "a" * 32
        self.moves = []
        self.stops = 0
        self.executing = False
        self.allowed = True

    def owns(self, session_id):
        return session_id == self.session_id

    def status(self, session_id):
        return {
            "control_allowed": self.allowed,
            "control_ready": True,
            "executing": self.executing,
            "follow_active": False,
            "state": "executing" if self.executing else "control_ready",
            "error": None,
        }

    async def move(self, session_id, positions, velocity_scaling, gripper):
        self.moves.append((list(positions), velocity_scaling, gripper))
        self.executing = True
        asyncio.get_running_loop().call_later(0.01, setattr, self, "executing", False)

    async def stop(self, session_id, tolerate_idle=False):
        self.stops += 1
        self.executing = False
        self.allowed = False


def test_teaching_replays_every_point_and_repeat_in_order():
    async def exercise():
        ros = FakeRosControl()
        playback = TeachingPlayback(ros)
        points = [[0.1] * 6, [0.2] * 6]
        status = playback.start(ros.session_id, points, repeats=2, velocity_scaling=0.25)
        assert status["state"] == "starting" and status["active"]
        await playback._task
        assert playback.status()["state"] == "completed"
        assert [move[0] for move in ros.moves] == [points[0], points[1], points[0], points[1]]
        assert all(move[1:] == (0.25, None) for move in ros.moves)

    asyncio.run(exercise())


def test_teaching_stop_requests_ros_safe_stop_and_revokes_motion_authorization():
    async def exercise():
        ros = FakeRosControl()
        playback = TeachingPlayback(ros)
        playback.start(ros.session_id, [[0.1] * 6], repeats=3, velocity_scaling=0.2)
        while not ros.executing:
            await asyncio.sleep(0)
        status = await playback.stop(ros.session_id)
        assert status["state"] == "stopped"
        assert ros.stops == 1
        assert not ros.allowed

    asyncio.run(exercise())


def test_teaching_requires_current_authorized_ros_lease():
    ros = FakeRosControl()
    playback = TeachingPlayback(ros)
    with pytest.raises(RosConflictError, match="不存在"):
        playback.start("b" * 32, [[0.0] * 6], 1, 0.2)
    ros.allowed = False
    with pytest.raises(RosConflictError, match="使能"):
        playback.start(ros.session_id, [[0.0] * 6], 1, 0.2)
