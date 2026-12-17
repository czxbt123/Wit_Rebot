import asyncio

import pytest
from fastapi import HTTPException

import app
from backend.services.demo_tasks import DemoSafetyError, DemoTaskService
from backend.services.ros_control import RosUnavailableError


def test_direct_sdk_gravity_reuses_connected_witd(monkeypatch):
    async def exercise():
        controller = FakeController()

        class Teaching:
            active = False

        monkeypatch.setattr(app, "controller", controller)
        monkeypatch.setattr(app, "teaching", Teaching())
        monkeypatch.setattr(app, "motion_request_lock", asyncio.Lock())
        started = await app.sdk_gravity_start(app.DirectGravityDemoBody(
            mode="damped", motor_ids=[1, 2, 3, 4, 5, 6],
            csv_enabled=True, safety_confirmed=True,
        ))
        assert started["task"]["active"] is True
        assert controller.commands[-1] == "DEMO START GRAVITY damped 1,2,3,4,5,6 1"
        status = await app.sdk_runtime_status()
        assert status["connection"] == "witd"
        assert status["motors"][0]["position"] == 0.12
        stopped = await app.sdk_gravity_stop()
        assert stopped["task"]["active"] is False
        assert controller.commands[-1] == "DEMO STOP disable"

    asyncio.run(exercise())


class FakeController:
    def __init__(self):
        self.connected = True
        self.current_task = {"kind": "idle", "active": False}
        self.commands = []
        self.enabled = False

    def rpc(self, command):
        self.commands.append(command)
        if command == "DEMO STATUS":
            return {"ok": True, "task": dict(self.current_task)}
        if command.startswith("DEMO START GRAVITY"):
            self.current_task = {
                "kind": "gravity", "mode": command.split()[3],
                "active": True, "result": "running", "error": "",
            }
            return {"ok": True, "task": dict(self.current_task)}
        if command == "DEMO STOP disable":
            self.current_task = {
                "kind": "idle", "active": False, "result": "stopped",
            }
            return {"ok": True, "task": dict(self.current_task)}
        raise AssertionError(command)

    def motors(self):
        return [{"motor_id": axis, "position": 0.12, "enabled_hint": self.enabled}
                for axis in range(1, 8)]


class FakeRos:
    def __init__(self):
        self.session_id = "a" * 32
        self.connected = True
        self.feedback_valid = True
        self.stale = False
        self.allowed = True
        self.enabled = True
        self.control_ready = True
        self.executing = True
        self.follow = True
        self.stops = 0
        self.disables = 0

    def owns(self, session_id):
        return self.connected and session_id == self.session_id

    def status(self, _session_id=None):
        return {
            "connected": self.connected,
            "feedback_valid": self.feedback_valid,
            "feedback_stale": self.stale,
            "measured_positions": [0.0] * 6,
            "control_allowed": self.allowed,
            "control_lease_valid": True,
            "motors_enabled": self.enabled,
            "control_ready": self.control_ready,
            "executing": self.executing,
            "follow_active": self.follow,
            "feedback_age_ms": 4,
            "error": None,
            "witd_endpoint": "127.0.0.1:8765",
        }

    async def stop(self, _session_id):
        self.stops += 1
        self.executing = False
        self.follow = False
        self.allowed = False
        return self.status()

    async def disable(self, _session_id):
        self.disables += 1
        self.enabled = False
        self.control_ready = False
        self.allowed = False
        return self.status()


def test_mock_gravity_start_stop_keeps_ros_and_leaves_motion_disabled():
    async def exercise():
        controller, ros = FakeController(), FakeRos()
        service = DemoTaskService(controller, ros)

        result = await service.start_gravity(
            ros.session_id, "damped", [1, 2, 3, 4, 5, 6], False, True
        )
        assert result["task"]["kind"] == "gravity"
        assert ros.stops == 1 and ros.disables == 1
        assert ros.connected and service.motion_conflict
        assert controller.commands[-1] == "DEMO START GRAVITY damped 1,2,3,4,5,6 0"

        stopped = await service.stop(ros.session_id)
        assert stopped["task"]["kind"] == "idle"
        assert ros.connected
        assert not ros.allowed and not ros.enabled and not ros.control_ready
        assert controller.commands[-1] == "DEMO STOP disable"

    asyncio.run(exercise())


@pytest.mark.parametrize("mode", ["free", "damped", "velocity_lock"])
def test_all_gravity_modes_use_existing_witd_rpc(mode):
    async def exercise():
        controller, ros = FakeController(), FakeRos()
        ros.executing = False
        ros.follow = False
        service = DemoTaskService(controller, ros)
        await service.start_gravity(ros.session_id, mode, [1], True, True)
        assert controller.commands[-1] == f"DEMO START GRAVITY {mode} 1 1"

    asyncio.run(exercise())


def test_safety_and_confirmed_disable_gate_start():
    async def exercise():
        controller, ros = FakeController(), FakeRos()
        service = DemoTaskService(controller, ros)
        with pytest.raises(DemoSafetyError, match="现场托住"):
            await service.start_gravity(ros.session_id, "free", [1], False, False)

        async def incomplete_disable(_session_id):
            ros.disables += 1
            return ros.status()

        ros.executing = False
        ros.follow = False
        ros.disable = incomplete_disable
        with pytest.raises(DemoSafetyError, match="未确认"):
            await service.start_gravity(ros.session_id, "free", [1], False, True)
        assert not any(c.startswith("DEMO START") for c in controller.commands)

    asyncio.run(exercise())


def test_mock_active_gravity_blocks_motion_follow_teaching_and_reauthorization(monkeypatch):
    class ActiveDemo:
        motion_conflict = True

    class NeverRos:
        async def move(self, *_args, **_kwargs):
            raise AssertionError("motion must be blocked before ROS")

        async def follow(self, *_args, **_kwargs):
            raise AssertionError("follow must be blocked before ROS")

        async def set_control_allowed(self, *_args, **_kwargs):
            raise AssertionError("authorization must be blocked before ROS")

    class Teaching:
        active = False

        def start(self, *_args, **_kwargs):
            raise AssertionError("playback must be blocked before teaching")

    async def exercise():
        monkeypatch.setattr(app, "demo_tasks", ActiveDemo())
        monkeypatch.setattr(app, "ros_control", NeverRos())
        monkeypatch.setattr(app, "teaching", Teaching())
        monkeypatch.setattr(app, "motion_request_lock", asyncio.Lock())
        session = "b" * 32

        calls = [
            app.ros_move(app.RosMoveBody(session_id=session, positions=(0,) * 6)),
            app.ros_follow(app.RosFollowBody(session_id=session, positions=(0,) * 6)),
            app.teaching_start(app.TeachingPlaybackBody(
                session_id=session, points=[(0,) * 6], repeats=1,
            )),
            app.ros_control_permission(app.RosControlPermissionBody(
                session_id=session, allowed=True, safety_confirmed=True,
            )),
        ]
        for call in calls:
            with pytest.raises(HTTPException) as caught:
                await call
            assert caught.value.status_code == 409

    asyncio.run(exercise())


def test_direct_gravity_never_releases_a_holding_arm(monkeypatch):
    controller = FakeController()
    controller.enabled = True
    monkeypatch.setattr(app, "controller", controller)
    monkeypatch.setattr(app, "motion_request_lock", asyncio.Lock())
    with pytest.raises(HTTPException) as error:
        asyncio.run(app.sdk_gravity_start(app.DirectGravityDemoBody(
            mode="damped", motor_ids=list(range(1, 7)), csv_enabled=False, safety_confirmed=True,
        )))
    assert error.value.status_code == 409
    assert controller.commands == ["DEMO STATUS"]
