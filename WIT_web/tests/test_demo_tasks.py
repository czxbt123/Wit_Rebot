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
        self.gripper_supported = True
        self.gripper_start_response = {
            "active": False,
            "grasp_result": "HELD",
            "error": "",
            "grasp_measured_position_rad": 0.58,
            "grasp_torque_nm": 0.23,
            "grasp_unmet_criteria": [],
        }
        self.gripper_response = {
            "active": False,
            "grasp_result": "idle",
            "error": "",
        }
        self.releases = 0

    def release_arm(self):
        self.releases += 1
        return self.motors()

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
        if command == "GRIPPER GRASP STATUS":
            if not self.gripper_supported:
                raise RuntimeError("unknown witd RPC method")
            return {"ok": True, "gripper": dict(self.gripper_response)}
        if command.startswith("GRIPPER GRASP START "):
            if not self.gripper_supported:
                raise RuntimeError("unknown witd RPC method")
            self.gripper_response = dict(self.gripper_start_response)
            return {"ok": True, "gripper": dict(self.gripper_response)}
        if command == "GRIPPER GRASP STOP":
            self.gripper_response = {
                **self.gripper_response,
                "active": False,
                "grasp_result": "STOPPED",
            }
            return {"ok": True, "gripper": dict(self.gripper_response)}
        raise AssertionError(command)

    def motors(self):
        return [{"motor_id": 1, "position": 0.12, "enabled_hint": False}]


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


class FakeCamera:
    def __init__(self, repository):
        self.repository = repository
        self.previewing = True
        self.device = "orbbec-sdk://test"
        self.stops = 0
        self.starts = []

    def status(self):
        return {
            "previewing": self.previewing,
            "selected_device": self.device,
        }

    async def stop(self):
        self.previewing = False
        self.stops += 1
        return self.status()

    async def start(self, device):
        self.previewing = True
        self.starts.append(device)
        return self.status()


class FailingResumeCamera(FakeCamera):
    async def start(self, device):
        self.starts.append(device)
        raise RuntimeError("uvc device busy")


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


def test_banana_demo_reuses_ros_lease_blocks_ui_and_restores_camera(tmp_path):
    async def exercise():
        records = tmp_path / "WIT_vision/graspnet/records"
        work = records / "banana_test"
        work.mkdir(parents=True)
        controller, ros = FakeController(), FakeRos()
        ros.executing = False
        ros.follow = False
        calls = []

        async def reserve(session_id):
            assert session_id == ros.session_id
            calls.append("reserve")
            ros.allowed = False
            return ros.status()

        async def demo_move(session_id, positions, speed, gripper=None):
            calls.append(("move", session_id, positions, speed, gripper))
            return ros.status()

        async def finish(session_id, *, safe_home):
            calls.append(("finish", session_id, safe_home))
            ros.allowed = False
            ros.enabled = False
            return ros.status()

        ros.reserve_demo = reserve
        ros.demo_move = demo_move
        ros.finish_demo = finish
        camera = FakeCamera(tmp_path)
        service = DemoTaskService(controller, ros, camera)

        started = await service.start_banana(ros.session_id, str(work), True)
        assert started["task"]["kind"] == "banana"
        assert service.motion_conflict and camera.stops == 1
        assert calls == ["reserve"]

        await service.banana_stage(ros.session_id, "pregrasp")
        await service.banana_move(ros.session_id, [0.1] * 6, 0.2)
        grasped = await service.banana_grasp(ros.session_id, "soft", 0.3)
        assert grasped["grasp_result"] == "HELD"
        assert controller.commands[-2:] == [
            "GRIPPER GRASP STATUS",
            "GRIPPER GRASP START soft 0.3",
        ]
        stopped = await service.finish_banana(ros.session_id, safe_home=True)
        assert stopped["task"]["kind"] == "idle"
        assert not service.motion_conflict and not ros.allowed and not ros.enabled
        assert camera.starts == [camera.device]
        assert calls[-1] == ("finish", ros.session_id, True)

    asyncio.run(exercise())


def test_banana_demo_requires_live_feedback_authorization_and_safety(tmp_path):
    async def exercise():
        work = tmp_path / "WIT_vision/graspnet/records/banana_test"
        work.mkdir(parents=True)
        controller, ros = FakeController(), FakeRos()
        ros.executing = False
        ros.follow = False
        service = DemoTaskService(controller, ros, FakeCamera(tmp_path))
        with pytest.raises(DemoSafetyError, match="工作区"):
            await service.start_banana(ros.session_id, str(work), False)
        ros.allowed = False
        with pytest.raises(DemoSafetyError, match="授权"):
            await service.start_banana(ros.session_id, str(work), True)
        ros.allowed = True
        ros.feedback_valid = False
        with pytest.raises(DemoSafetyError, match="反馈"):
            await service.start_banana(ros.session_id, str(work), True)

    asyncio.run(exercise())


def test_banana_failure_keeps_primary_error_separate_from_camera_resume(tmp_path):
    async def exercise():
        records = tmp_path / "WIT_vision/graspnet/records"
        work = records / "banana_failure"
        work.mkdir(parents=True)
        controller, ros = FakeController(), FakeRos()
        ros.executing = False
        ros.follow = False

        async def reserve(_session_id):
            ros.allowed = False
            return ros.status()

        async def finish(_session_id, *, safe_home):
            assert not safe_home
            return ros.status()

        ros.reserve_demo = reserve
        ros.finish_demo = finish
        controller.gripper_start_response = {
            "active": False,
            "grasp_result": "TIMEOUT",
            "error": "",
            "grasp_target_position_rad": 0.42,
            "grasp_measured_position_rad": 0.47,
            "grasp_velocity_rad_s": 0.01,
            "grasp_torque_nm": 0.08,
            "grasp_closure_travel_rad": 0.75,
            "grasp_unmet_criteria": ["torque_rise"],
        }
        camera = FailingResumeCamera(tmp_path)
        service = DemoTaskService(controller, ros, camera)

        await service.start_banana(ros.session_id, str(work), True)
        with pytest.raises(RosUnavailableError, match="torque_rise"):
            await service.banana_grasp(ros.session_id, "soft", 0.3)
        result = await service.finish_banana(ros.session_id, safe_home=False)
        task = result["task"]
        assert task["primary_error"].startswith("J7 未确认夹持")
        assert task["error"] == task["primary_error"]
        assert task["camera_resume_error"] == (
            "普通相机预览恢复失败: uvc device busy"
        )

    asyncio.run(exercise())


def test_banana_grasp_rejects_old_witd_instead_of_using_ros_stream(tmp_path):
    async def exercise():
        work = tmp_path / "WIT_vision/graspnet/records/banana_old_witd"
        work.mkdir(parents=True)
        controller, ros = FakeController(), FakeRos()
        controller.gripper_supported = False
        ros.executing = False
        ros.follow = False

        async def reserve(_session_id):
            ros.allowed = False
            return ros.status()

        ros.reserve_demo = reserve
        service = DemoTaskService(controller, ros, FakeCamera(tmp_path))
        with pytest.raises(DemoSafetyError, match="包含 GRIPPER GRASP RPC"):
            await service.start_banana(ros.session_id, str(work), True)
        assert not service._native_gripper_active

    asyncio.run(exercise())


def test_banana_finish_stops_active_native_gripper(tmp_path):
    async def exercise():
        work = tmp_path / "WIT_vision/graspnet/records/banana_cancel"
        work.mkdir(parents=True)
        controller, ros = FakeController(), FakeRos()
        controller.gripper_start_response = {
            "active": True,
            "grasp_result": "running",
            "error": "",
            "grasp_measured_position_rad": 1.0,
            "grasp_torque_nm": 0.02,
            "grasp_unmet_criteria": ["minimum_travel"],
        }
        ros.executing = False
        ros.follow = False

        async def reserve(_session_id):
            ros.allowed = False
            return ros.status()

        async def finish(_session_id, *, safe_home):
            assert not safe_home
            return ros.status()

        ros.reserve_demo = reserve
        ros.finish_demo = finish
        service = DemoTaskService(controller, ros, FakeCamera(tmp_path))
        await service.start_banana(ros.session_id, str(work), True)
        grasp = asyncio.create_task(
            service.banana_grasp(ros.session_id, "soft", 0.3)
        )
        for _ in range(100):
            if any(command.startswith("GRIPPER GRASP START")
                   for command in controller.commands):
                break
            await asyncio.sleep(0.001)
        await service.finish_banana(ros.session_id, safe_home=False)
        with pytest.raises(RosUnavailableError, match="会话已结束"):
            await grasp
        assert "GRIPPER GRASP STOP" in controller.commands
        assert not service._native_gripper_active

    asyncio.run(exercise())
