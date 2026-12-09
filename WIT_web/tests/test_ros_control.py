import asyncio
from pathlib import Path
import sys
import time
import pytest
from pydantic import ValidationError
import app
from backend.services.ros_control import (
    DEMO_SAFE_HOME_VELOCITY_SCALING,
    FEEDBACK_TIMEOUT,
    HEARTBEAT_TIMEOUT,
    RosConflictError,
    RosControlSession,
    RosUnavailableError,
)
from backend.services.motion_timing import cubic_segment_duration
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from backend.services.joint_mapping import map_named_joint_positions  # noqa: E402

JOINTS = [f"joint{i}" for i in range(1, 7)]
class FakeProcess:
    returncode = None

def owned_session(**status):
    session = RosControlSession()
    session._process, session._session_id = FakeProcess(), "a" * 32
    defaults = dict(state="connected", connected=True, ros_session=True,
        feedback_valid=True, feedback_stale=False, hardware_ready=True,
        motors_enabled=True, control_ready=True, control_allowed=False,
        motion_blocked=True, measured_positions=[0.0] * 6,
        safe_home_configured=True, safe_home_positions=[0.0] * 6,
        joint_limits={**{name: [-1.0, 1.0] for name in JOINTS}, "L_finger_joint": [0.0, 0.04]})
    defaults.update(status)
    session._status.update(defaults)
    session._last_feedback = time.monotonic()
    return session

def test_ros_domain_validation():
    assert app.RosConnectBody(domain_id="").domain_id is None
    assert app.RosConnectBody(domain_id=232).domain_id == 232
    with pytest.raises(ValidationError): app.RosConnectBody(domain_id=233)

def test_joint_feedback_mapping():
    assert map_named_joint_positions(JOINTS[:-1], [0] * 5, JOINTS) is None
    assert map_named_joint_positions(["joint4","joint2","joint6","joint1","joint5","joint3"],
        [4,2,6,1,5,3], JOINTS) == [1,2,3,4,5,6]

def test_ros_plugin_connect_is_read_only_and_enable_owns_hold():
    source = (Path(__file__).resolve().parents[2] /
        "WIT_ros2/workspaces/common/src/wit_runtime_ros2_control/src/system.cpp").read_text()
    initialize = source.split("RuntimeSystem::on_init", 1)[1].split("RuntimeSystem::on_activate", 1)[0]
    activate = source.split("RuntimeSystem::on_activate", 1)[1].split("RuntimeSystem::on_deactivate", 1)[0]
    assert '"HOLD "' not in initialize
    assert '"HOLD "' in activate

def test_stale_feedback_retains_last_frame_and_blocks_motion():
    measured = [0.1] * 6
    session = owned_session(control_allowed=True, motion_blocked=False, measured_positions=measured)
    session._follow_active = True
    session._follow_target = ([0.2] * 6, 0.2)
    session._last_feedback = time.monotonic() - FEEDBACK_TIMEOUT - .1
    status = session.status(session.session_id)
    assert status["feedback_stale"] and not status["feedback_valid"]
    assert status["motion_blocked"] and not status["control_allowed"]
    assert status["measured_positions"] == measured
    assert not session._follow_active and session._follow_target is None


def test_authenticated_status_poll_renews_browser_lease():
    session = owned_session()
    previous = time.monotonic() - HEARTBEAT_TIMEOUT + 1.0
    session._last_heartbeat = previous
    assert session.status(session.session_id)["control_lease_valid"]
    assert session._last_heartbeat > previous
    assert HEARTBEAT_TIMEOUT == 10.0


def test_status_rejects_a_stale_browser_session(monkeypatch):
    monkeypatch.setattr(app, "ros_control", owned_session())
    with pytest.raises(app.HTTPException) as error:
        asyncio.run(app.ros_status("b" * 32))
    assert error.value.status_code == 409

def test_enabled_but_unauthorized_is_rejected():
    session = owned_session()
    with pytest.raises(RosConflictError, match="未勾选"):
        asyncio.run(session.move(session.session_id, [0.0] * 6, .2))

def test_authorized_motion_only_sends_on_explicit_call():
    session, commands = owned_session(control_allowed=True, motion_blocked=False), []
    async def send(command): commands.append(command)
    session._send = send
    assert commands == []
    asyncio.run(session.move(session.session_id, [0.2] * 6, .2))
    assert [item["command"] for item in commands] == ["move"]


def test_authorized_gripper_only_move_does_not_send_an_arm_target():
    session, commands = owned_session(control_allowed=True, motion_blocked=False), []

    async def send(command):
        commands.append(command)

    session._send = send
    asyncio.run(session.move(session.session_id, None, .2, .02))
    assert commands == [{
        "command": "move", "positions": None,
        "velocity_scaling": .2, "gripper_position": .02,
    }]


def test_terminal_demo_converts_web_authorization_to_internal_ros_lease():
    session = owned_session(control_allowed=True, motion_blocked=False)
    commands = []

    async def send(command):
        commands.append(command)
        if command["command"] == "demo_move":
            session._status.update(executing=False, error=None)

    session._send = send

    async def exercise():
        status = await session.reserve_demo(session.session_id)
        assert status["motion_blocked"] and not status["control_allowed"]
        with pytest.raises(RosConflictError, match="未勾选"):
            await session.move(session.session_id, [0.1] * 6, 0.2)
        result = await session.demo_move(
            session.session_id, [0.1] * 6, 0.2
        )
        assert result["feedback_valid"]

    asyncio.run(exercise())
    assert commands == [{
        "command": "demo_move", "positions": [0.1] * 6,
        "velocity_scaling": 0.2, "gripper_position": None,
    }]


def test_demo_cubic_timing_respects_half_radian_physical_limit():
    # A zero-velocity cubic peaks at 1.5x average velocity.  Moving one radian
    # at the active 0.5 rad/s runtime limit therefore requires three seconds.
    assert cubic_segment_duration([1.0], [0.0], [0.5], 1.0) == pytest.approx(3.0)
    assert cubic_segment_duration([1.0], [0.0], [0.5], 0.5) == pytest.approx(6.0)


def test_terminal_demo_gripper_requires_confirmed_contact():
    session = owned_session(control_allowed=True, motion_blocked=False)

    async def operation(name, timeout=0, **fields):
        assert name == "gripper_grasp"
        assert fields == {"grip": "soft", "minimum_travel_rad": 0.3}
        return {"ok": True, "grasp_result": "HELD"}

    session._run_operation = operation

    async def exercise():
        await session.reserve_demo(session.session_id)
        result = await session.demo_gripper_grasp(
            session.session_id, "soft", 0.3
        )
        assert result["grasp_result"] == "HELD"

    asyncio.run(exercise())


def test_terminal_demo_gripper_failure_preserves_last_feedback_and_unmet_gate():
    session = owned_session(control_allowed=True, motion_blocked=False)
    diagnostic = {
        "ok": True,
        "grasp_result": "TIMEOUT",
        "grasp_target_position_rad": 0.42,
        "grasp_measured_position_rad": 0.47,
        "grasp_velocity_rad_s": 0.01,
        "grasp_torque_nm": 0.08,
        "grasp_closure_travel_rad": 0.75,
        "grasp_unmet_criteria": ["torque_rise", "target_lag"],
    }

    async def operation(_name, timeout=0, **_fields):
        return dict(diagnostic)

    session._run_operation = operation

    async def exercise():
        await session.reserve_demo(session.session_id)
        with pytest.raises(RosUnavailableError, match="torque_rise") as error:
            await session.demo_gripper_grasp(session.session_id, "soft", 0.3)
        assert error.value.details == diagnostic

    asyncio.run(exercise())


def test_gripper_http_failure_keeps_structured_diagnostics():
    error = RosUnavailableError(
        "J7 TIMEOUT",
        details={
            "ok": True,
            "grasp_result": "TIMEOUT",
            "grasp_target_position_rad": 0.4,
            "grasp_measured_position_rad": 0.46,
            "grasp_unmet_criteria": ["torque_rise"],
        },
    )
    response = app._demo_http_error(error)
    assert response.status_code == 503
    assert response.detail["ok"] is False
    assert response.detail["error"] == "J7 TIMEOUT"
    assert response.detail["grasp_target_position_rad"] == 0.4
    assert response.detail["grasp_unmet_criteria"] == ["torque_rise"]


def test_terminal_demo_abort_stops_and_holds_without_disabling():
    session = owned_session(
        control_allowed=True, motion_blocked=False, executing=True,
    )
    commands = []
    operations = []

    async def send(command):
        commands.append(command)

    async def operation(name, timeout=0, **fields):
        operations.append(name)
        return {"motors_enabled": False}

    session._send = send
    session._run_operation = operation

    async def exercise():
        await session.reserve_demo(session.session_id)
        # Simulate a segment in flight when Ctrl+C/session shutdown arrives.
        session._status["executing"] = True
        status = await session.finish_demo(session.session_id, safe_home=False)
        assert status["motors_enabled"]
        assert status["motion_blocked"] and not status["control_allowed"]

    asyncio.run(exercise())
    assert commands == [{"command": "stop"}, {"command": "stop"}]
    assert operations == []


def test_terminal_demo_success_uses_one_normal_speed_home_then_disables():
    session = owned_session(control_allowed=True, motion_blocked=False)
    commands = []
    operations = []

    async def send(command):
        commands.append(command)
        if command["command"] == "demo_move":
            session._status.update(executing=False, error=None)

    async def operation(name, timeout=0, **_fields):
        operations.append(name)
        return {
            "motors_enabled": False,
            "control_ready": False,
            "hardware_ready": True,
        }

    session._send = send
    session._run_operation = operation

    async def exercise():
        await session.reserve_demo(session.session_id)
        result = await session.finish_demo(session.session_id, safe_home=True)
        assert not result["motors_enabled"]
        assert result["motion_blocked"]

    asyncio.run(exercise())
    assert DEMO_SAFE_HOME_VELOCITY_SCALING == 1.0
    assert commands == [{
        "command": "demo_move",
        "positions": [0.0] * 6,
        "velocity_scaling": 1.0,
        "gripper_position": None,
    }]
    assert operations == ["disable"]


def test_live_follow_coalesces_to_latest_target_and_stop_preserves_authorization():
    session = owned_session(control_allowed=True, motion_blocked=False)
    commands = []
    release = asyncio.Event()

    async def send(command):
        commands.append(command)

    async def parked_worker():
        await release.wait()

    session._send = send
    session._follow_worker = parked_worker

    async def exercise():
        await session.follow(session.session_id, [0.1] * 6, 0.2)
        await session.follow(session.session_id, [0.2] * 6, 0.3)
        assert session._follow_target == ([0.2] * 6, 0.3)
        assert session.status(session.session_id)["follow_pending"]
        status = await session.stop_follow(session.session_id)
        release.set()
        await asyncio.sleep(0)
        assert status["control_allowed"]
        assert not status["motion_blocked"]

    asyncio.run(exercise())
    assert commands == [{"command": "follow_stop"}]


def test_live_follow_worker_streams_without_waiting_for_moveit_completion():
    session = owned_session(control_allowed=True, motion_blocked=False)
    commands = []

    async def send(command):
        commands.append(command)

    session._send = send

    async def exercise():
        await session.follow(session.session_id, [0.1] * 6, 0.4)
        for _ in range(20):
            if commands:
                break
            await asyncio.sleep(0.01)
        assert commands[0]["command"] == "follow"
        assert commands[0]["positions"] == [0.1] * 6
        assert session._follow_active
        await session.stop_follow(session.session_id)

    asyncio.run(exercise())
    assert commands[-1] == {"command": "follow_stop"}


def test_live_follow_reuses_manual_safety_gates():
    session = owned_session(control_allowed=False, motion_blocked=True)
    with pytest.raises(RosConflictError, match="未勾选"):
        asyncio.run(session.follow(session.session_id, [0.1] * 6, 0.2))


def test_motion_abort_keeps_authorization_when_control_path_is_healthy():
    session = owned_session(control_allowed=True, motion_blocked=False)
    message = {
        "state": "control_ready",
        "executing": False,
        "hardware_ready": True,
        "motors_enabled": True,
        "control_ready": True,
        "error": "arm MoveIt 规划或执行失败（错误码 -4）",
    }
    session._handle_motion_error(message)

    status = session.status(session.session_id)
    assert status["control_allowed"]
    assert status["web_control_authorized"]
    assert not status["motion_blocked"]
    assert status["error"] == message["error"]


def test_motion_abort_revokes_authorization_when_control_path_is_unhealthy():
    session = owned_session(control_allowed=True, motion_blocked=False)
    session._handle_motion_error({
        "state": "connected",
        "hardware_ready": True,
        "motors_enabled": True,
        "control_ready": False,
        "error": "trajectory controller unavailable",
    })

    status = session.status(session.session_id)
    assert not status["control_allowed"]
    assert not status["web_control_authorized"]
    assert status["motion_blocked"]


def test_enable_is_separate_and_feedback_gated():
    session, operations = owned_session(motors_enabled=False), []
    async def operation(name, timeout=0):
        operations.append(name); return {"motors_enabled": True}
    session._run_operation = operation
    assert asyncio.run(session.enable(session.session_id))["motors_enabled"]
    assert operations == ["enable"]
    stale = owned_session(motors_enabled=False, feedback_valid=False)
    with pytest.raises(RosConflictError, match="实测反馈"):
        asyncio.run(stale.enable(stale.session_id))


def test_enable_allows_recovering_an_unconfigured_ros_component():
    session, operations = owned_session(
        hardware_ready=False,
        hardware_recoverable=True,
        hardware_state="unconfigured",
        motors_enabled=False,
        control_ready=False,
    ), []

    async def operation(name, timeout=0):
        operations.append(name)
        return {
            "hardware_ready": True,
            "hardware_recoverable": True,
            "hardware_state": "active",
            "motors_enabled": True,
        }

    session._run_operation = operation
    result = asyncio.run(session.enable(session.session_id))
    assert result["motors_enabled"]
    assert operations == ["enable"]


def test_ros_runtime_read_uses_existing_snapshot_boundary():
    root = Path(__file__).resolve().parents[2]
    bridge = (root / "WIT_web/backend/services/web_control.py").read_text()
    system = (root / "WIT_ros2/workspaces/common/src/"
              "wit_runtime_ros2_control/src/system.cpp").read_text()
    enable = bridge.split("def enable_hardware", 1)[1].split(
        "def disable_hardware", 1
    )[0]
    read = system.split("RuntimeSystem::read", 1)[1].split(
        "RuntimeSystem::write", 1
    )[0]
    assert "PRIMARY_STATE_UNCONFIGURED" in enable
    assert 'set_component_state(State.PRIMARY_STATE_INACTIVE, "inactive")' in enable
    assert 'request("SNAPSHOT", response)' in read
    assert "close_runtime()" in read

def test_disable_revokes_new_motion_before_operation():
    session, observed = owned_session(control_allowed=True, motion_blocked=False), []
    async def operation(name, timeout=0):
        observed.append((name, session._status["motion_blocked"], session._status["control_allowed"]))
        return {"motors_enabled": False, "control_ready": False}
    session._run_operation = operation
    asyncio.run(session.disable(session.session_id))
    assert observed == [("disable", True, False)]

def test_safe_disconnect_success_homes_then_closes():
    session, operations = owned_session(), []
    async def send(_command): pass
    async def operation(name, timeout=0):
        operations.append(name); return {"motors_enabled": False}
    async def terminate(error=None):
        session._process = None; session._session_id = None; session._status = session._empty_status()
    session._send, session._run_operation, session._terminate = send, operation, terminate
    asyncio.run(session.disconnect("a"*32, True, True, True))
    assert operations == ["safe_disconnect"] and not session.reserved

@pytest.mark.parametrize(("overrides","message"), [
    ({"safe_home_configured":False},"未配置"),
    ({"motors_enabled":False},"未使能"),
    ({"control_ready":False},"控制权"),
])
def test_safe_disconnect_precondition_failure_retains_session(overrides, message):
    session = owned_session(**overrides)
    with pytest.raises(RosConflictError, match=message):
        asyncio.run(session.disconnect(session.session_id, True, True, True))
    assert session.reserved

def test_safe_disconnect_execution_failure_retains_stage():
    session = owned_session()
    async def send(_command): pass
    async def operation(name, timeout=0):
        session._status["last_failure_stage"] = "feedback_confirmation"
        raise RosUnavailableError("实测关节未到位")
    session._send, session._run_operation = send, operation
    with pytest.raises(RosUnavailableError, match="未到位"):
        asyncio.run(session.disconnect(session.session_id, True, True, True))
    assert session.reserved
    assert session.status(session.session_id)["last_failure_stage"] == "feedback_confirmation"

def test_safe_disconnect_guard_prevents_heartbeat_watchdog_race():
    session, commands = owned_session(), []
    session._last_heartbeat = time.monotonic() - HEARTBEAT_TIMEOUT - 1.0
    session._disconnect_in_progress = True
    async def send(command): commands.append(command)
    session._send = send

    async def exercise():
        task = asyncio.create_task(session._watchdog())
        await asyncio.sleep(0.6)
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task

    asyncio.run(exercise())
    assert session.reserved
    assert commands == []

def test_non_user_disconnect_never_homes():
    session = owned_session()
    with pytest.raises(RosConflictError, match="用户主动断开"):
        asyncio.run(session.disconnect(session.session_id, False, True, True))

