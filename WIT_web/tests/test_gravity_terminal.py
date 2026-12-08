import importlib.util
from pathlib import Path

from backend.terminal import TerminalSession


ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ROOT / "WIT_commissioning/demos/01_Wit_rebot_gravity_compensation.py"


def load_gravity_module():
    spec = importlib.util.spec_from_file_location("gravity_terminal_demo", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def test_terminal_can_receive_only_the_current_ros_session_environment():
    plain = TerminalSession()
    controlled = TerminalSession(extra_environment={
        "WTZN_ROS_SESSION_ID": "a" * 32,
        "WTZN_WEB_ENDPOINT": "http://127.0.0.1:8088",
    })
    assert plain.extra_environment == {}
    assert controlled.extra_environment["WTZN_ROS_SESSION_ID"] == "a" * 32


def test_web_terminal_gravity_uses_demo_api_and_stops_on_interrupt(monkeypatch):
    gravity = load_gravity_module()
    calls = []

    def request(_endpoint, method, path, payload=None):
        calls.append((method, path, payload))
        if path.startswith("/api/demos/status"):
            return {"ros_connected": True, "feedback_valid": True,
                    "task": {"kind": "idle", "active": False}}
        if path == "/api/demos/gravity":
            return {"task": {"kind": "gravity", "mode": "damped", "active": True}}
        if path == "/api/demos/stop":
            return {"task": {"kind": "idle", "active": False}}
        raise AssertionError(path)

    class ImmediateStop:
        def is_set(self):
            return False

        def set(self):
            pass

        def wait(self, _timeout):
            return True

    monkeypatch.setattr(gravity, "_web_request", request)
    monkeypatch.setattr(gravity.threading, "Event", ImmediateStop)
    assert gravity.run_via_motion_studio(
        "a" * 32, "http://127.0.0.1:8088", [1, 2], "damped", False
    ) == 0
    assert calls[1] == (
        "POST", "/api/demos/gravity", {
            "session_id": "a" * 32,
            "mode": "damped",
            "motor_ids": [1, 2],
            "csv_enabled": False,
            "safety_confirmed": True,
        },
    )
    assert calls[-1] == (
        "POST", "/api/demos/stop", {"session_id": "a" * 32}
    )


def test_existing_witd_detection_is_loopback_only(monkeypatch):
    gravity = load_gravity_module()

    class Socket:
        def __enter__(self):
            return self

        def __exit__(self, *_args):
            return False

    monkeypatch.setattr(gravity.socket, "create_connection", lambda *_a, **_k: Socket())
    assert gravity._endpoint_is_listening("http://127.0.0.1:8765", 8765)
