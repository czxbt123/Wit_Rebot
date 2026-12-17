import asyncio
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock

from fastapi import HTTPException
import pytest
import yaml

import app
from backend import local_runtime as local
from backend.local_runtime import LocalRuntime


@pytest.fixture
def repository(tmp_path, monkeypatch):
    config = tmp_path / "configs"
    config.mkdir()
    (config / "active.yaml").write_text(
        "product: WIT_REBOT_HT_V1\ndeployment: configs/deployment.yaml\n"
        "robot_profile: configs/robot.yaml\n"
    )
    (config / "robot.yaml").write_text("robot_model: WIT_REBOT_HT_V1\n")
    (config / "deployment.yaml").write_text(yaml.safe_dump({"runtime": {
        "executable": "bin/witd",
        "transport": {"type": "high_torque_sdk_serial", "vendor_config": "ht.yaml"},
    }}))
    accessories = Path("WIT_description/urdf/Wit_Rebot_HT_accessories.yaml")
    (tmp_path / accessories).parent.mkdir(parents=True)
    (tmp_path / accessories).write_bytes((local.launcher.PROJECT_ROOT / accessories).read_bytes())
    monkeypatch.setattr(local.launcher, "PROJECT_ROOT", tmp_path)
    monkeypatch.setattr(local.launcher, "ACTIVE_PATH", config / "active.yaml")
    monkeypatch.setattr(local.launcher, "_payload_snapshot", lambda payload: tmp_path / "payload")
    monkeypatch.setattr(local.launcher, "verify_witd", lambda path: tmp_path / path)
    return tmp_path


@pytest.mark.parametrize("camera", ["realsense_d405", "gemini_305", "gemini_pro_plus"])
def test_active_ht_payload_from_single_accessory_file(repository, camera):
    path = repository / "WIT_description/urdf/Wit_Rebot_HT_accessories.yaml"
    accessories = yaml.safe_load(path.read_bytes())
    accessories.update(camera={"enabled": 1, "model": camera},
                       finger_rings={"enabled": 0}, handle={"enabled": 0})
    path.write_text(yaml.safe_dump(accessories))
    command = LocalRuntime(repository).command()
    assert command[0] == str(repository / "bin/witd")
    assert float(command[command.index("--payload-mass-kg") + 1]) == accessories["camera_profiles"][camera]["mass_kg"]
    assert command[command.index("--payload-frame") + 1] == "camera_link"
    assert len(command[command.index("--payload-inertia-kg-m2") + 1].split(",")) == 9
    assert "--device" not in command


def test_wrong_product_does_not_launch(repository):
    (repository / "configs/active.yaml").write_text("product: WIT_REBOT_DM_V1\n")
    with pytest.raises(ValueError, match="HT"):
        LocalRuntime(repository).command()


def test_no_auto_start_for_remote_or_lightweight(repository, monkeypatch):
    monkeypatch.setenv("WTZN_WEB_ONLY", "0")
    with pytest.raises(ValueError):
        LocalRuntime(repository, "example.com:8765").start()
    with pytest.raises(RuntimeError, match="自定义端口"):
        LocalRuntime(repository, "127.0.0.1:18765").start()
    monkeypatch.setenv("WTZN_WEB_ONLY", "1")
    with pytest.raises(RuntimeError, match="轻量"):
        LocalRuntime(repository).start()


def test_stop_only_own_idle_process(repository, monkeypatch):
    runtime = LocalRuntime(repository)
    connection = MagicMock()
    monkeypatch.setattr(local.socket, "create_connection", connection)
    runtime.stop()
    connection.assert_not_called()
    sock = MagicMock()
    connection.return_value.__enter__.return_value = sock
    line = sock.makefile.return_value.__enter__.return_value.readline
    line.side_effect = [b'{"ok":false}', b'{"ok":true,"state":"stopping"}']
    process = runtime.process = Mock()
    process.poll.return_value = None
    runtime._owner_token = "a" * 64
    with pytest.raises(RuntimeError, match="保留"):
        runtime.stop()
    assert runtime.process is process
    process.wait.assert_not_called()
    runtime.stop()
    assert runtime.process is None
    sock.sendall.assert_called_with(b"SHUTDOWN_IDLE " + b"a" * 64 + b"\n")
    process.kill.assert_not_called()
    process.terminate.assert_not_called()


def test_web_does_not_launch_when_protocol_or_ownership_fails(monkeypatch):
    start = Mock()
    monkeypatch.setattr(app, "local_runtime", SimpleNamespace(start=start))
    monkeypatch.setattr(app, "controller", SimpleNamespace(connected=False, connect=Mock(side_effect=RuntimeError("invalid HELLO"))))
    with pytest.raises(HTTPException, match="invalid HELLO"):
        asyncio.run(app.connect_runtime(app.ConnectBody()))
    start.assert_not_called()


def test_config_change_blocked_before_writing_while_witd_busy(monkeypatch):
    update = Mock()
    monkeypatch.setattr(app, "update_accessory_configuration", update)
    monkeypatch.setattr(app.local_runtime, "prepare_configuration_change", Mock(side_effect=RuntimeError("busy")))
    with pytest.raises(HTTPException) as caught:
        asyncio.run(app.configure_web_accessories(app.AccessoryConfigurationBody(
            camera_model="gemini_305", camera_enabled=True, finger_rings_enabled=False, handle_enabled=False,
        )))
    assert caught.value.status_code == 409
    update.assert_not_called()


def test_motion_studio_is_control_only():
    routes = {route.path for route in app.app.routes}
    assert {"/api/connect", "/api/ros/connect", "/api/arm/path", "/api/sdk/demos"} <= routes
    assert not any(path.startswith(("/api/vision", "/api/demos/banana", "/ws/terminal")) for path in routes)
    status = asyncio.run(app.status())
    assert status["app_version"] == "0.8.0"
    assert status["ui_build"] and status["product"] == "WIT_REBOT_HT_V1"


def test_ros_reservation_blocks_direct_connection_even_without_feedback(monkeypatch):
    monkeypatch.setattr(app, "ros_control", SimpleNamespace(reserved=True))
    with pytest.raises(HTTPException) as caught:
        asyncio.run(app.connect(app.ConnectBody()))
    assert caught.value.status_code == 409


def test_connection_switch_requires_explicit_disconnect(monkeypatch):
    controller = SimpleNamespace(connected=True, channel="127.0.0.1:8765")
    monkeypatch.setattr(app, "controller", controller)
    with pytest.raises(HTTPException) as caught:
        asyncio.run(app.connect_runtime(app.ConnectBody(channel="127.0.0.1:18765")))
    assert caught.value.status_code == 409
