import asyncio
from xml.etree import ElementTree as ET

import pytest
import yaml
from pydantic import ValidationError

from app import (
    ArmHoldBody,
    ArmMoveBody,
    MoveBody,
    canonical_panthera_urdf,
    official_config,
    official_description_files,
)
from pathlib import Path


def test_official_panthera_config_is_served_from_wit_profile():
    config = asyncio.run(official_config())
    assert config["robot_name"] == "Panthera-HT"
    assert config["supported_modes"] == ["position"]
    assert config["direct_control_modes"] == ["pos_vel"]
    assert "mit_gains" not in config
    assert [joint["name"] for joint in config["joints"]] == [
        "joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "gripper"
    ]
    assert config["joints"][0]["motor_model"] == "5047_36_2"
    assert [joint["velocity_max"] for joint in config["joints"]] == [1.0] * 7
    assert config["urdf_path"] == "/api/robot_description.urdf"


def test_web_direct_control_rejects_mit_requests():
    with pytest.raises(ValidationError):
        ArmHoldBody(mode="mit", safety_confirmed=True)
    with pytest.raises(ValidationError):
        ArmMoveBody(mode="mit", positions=[0.0] * 6, safety_confirmed=True)
    with pytest.raises(ValidationError):
        MoveBody(mode="mit", safety_confirmed=True)


def test_official_frontend_receives_only_panthera_assets():
    files = asyncio.run(official_description_files())["files"]
    assert any("Wit_Rebot_HT.urdf" in name for name in files)
    assert all("ReBot_Arm_DM" not in name for name in files)
    robot = ET.fromstring(canonical_panthera_urdf())
    relative_meshes = {m.attrib["filename"].removeprefix("package://wit_description_ros/") for m in robot.iter("mesh")}
    assert {url.removeprefix("/description/") for url in files.values() if url.startswith("/description/")} == relative_meshes
    assert all(path.startswith("meshes/Wit_Rebot_HT/") for path in relative_meshes)
    config = asyncio.run(official_config())
    assert ("camera_link" in {link.attrib["name"] for link in robot.findall("link")}) == config["accessories"]["camera"]["enabled"]
    assert config["end_effector_offset"] == float(robot.find("./joint[@name='tcp_joint']/origin").attrib["xyz"].split()[0])


def test_official_config_reports_the_active_accessories():
    config = asyncio.run(official_config())
    root = Path(__file__).resolve().parents[2]
    source = yaml.safe_load((root / "WIT_description/urdf/Wit_Rebot_HT_accessories.yaml").read_bytes())
    for part in ("camera", "finger_rings", "handle"):
        assert config["accessories"][part]["enabled"] is bool(source[part]["enabled"])
    assert config["accessories"]["camera"]["model"] == source["camera"]["model"]


def test_web_uses_the_canonical_gripper_and_tcp_chain():
    robot = ET.fromstring(canonical_panthera_urdf())
    joints = {joint.get("name"): joint for joint in robot.findall("joint")}
    assert joints["L_finger_joint"].find("parent").get("link") == "link6"
    assert joints["R_finger_joint"].find("parent").get("link") == "link6"
    assert joints["gripper_center_joint"].find("child").get("link") == "gripper_center"
    assert joints["tcp_joint"].find("child").get("link") == "tcp_link"


def test_official_model_graph_runs_inside_local_ros_framework():
    root = Path(__file__).resolve().parents[1]
    main = (root / "frontend/src/main.js").read_text(encoding="utf-8")
    connection = (root / "frontend/src/robot/RobotConnection.js").read_text(encoding="utf-8")
    baseline = (root / "README.md").read_text(encoding="utf-8")
    assert "ModelGraphView" in main and "MeasurementController" in main
    assert "import * as d3 from 'd3'" in main
    assert "/api/ros/connect" in connection and "/api/ros/move" in connection
    assert "b0ef69d03de38110431f944d7d68715ff8f732fa" in baseline


def test_connection_card_exposes_direct_and_ros_controls():
    root = Path(__file__).resolve().parents[1]
    html = (root / "frontend/index.html").read_text(encoding="utf-8")
    connection_ui = (root / "frontend/src/ui/ConnectionUI.js").read_text(encoding="utf-8")
    assert 'id="floating-connection-panel"' not in html
    assert 'id="server-url"' not in html
    assert 'id="connect-btn"' not in html
    assert 'id="disconnect-btn"' not in html
    create_ui = connection_ui.split("createUI()", 1)[1].split("setupCallbacks()", 1)[0]
    assert "this.createConnectionPanel();" in create_ui
    assert "this.createRosControls();" in create_ui
    assert "this.createTopBarIndicator();" in create_ui
    assert 'id="witd-address"' in connection_ui
    assert 'id="ros-connect-btn"' in connection_ui


def test_teaching_panel_auto_selects_target_or_feedback_and_uses_session_scoped_playback():
    root = Path(__file__).resolve().parents[1]
    html = (root / "frontend/index.html").read_text(encoding="utf-8")
    teaching = (root / "frontend/src/ui/TeachingUI.js").read_text(encoding="utf-8")
    assert 'id="toggle-teaching"' in html
    assert 'id="teaching-record"' in html
    assert 'id="teaching-play"' in html
    assert 'id="teaching-record-source"' not in html
    assert 'id="teaching-gravity-toggle"' in html
    assert 'id="teaching-count"' in html
    assert "this.sdkUI?.active ? 'measured' : 'target'" in teaching
    assert "this.targetProvider?.()" in teaching
    assert "measured_positions" in teaching
    assert "/api/teaching/playback" in teaching
    assert "session_id: this.connection.rosSessionId" in teaching


def test_managed_sdk_apps_replace_the_interactive_terminal():
    root = Path(__file__).resolve().parents[1]
    html = (root / "frontend/index.html").read_text(encoding="utf-8")
    sdk = (root / "frontend/src/ui/SdkUI.js").read_text(encoding="utf-8")
    backend = (root / "app.py").read_text(encoding="utf-8")
    assert 'id="toggle-sdk"' in html
    assert 'id="floating-sdk-panel"' in html
    assert 'id="sdk-script-list"' in html
    assert 'id="sdk-output"' in html
    assert 'id="sdk-run"' in html
    assert 'id="sdk-stop"' in html
    assert 'id="floating-terminal-panel"' not in html
    assert "/api/sdk/gravity/start" in sdk
    assert "/api/sdk/gravity/stop" in sdk
    assert '@app.websocket("/ws/terminal")' not in backend


def test_rendering_uses_one_fixed_balanced_configuration():
    root = Path(__file__).resolve().parents[1]
    html = (root / "frontend/index.html").read_text(encoding="utf-8")
    config = (root / "frontend/src/renderer/RenderQuality.js").read_text(encoding="utf-8")
    scene = (root / "frontend/src/renderer/SceneManager.js").read_text(encoding="utf-8")
    assert 'id="render-quality"' not in html
    assert "renderQuality" not in html
    assert "pixelRatioCap: 0.95" in config
    assert "shadowSize: 1024" in config
    assert "renderer.shadowMap.autoUpdate = false" in config
    assert "readRenderQuality" not in config
    assert "setRenderQuality" not in scene
