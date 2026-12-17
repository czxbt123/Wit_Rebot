from pathlib import Path
from xml.etree import ElementTree as ET

import pytest

from backend.services.active_robot_model import (
    active_urdf, update_accessory_configuration, accessory_configuration,
)


ROOT = Path(__file__).resolve().parents[2]
SOURCE_URDF = ROOT / "WIT_description/urdf"


def _model(tmp_path, camera, rings, handle):
    description = tmp_path / "WIT_description"
    urdf = description / "urdf"
    urdf.mkdir(parents=True)
    (urdf / "Wit_Rebot_HT.xacro").write_text(
        (SOURCE_URDF / "Wit_Rebot_HT.xacro").read_text(encoding="utf-8"),
        encoding="utf-8",
    )
    name = "Wit_Rebot_HT_accessories.yaml"
    (urdf / name).write_bytes((SOURCE_URDF / name).read_bytes())
    configs = tmp_path / "configs"
    configs.mkdir()
    (configs / "active.yaml").write_text("product: WIT_REBOT_HT_V1\n")
    update_accessory_configuration(description, {
        "camera": camera,
        "finger_rings": {"enabled": rings},
        "handle": {"enabled": handle},
    })
    return ET.fromstring(active_urdf(description))


def _links(root):
    return {link.get("name") for link in root.findall("link")}


def test_web_xacro_can_disable_all_accessories(tmp_path):
    root = _model(
        tmp_path,
        {"enabled": 0, "model": "gemini_pro_plus"},
        rings=0,
        handle=0,
    )
    assert "camera_link" not in _links(root)
    assert "left_finger_ring" not in _links(root)
    assert "right_finger_ring" not in _links(root)
    assert "handle" not in _links(root)


def test_web_xacro_uses_d405_rings_and_handle(tmp_path):
    root = _model(
        tmp_path,
        {"enabled": 1, "model": "realsense_d405"},
        rings=1,
        handle=1,
    )
    assert {"camera_link", "left_finger_ring", "right_finger_ring", "handle"} <= _links(root)
    meshes = {mesh.get("filename") for mesh in root.iter("mesh")}
    assert any("realsense_d405" in mesh for mesh in meshes)


def test_accessory_update_preserves_cad_and_refreshes_cached_model(tmp_path):
    _model(tmp_path, {"enabled": 1, "model": "realsense_d405"}, 0, 0)
    description = tmp_path / "WIT_description"
    path = description / "urdf/Wit_Rebot_HT_accessories.yaml"
    before = path.read_bytes()
    selection = accessory_configuration(description)
    selection["camera"]["model"] = "unknown"
    with pytest.raises(ValueError):
        update_accessory_configuration(description, selection)
    assert before == path.read_bytes()
    selection["camera"]["model"] = "gemini_305"
    update_accessory_configuration(description, selection)
    assert path.read_bytes() == before.replace(b"model: realsense_d405", b"model: gemini_305", 1)
    xml = active_urdf(description)
    assert "gemini_305_placeholder.stl" in xml
    assert "realsense_d405" not in xml
