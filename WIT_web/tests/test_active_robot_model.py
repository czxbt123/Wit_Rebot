from pathlib import Path
from xml.etree import ElementTree as ET

import yaml

from backend.services.active_robot_model import active_urdf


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
    config = yaml.safe_load(
        (SOURCE_URDF / "Wit_Rebot_HT_accessories.yaml").read_text(encoding="utf-8")
    )
    (urdf / "Wit_Rebot_HT_accessories.yaml").write_text(
        yaml.safe_dump(config, allow_unicode=True, sort_keys=False), encoding="utf-8"
    )
    configs = tmp_path / "configs"
    (configs / "instances").mkdir(parents=True)
    (configs / "robots").mkdir(parents=True)
    (configs / "active.yaml").write_text(
        "product: WIT_REBOT_HT_V1\nrobot_profile: configs/robots/robot.yaml\n"
        "instance: configs/instances/arm.yaml\n", encoding="utf-8"
    )
    (configs / "robots/robot.yaml").write_text(
        "description:\n  accessories: WIT_description/urdf/Wit_Rebot_HT_accessories.yaml\n",
        encoding="utf-8",
    )
    (configs / "instances/arm.yaml").write_text(
        yaml.safe_dump({
            "schema_version": 1,
            "product": "WIT_REBOT_HT_V1",
            "accessories": {
                "camera": {"enabled": bool(camera["enabled"]), "model": camera["model"]},
                "finger_rings": {"enabled": bool(rings)},
                "handle": {"enabled": bool(handle)},
            },
        }, allow_unicode=True, sort_keys=False),
        encoding="utf-8",
    )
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
