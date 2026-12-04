"""Regression checks for the canonical Seeed B601-DM description."""

from pathlib import Path
from xml.etree import ElementTree as ET

import pytest
import pinocchio as pin
import yaml


PROJECT_ROOT = Path(__file__).resolve().parents[3]
URDF = PROJECT_ROOT / "WIT_description/urdf/Wit_Rebot_DM.urdf"
PROFILE = PROJECT_ROOT / "configs/robots/Wit_Rebot_DM_v1.yaml"

EXPECTED_MASS_KG = {
    "base_link": 0.8366,
    "link1": 0.1613,
    "link2": 1.3266,
    "link3": 0.8353,
    "link4": 0.5200,
    "link5": 0.3830,
    "link6": 0.3663,
    "tcp_link": 0.5000,
}


def test_dm_profile_references_its_own_description():
    profile = yaml.safe_load(PROFILE.read_text(encoding="utf-8"))
    assert profile["description"]["urdf"] == (
        "WIT_description/urdf/Wit_Rebot_DM.urdf"
    )
    assert profile["description"]["end_effector_frame"] == "tcp_link"
    assert profile["hardware_profile"]["motor_models"] == (
        ["J4340P"] * 3 + ["J4310"] * 4
    )
    assert profile["hardware_profile"]["feedback_ids"] == list(range(17, 24))


def test_dm_urdf_identity_masses_and_meshes_are_valid():
    root = ET.parse(URDF).getroot()
    assert root.attrib["name"] == "ReBot_Arm_DM"

    masses = {
        link.attrib["name"]: float(link.find("inertial/mass").attrib["value"])
        for link in root.findall("link")
        if link.find("inertial") is not None
    }
    assert masses == pytest.approx(EXPECTED_MASS_KG)
    assert sum(masses.values()) == pytest.approx(4.9291)

    for mesh in root.findall(".//mesh"):
        mesh_path = (URDF.parent / mesh.attrib["filename"]).resolve()
        assert mesh_path.is_file(), mesh_path


def test_dm_arm_joint_layout_matches_b601():
    root = ET.parse(URDF).getroot()
    joints = {joint.attrib["name"]: joint for joint in root.findall("joint")}
    assert [joints[f"joint{index}"].attrib["type"] for index in range(1, 7)] == (
        ["revolute"] * 6
    )
    assert joints["finger_left"].attrib["type"] == "prismatic"
    assert joints["finger_right"].attrib["type"] == "prismatic"


def test_dm_visual_and_collision_geometry_load_in_pinocchio():
    model = pin.buildModelFromUrdf(str(URDF))
    assert model.existFrame("tcp_link")
    assert not model.existFrame("end_link")
    package_dirs = [str(URDF.parent), str(URDF.parent.parent)]
    visual = pin.buildGeomFromUrdf(
        model,
        str(URDF),
        pin.GeometryType.VISUAL,
        package_dirs=package_dirs,
    )
    collision = pin.buildGeomFromUrdf(
        model,
        str(URDF),
        pin.GeometryType.COLLISION,
        package_dirs=package_dirs,
    )
    assert len(visual.geometryObjects) == 34
    assert len(collision.geometryObjects) == 10
