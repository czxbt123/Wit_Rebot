"""Regression checks for the mesh-free Panthera runtime model."""

from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import pinocchio as pin
import yaml


PROJECT_ROOT = Path(__file__).resolve().parents[3]
URDF = (
    PROJECT_ROOT
    / "WIT_description/urdf/Panthera_HT_kinematics.urdf"
)
PROFILE = PROJECT_ROOT / "configs/robots/panthera_ht_v1.yaml"


def test_panthera_profile_selects_the_runtime_urdf():
    profile = yaml.safe_load(PROFILE.read_text(encoding="utf-8"))
    assert profile["description"]["urdf"] == str(URDF.relative_to(PROJECT_ROOT))
    assert profile["description"]["end_effector_frame"] == "tcp_link"
    assert profile["hardware_profile"]["motor_ids"] == list(range(1, 8))


def test_panthera_runtime_model_has_six_arm_axes_and_valid_inertials():
    root = ET.parse(URDF).getroot()
    joints = {joint.attrib["name"]: joint for joint in root.findall("joint")}
    assert [joints[f"joint{index}"].attrib["type"] for index in range(1, 7)] == (
        ["revolute"] * 6
    )
    assert joints["tcp_joint"].find("child").attrib["link"] == "tcp_link"

    inertial_links = [
        link for link in root.findall("link") if link.find("inertial") is not None
    ]
    # Match the canonical Host follower model: base + six arm links. The
    # installed tool/gripper inertia is already folded into link6 upstream.
    assert len(inertial_links) == 7
    assert all(
        float(link.find("inertial/mass").attrib["value"]) > 0.0
        for link in inertial_links
    )


def test_panthera_visual_meshes_are_local_and_loadable():
    root = ET.parse(URDF).getroot()
    meshes = root.findall(".//visual/geometry/mesh")
    assert len(meshes) == 9
    for mesh in meshes:
        mesh_path = (URDF.parent / mesh.attrib["filename"]).resolve()
        assert mesh_path.is_file(), mesh_path

    model = pin.buildModelFromUrdf(str(URDF))
    visual = pin.buildGeomFromUrdf(
        model,
        str(URDF),
        pin.GeometryType.VISUAL,
        package_dirs=[str(URDF.parent), str(URDF.parent.parent)],
    )
    assert len(visual.geometryObjects) == 9


def test_panthera_runtime_model_loads_in_pinocchio():
    model = pin.buildModelFromUrdf(str(URDF))
    assert model.nq == 6
    assert model.nv == 6
    assert model.existFrame("tcp_link")
    assert not model.existFrame("end_link")

    data = model.createData()
    pin.framesForwardKinematics(model, data, pin.neutral(model))
    link6_from_tool = (
        data.oMf[model.getFrameId("link6")].inverse()
        * data.oMf[model.getFrameId("tool_link")]
    )
    tool_from_tcp = (
        data.oMf[model.getFrameId("tool_link")].inverse()
        * data.oMf[model.getFrameId("tcp_link")]
    )
    np.testing.assert_allclose(link6_from_tool.translation, [0.165, 0.0, 0.0])
    np.testing.assert_allclose(
        tool_from_tcp.translation, [0.005100805, 0.0, 0.0]
    )


def test_panthera_runtime_dynamics_match_official_host_regression():
    """Lock the runtime dynamics to the URDF used by Panthera-HT Host."""
    model = pin.buildModelFromUrdf(str(URDF))
    data = model.createData()
    samples = (
        (
            np.zeros(6),
            np.array([
                0.0,
                1.9810677102324334,
                3.856307911445421,
                0.8319317037291003,
                0.0,
                0.001623939552,
            ]),
            np.array([
                0.06181430230172942,
                0.07375078767465337,
                0.12646923406794286,
                0.012013178633472475,
                0.004332027152887334,
                0.001073765724756384,
            ]),
        ),
        (
            np.array([0.2, 0.7, 0.8, -0.1, 0.1, -0.2]),
            np.array([
                0.0,
                0.709862928120989,
                3.7541197918090594,
                0.8306569401066531,
                0.0,
                0.0016020089940061804,
            ]),
            np.array([
                0.050326331921532734,
                0.16867947168247993,
                0.12574155449620253,
                0.012026344806224103,
                0.004283324816613786,
                0.001073765724756384,
            ]),
        ),
    )
    for position, expected_gravity, expected_mass_diagonal in samples:
        gravity = pin.computeGeneralizedGravity(model, data, position)
        mass = pin.crba(model, data, position)
        assert np.allclose(gravity[:6], expected_gravity, atol=1.0e-10)
        assert np.allclose(
            np.diag(mass[:6, :6]), expected_mass_diagonal, atol=1.0e-10
        )
