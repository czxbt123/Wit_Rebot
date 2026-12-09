"""Regression checks for the Panthera runtime model."""

from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import pinocchio as pin
import yaml


PROJECT_ROOT = Path(__file__).resolve().parents[3]
URDF = (
    PROJECT_ROOT
    / "WIT_description/urdf/Wit_Rebot_HT.urdf"
)
PROFILE = PROJECT_ROOT / "configs/robots/Wit_Rebot_HT_v1.yaml"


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
    assert joints["joint5"].find("origin").get("xyz") == "0.07 0 0.034989"
    assert joints["joint6"].find("origin").get("xyz") == "0.02332 0 -0.0375"

    inertial_links = [
        link for link in root.findall("link") if link.find("inertial") is not None
    ]
    # Match the CAD arm assembly: base + six arm links. The
    # installed tool/gripper inertia is already folded into link6 upstream.
    assert len(inertial_links) == 7
    assert all(
        float(link.find("inertial/mass").attrib["value"]) > 0.0
        for link in inertial_links
    )


def test_panthera_visual_meshes_are_local_and_loadable():
    root = ET.parse(URDF).getroot()
    meshes = root.findall(".//visual/geometry/mesh")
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
    assert len(visual.geometryObjects) == len(meshes)
    mesh_by_name = {Path(obj.meshPath).name: obj for obj in visual.geometryObjects}
    black = [0.066667, 0.074510, 0.070588, 1.0]
    silver = [0.80, 0.80, 0.80, 1.0]
    jaw = [0.988235295, 0.988235295, 0.988235295, 1.0]
    # The CAD mesh names keep the original "blue" suffix for the arm inserts.
    expected = {"silver": silver, "blue": black, "black": black, "white": jaw}
    for name, obj in mesh_by_name.items():
        material = next(color for color in expected if color in Path(name).stem.split("_"))
        np.testing.assert_allclose(obj.meshColor, expected[material])
    assert root.find("link[@name='camera_link']/inertial") is None
    assert {"camera_link_black.stl", "finger_left_link_white.stl", "finger_right_link_white.stl"} <= mesh_by_name.keys()
    assert root.find("link[@name='link2']/inertial/mass").get("value") == "1.5165"
    assert root.find("link[@name='link6']/inertial/mass").get("value") == "0.43653"


def test_panthera_runtime_model_loads_in_pinocchio():
    model = pin.buildModelFromUrdf(str(URDF))
    assert model.nq == 6
    assert model.nv == 6
    assert model.existFrame("tcp_link")
    assert not model.existFrame("end_link")

    data = model.createData()
    pin.framesForwardKinematics(model, data, pin.neutral(model))
    link6_from_tcp = (
        data.oMf[model.getFrameId("link6")].inverse()
        * data.oMf[model.getFrameId("tcp_link")]
    )
    np.testing.assert_allclose(
        link6_from_tcp.translation, [0.17268081, 0.0, 0.0]
    )


def test_wit_rebot_ht_dynamics_match_current_cad_arm():
    model = pin.buildModelFromUrdf(str(URDF))
    data = model.createData()
    # Regression reference generated from the reviewed CAD inertial properties.
    # The detachable camera remains a runtime payload rather than URDF inertia.
    samples = (
        ([0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
         [0.0, 1.798120923964479, 4.306636959139521, 1.0193714541882, 0.0, -0.0001205098730613],
         [0.06531450232147676, 0.07613905148596699, 0.1456312033726965, 0.016302411978840116, 0.006484925872823759, 0.0010736838031383672]),
        ([0.2, 0.7, 0.8, -0.1, 0.1, -0.2],
         [-2.32651517036233e-17, 0.46992909372764924, 4.195252309060127, 1.0170600690130616, 2.513404584618478e-18, -4.239226436550053e-05],
         [0.05630955457353434, 0.17835520310580893, 0.14436117051014963, 0.016276065458655082, 0.006436245660387235, 0.0010736838031383672]),
    )
    for q, gravity, mass_diagonal in samples:
        np.testing.assert_allclose(pin.computeGeneralizedGravity(model, data, np.array(q)), gravity, atol=1e-10)
        np.testing.assert_allclose(np.diag(pin.crba(model, data, np.array(q))), mass_diagonal, atol=1e-10)
