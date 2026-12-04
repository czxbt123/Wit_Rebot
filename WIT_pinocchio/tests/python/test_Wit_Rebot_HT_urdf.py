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
    silver = [0.796078432, 0.823529412, 0.937254902, 1.0]
    jaw = [0.988235295, 0.988235295, 0.988235295, 1.0]
    blue = [0.250980, 0.560784, 0.721569, 1.0]
    expected = {"silver": silver, "blue": blue, "black": black, "white": jaw}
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
        tool_from_tcp.translation, [0.00768081, 0.0, 0.0]
    )


def test_panthera_dynamics_match_cad_arm_without_detachable_camera():
    model = pin.buildModelFromUrdf(str(URDF))
    data = model.createData()
    # Independent reference from the delivered CAD URDF with the camera removed.
    samples = (
        ([0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
         [0.0, 1.7842345329168001, 3.7049925614831998, 1.0193714541882, 0.0, -0.0001205098730613],
         [0.06837860413983537, 0.07824517624869386, 0.13215964396434826, 0.016302411978840116, 0.006484925872823759, 0.0010736838031383672]),
        ([0.2, 0.7, 0.8, -0.1, 0.1, -0.2],
         [-2.6734598655576915e-17, 0.582186236662166, 3.6122112513522966, 1.0170600690130616, 2.513404584618478e-18, -4.239226436550053e-05],
         [0.058255147023563894, 0.16484797448221383, 0.13088961110180145, 0.016276065458655082, 0.006436245660387235, 0.0010736838031383672]),
    )
    for q, gravity, mass_diagonal in samples:
        np.testing.assert_allclose(pin.computeGeneralizedGravity(model, data, np.array(q)), gravity, atol=1e-10)
        np.testing.assert_allclose(np.diag(pin.crba(model, data, np.array(q))), mass_diagonal, atol=1e-10)
