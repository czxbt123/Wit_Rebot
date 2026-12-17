"""Offline CAD checks. Always exercise the D405, regardless of the installed camera."""

from pathlib import Path
from xml.etree import ElementTree as ET

import coal
import numpy as np
import pinocchio as pin
import yaml


ROOT = Path(__file__).resolve().parents[1]
URDF = ROOT / "urdf/Wit_Rebot_HT.urdf"
D405 = yaml.safe_load((ROOT / "urdf/Wit_Rebot_HT_accessories.yaml").read_text())[
    "camera_profiles"
]["realsense_d405"]


def _mesh(path):
    return coal.MeshLoader().load(str(path), np.ones(3))


def _link_mesh(name):
    node = ET.parse(URDF).find(f"link[@name='{name}']/collision/geometry/mesh")
    return _mesh(URDF.parent / node.attrib["filename"])


def test_wrist_boxes_and_d405_visuals_match_collision_meshes():
    xacro = ET.parse(URDF.with_suffix(".xacro"))
    for name in ("link5", "link6"):
        box = next(
            collision for collision in xacro.findall(f"link[@name='{name}']//collision")
            if collision.find("geometry/box") is not None
        )
        center = np.fromstring(box.find("origin").get("xyz"), sep=" ")
        size = np.fromstring(box.find("geometry/box").get("size"), sep=" ")
        mesh = _link_mesh(name)
        vertices = np.asarray(mesh.vertices())
        np.testing.assert_allclose(vertices.min(0), center - size / 2, atol=1e-7)
        np.testing.assert_allclose(vertices.max(0), center + size / 2, atol=1e-7)

    def vertices(key):
        mesh = _mesh(ROOT / "meshes" / D405[key])
        return np.asarray(mesh.vertices()).copy()

    collision = vertices("mesh")
    visual = np.vstack([vertices("visual_black_mesh"), vertices("visual_silver_mesh")])
    np.testing.assert_allclose(np.unique(visual, axis=0), np.unique(collision, axis=0))
    box = D405["collision_box"]
    np.testing.assert_allclose((collision.min(0) + collision.max(0)) / 2, box["center_m"], atol=1e-7)
    np.testing.assert_allclose(np.ptp(collision, axis=0), box["size_m"], atol=1e-7)


def test_d405_clears_link5_through_j6_travel_but_still_collides_with_base():
    model = pin.buildModelFromUrdf(str(URDF))
    data = model.createData()
    wrist = _link_mesh("link5")
    camera = _mesh(ROOT / "meshes" / D405["mesh"])

    def body(name, mesh):
        pose = data.oMf[model.getFrameId(name)]
        return coal.CollisionObject(mesh, coal.Transform3s(pose.rotation, pose.translation))

    # Test the pair directly, even when a planner skips adjacent joint bodies.
    q = np.zeros(model.nq)
    j6 = model.joints[model.getJointId("joint6")].idx_q
    for angle in np.linspace(model.lowerPositionLimit[j6], model.upperPositionLimit[j6], 501):
        q[j6] = angle
        pin.framesForwardKinematics(model, data, q)
        distance = coal.distance(
            body("link5", wrist), body("camera_link", camera),
            coal.DistanceRequest(), coal.DistanceResult(),
        )
        assert distance >= 0.001 - 1e-7, (angle, distance)

    # Deliberately colliding simulation fixture. Never command this configuration.
    pin.framesForwardKinematics(model, data, np.array([-0.349, 2.119, 0.636, -0.907, -0.607, 1.655]))
    assert coal.collide(
        body("base_link", _link_mesh("base_link")), body("camera_link", camera),
        coal.CollisionRequest(), coal.CollisionResult(),
    )
