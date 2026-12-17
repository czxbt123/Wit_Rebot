"""Build the Wit_Rebot_HT Isaac articulation from the project's MJCF and CAD meshes.

Run with Python, NumPy and OpenUSD (pxr). No Isaac application or GPU is needed.
"""
import hashlib
from pathlib import Path
import sys
import tempfile
import xml.etree.ElementTree as ET

import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics, Vt

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from WIT_description import simulation_model

SCENE = ROOT / "WIT_mujoco/models/Wit_Rebot_HT/Wit_Rebot_HT.xml"
MESHES = ROOT / "WIT_description/meshes/Wit_Rebot_HT/cad2"
OUTPUT = ROOT / "WIT_isaac_sim/assets/Wit_Rebot_HT"
STL = np.dtype([("normal", "<f4", 3), ("points", "<f4", (3, 3)), ("attr", "<u2")])


def numbers(text):
    return np.fromstring(text, sep=" ")


def vec(values):
    return Gf.Vec3f(*map(float, values))


def set_mass(prim, inertial):
    xx, yy, zz, xy, xz, yz = numbers(inertial.attrib["fullinertia"])
    moments, axes = np.linalg.eigh([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])
    axes[:, 2] = np.cross(axes[:, 0], axes[:, 1])
    # Gf transforms use row vectors.
    orientation = Gf.Matrix3d(*axes.T.flatten().tolist()).ExtractRotation().GetQuat()
    mass = UsdPhysics.MassAPI.Apply(prim)
    mass.CreateMassAttr(float(inertial.attrib["mass"]))
    mass.CreateCenterOfMassAttr(vec(numbers(inertial.attrib["pos"])))
    mass.CreateDiagonalInertiaAttr(vec(moments))
    mass.CreatePrincipalAxesAttr(Gf.Quatf(orientation))


def build(directory=OUTPUT):
    output = directory / "Wit_Rebot_HT.usda"
    geometry_file = directory / "cad_meshes.usdc"
    geom_stage = Usd.Stage.CreateNew(str(geometry_file))
    stage = Usd.Stage.CreateNew(str(output))
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    root = UsdGeom.Xform.Define(stage, "/Wit_Rebot_HT").GetPrim()
    stage.SetDefaultPrim(root)
    UsdPhysics.ArticulationRootAPI.Apply(root)
    scene = ET.parse(SCENE)
    simulation_model.apply_ht_accessories(scene.getroot())
    assets = {m.get("name"): MESHES / m.attrib["file"] for m in scene.findall("asset/mesh")}
    joints = root.GetPath().AppendChild("Joints")

    def add_body(body, parent_path, parent_position):
        name = body.attrib["name"]
        local = numbers(body.get("pos", "0 0 0"))
        world = parent_position + local
        path = root.GetPath().AppendChild(name)
        xform = UsdGeom.Xform.Define(stage, path)
        xform.AddTranslateOp().Set(Gf.Vec3d(*world))
        prim = xform.GetPrim()
        moving = body.find("joint")
        # The massless rail frame belongs to link6. Keep its collision geometry
        # under its rigid body and reference the same frame for both fingers.
        if name == "gripper_center_link":
            stage.RemovePrim(path)
            path = parent_path.AppendChild(name)
            xform = UsdGeom.Xform.Define(stage, path)
            xform.AddTranslateOp().Set(Gf.Vec3d(*local))
        else:
            UsdPhysics.RigidBodyAPI.Apply(prim)
            set_mass(prim, body.find("inertial"))
            offset = local
            if parent_path and parent_path.name == "gripper_center_link":
                parent_path = parent_path.GetParentPath()
                offset = local + numbers(scene.find(".//body[@name='gripper_center_link']").get("pos"))
            if moving is None:
                joint = UsdPhysics.FixedJoint.Define(stage, joints.AppendChild("mount_" + name))
            else:
                jname = moving.attrib["name"]
                lower, upper = numbers(moving.attrib["range"])
                axis = numbers(moving.attrib["axis"])
                if moving.get("type") == "slide":
                    name_map = {"L_finger_joint": "gripper_L_joint", "R_finger_joint": "gripper_R_joint"}
                    joint = UsdPhysics.PrismaticJoint.Define(stage, joints.AppendChild(name_map[jname]))
                    # Isaac's public coordinate denotes opening; MJCF starts open and closes.
                    world_at_closed = world + axis * upper
                    xform.GetOrderedXformOps()[0].Set(Gf.Vec3d(*world_at_closed))
                    world = world_at_closed
                    offset = offset + axis * upper
                    axis = -axis
                    sign = -1 if jname == "L_finger_joint" else 1
                    drive_kind = "linear"
                else:
                    joint = UsdPhysics.RevoluteJoint.Define(stage, joints.AppendChild(jname))
                    lower, upper = np.degrees([lower, upper])
                    sign = -1 if jname in ("joint2", "joint3") else 1
                    drive_kind = "angular"
                axis *= sign
                limits = sorted([sign * lower, sign * upper])
                joint.CreateLowerLimitAttr(float(limits[0]))
                joint.CreateUpperLimitAttr(float(limits[1]))
                joint.CreateAxisAttr("X")
                rot = Gf.Quatf(Gf.Rotation(Gf.Vec3d(1, 0, 0), Gf.Vec3d(*axis)).GetQuat())
                joint.CreateLocalRot0Attr(rot)
                joint.CreateLocalRot1Attr(rot)
                UsdPhysics.DriveAPI.Apply(joint.GetPrim(), drive_kind)
            if parent_path is not None:
                joint.CreateBody0Rel().SetTargets([parent_path])
            joint.CreateBody1Rel().SetTargets([path])
            joint.CreateLocalPos0Attr(vec(offset))
        for g in body.findall("geom[@group='1']"):
            key = g.attrib["mesh"]
            source = UsdGeom.Mesh.Define(geom_stage, "/" + key)
            facets = np.fromfile(assets[key], dtype=STL, offset=84)
            pts, faces = np.unique(facets["points"].reshape(-1, 3), axis=0, return_inverse=True)
            source.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(pts))
            source.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(facets), 3, np.int32)))
            source.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(faces.astype(np.int32).ravel()))
            source.CreateSubdivisionSchemeAttr("none")
            source.CreateDisplayColorAttr([vec(numbers(g.attrib["rgba"])[:3])])
            mesh = stage.DefinePrim(path.AppendChild(key), "Mesh")
            mesh.GetReferences().AddReference("./cad_meshes.usdc", source.GetPath())
            if body.find(f"geom[@group='3'][@mesh='{key}']") is not None:
                UsdPhysics.CollisionAPI.Apply(mesh)
                UsdPhysics.MeshCollisionAPI.Apply(mesh).CreateApproximationAttr("convexHull")
        for child in body.findall("body"):
            add_body(child, path, world)

    add_body(scene.find("worldbody/body[@name='base_link']"), None, np.zeros(3))
    geom_stage.GetRootLayer().Save()
    stage.GetRootLayer().Save()


def active_asset():
    """Publish geometry and articulation together, keeping the checked-in example intact."""
    key = hashlib.sha256()
    for path in (Path(__file__), Path(simulation_model.__file__), SCENE, simulation_model.ACCESSORIES):
        key.update(path.read_bytes())
    for path in sorted(MESHES.parent.rglob("*.stl")):
        stat = path.stat()
        key.update(f"{path.name}:{stat.st_size}:{stat.st_mtime_ns}".encode())
    cache = ROOT / "build/isaac_ht" / key.hexdigest()
    asset = cache / "Wit_Rebot_HT.usda"
    if not asset.exists():
        cache.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=cache.parent) as temp:
            build(Path(temp))
            try:
                Path(temp).rename(cache)
            except OSError:
                if not asset.exists():
                    raise
    return asset


if __name__ == "__main__":
    build()
