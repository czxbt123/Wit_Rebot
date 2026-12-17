"""WIT Pinocchio 机器人模型加载模块。

默认机器人由根目录 ``configs/active.yaml`` 的 ``robot_profile`` 选择；
``WIT_ROBOT_PROFILE`` 环境变量可用于一次性显式覆盖。这个模块不读取控制器
参数、部署串口或任何硬件状态。
"""

from copy import deepcopy
from functools import lru_cache
import os
from pathlib import Path
from typing import List, Tuple
from xml.etree import ElementTree as ET

import numpy as np
import pinocchio as pin
import yaml

_monorepo_root = Path(__file__).resolve().parents[3]
_active_config = _monorepo_root / "configs/active.yaml"
_fallback_profile = _monorepo_root / "configs/robots/Wit_Rebot_DM_v1.yaml"

def _revision(path: Path):
    stat = path.stat()
    return stat.st_ino, stat.st_mtime_ns, stat.st_size


@lru_cache(maxsize=4)
def _read_yaml(path, revision):
    # Atomic replacement as well as in-place edits invalidate the cache.
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def _resolve_profile_path() -> Path:
    """Resolve the robot profile without coupling algorithms to hardware state."""
    explicit = os.environ.get("WIT_ROBOT_PROFILE")
    if explicit:
        path = Path(explicit).expanduser()
    elif _active_config.is_file():
        active = _read_yaml(_active_config, _revision(_active_config)) or {}
        if not isinstance(active, dict):
            raise ValueError("configs/active.yaml must be a YAML mapping")
        selected = active.get("robot_profile")
        if not isinstance(selected, str) or not selected.strip():
            raise ValueError("configs/active.yaml has no robot_profile")
        path = Path(selected.strip()).expanduser()
    else:
        # Keep the independently installed Python package usable when the
        # monorepo-level active selector is not present.
        path = _fallback_profile

    if not path.is_absolute():
        path = _monorepo_root / path
    return path.resolve()


def _robot_profile() -> dict:
    """Load the canonical robot profile shared by every package."""
    path = _resolve_profile_path()
    if not path.is_file():
        raise FileNotFoundError(f"WIT robot profile not found: {path}")
    profile = _read_yaml(path, _revision(path)) or {}
    if not isinstance(profile, dict):
        raise ValueError("WIT robot profile must be a YAML mapping")
    description = profile.get("description")
    if not isinstance(description, dict):
        raise ValueError("WIT robot profile has no description mapping")
    return profile


def get_robot_profile() -> dict:
    """Return an independent copy of the canonical robot profile."""
    return deepcopy(_robot_profile())


def _resolve_urdf(urdf_path: str | None = None) -> Tuple[str, List[str]]:
    if urdf_path is None:
        urdf_path = _robot_profile().get("description", {}).get("urdf", "")

    if not urdf_path:
        raise ValueError("urdf_path is empty. Set it in the hardware config file.")

    if not Path(urdf_path).is_absolute():
        urdf_path = str(_monorepo_root / urdf_path)

    # URDFs in this repo use two mesh-path conventions:
    #   "../meshes/..." resolved from the URDF's own directory, and
    #   "meshes/..."    resolved from the package root (the URDF dir's parent).
    # Hand Pinocchio both so either convention resolves without per-URDF tweaks.
    urdf_dir = Path(urdf_path).resolve().parent
    package_dirs = [str(urdf_dir), str(urdf_dir.parent)]
    return urdf_path, package_dirs


def load_robot_model(urdf_path: str | None = None) -> pin.Model:
    path, _ = _resolve_urdf(urdf_path)
    return pin.buildModelFromUrdf(path)


def load_robot_geometry(model: pin.Model, urdf_path: str, geometry_type: pin.GeometryType) -> pin.GeometryModel:
    """Apply the selected HT accessory meshes to the canonical six-axis model."""
    path, package_dirs = _resolve_urdf(urdf_path)
    urdf = Path(path).resolve()
    config = urdf.with_name("Wit_Rebot_HT_accessories.yaml")
    if urdf.name != "Wit_Rebot_HT.urdf" or not config.is_file():
        return pin.buildGeomFromUrdf(model, path, geometry_type, package_dirs=package_dirs)

    accessories = yaml.safe_load(config.read_text(encoding="utf-8"))
    for name in ("camera", "finger_rings", "handle"):
        if accessories[name]["enabled"] not in (0, 1):
            raise ValueError(f"{name}.enabled 必须为 0 或 1")
    camera = accessories["camera"]

    robot = ET.parse(urdf).getroot()
    camera_link = robot.find("./link[@name='camera_link']")
    if camera["enabled"]:
        payload = accessories["camera_profiles"][camera["model"]]
        mesh_root = urdf.parent.parent / "meshes"
        for mesh in camera_link.findall("collision/geometry/mesh"):
            mesh.set("filename", str(mesh_root / payload["mesh"]))
        for mesh in camera_link.findall("visual/geometry/mesh"):
            mesh.set("filename", str(mesh_root / payload.get("visual_black_mesh", payload["mesh"])))
        if silver_mesh := payload.get("visual_silver_mesh"):
            visual = ET.SubElement(camera_link, "visual", name="camera_link_silver")
            geometry = ET.SubElement(visual, "geometry")
            ET.SubElement(geometry, "mesh", filename=str(mesh_root / silver_mesh))
            ET.SubElement(visual, "material", name="wit_rebot_ht_silver")
    else:
        camera_link.clear()
        camera_link.set("name", "camera_link")
    selected = ["left_ring", "right_ring"] if accessories["finger_rings"]["enabled"] else []
    if accessories["handle"]["enabled"]:
        selected.append("handle")
    if selected:
        parts = accessories["parts"]
        for name in selected:
            part = parts[name]
            parent = robot.find(f"./link[@name='{part['frame']}']")
            filename = str(urdf.parent.parent / "meshes" / part["mesh"])
            visual = ET.SubElement(parent, "visual", name=name)
            ET.SubElement(ET.SubElement(visual, "geometry"), "mesh", filename=filename)
            ET.SubElement(ET.SubElement(visual, "material", name="accessory_black"), "color",
                          rgba="0.066667 0.074510 0.070588 1")
            collision = ET.SubElement(parent, "collision", name=name)
            ET.SubElement(ET.SubElement(collision, "geometry"), "mesh", filename=filename)
    return pin.buildGeomFromUrdfString(
        model, ET.tostring(robot, encoding="unicode"), geometry_type, package_dirs=package_dirs,
    )


def get_end_effector_frame() -> str:
    return _robot_profile().get("description", {}).get(
        "end_effector_frame", "tcp_link"
    )


def get_joint_count() -> int:
    model = load_robot_model()
    return model.nq


def get_joint_names(model: pin.Model) -> List[str]:
    return [n for n, j in zip(model.names[1:], model.joints[1:]) if j.idx_q >= 0]


def get_joint_limits(model: pin.Model) -> List[Tuple[float, float]]:
    limits = []
    for name in get_joint_names(model):
        jid = model.getJointId(name)
        lo, hi = float(model.lowerPositionLimit[jid]), float(model.upperPositionLimit[jid])
        limits.append((-np.inf, np.inf) if np.isinf(lo) and np.isinf(hi) else (lo, hi))
    return limits


def get_end_effector_frame_id(model: pin.Model) -> int:
    return model.getFrameId(get_end_effector_frame())


def get_arm_joint_count(model: pin.Model, end_frame_id: int | None = None) -> int:
    """Count scalar arm joints on the end frame's ancestor chain.

    Finger joints downstream of the end frame are excluded. The examples and
    solvers use a leading configuration slice, so reject models whose arm
    chain is not a contiguous scalar prefix rather than selecting other joints.
    """
    frame_id = get_end_effector_frame_id(model) if end_frame_id is None else end_frame_id
    if not isinstance(frame_id, (int, np.integer)) or not 0 <= frame_id < model.nframes:
        raise ValueError("Invalid end-effector frame index")
    chain = []
    frame = model.frames[frame_id]
    # Pinocchio 3.x renamed Frame.parent to parentJoint.  The shared D405
    # vision environment deliberately stays on Pinocchio 2.7 so it can retain
    # NumPy 1.26 compatibility with the CUDA/GraspNet stack.
    joint_id = frame.parentJoint if hasattr(frame, "parentJoint") else frame.parent
    while joint_id:
        chain.append(model.joints[joint_id])
        joint_id = model.parents[joint_id]
    chain.reverse()
    if not chain or any(j.nq != 1 or j.nv != 1 or j.idx_q != i or j.idx_v != i
                        for i, j in enumerate(chain)):
        raise ValueError("Arm chain must be a contiguous prefix of scalar joints")
    return len(chain)

def get_all_frame_names(model: pin.Model) -> List[str]:
    return [f.name for f in model.frames]


def pad_q_for_model(model: pin.Model, q: np.ndarray, controlled_joints: int | None = None) -> np.ndarray:
    nq = model.nq
    n_ctrl = controlled_joints if controlled_joints is not None else nq
    padded = np.zeros(nq)
    padded[:min(q.shape[0], n_ctrl)] = q[:min(q.shape[0], n_ctrl)]
    return padded
