from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import re
from typing import Any

import yaml

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
MONOREPO_ROOT = PACKAGE_ROOT.parent
PRODUCT_CONFIGS = {
    "wit_rebot_ht_v1": "Wit_Rebot_HT.yaml",
    "dm_rebot_v1": "Wit_Rebot_DM.yaml",
}
PRODUCT_IDS = tuple(PRODUCT_CONFIGS)
DEFAULT_PRODUCT_ID = "wit_rebot_ht_v1"
_REFERENCE_PATTERN = re.compile(r"@([^@]+)@")


def _load_yaml(path: Path) -> dict[str, Any]:
    with path.open("r", encoding="utf-8") as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict):
        raise ValueError(f"配置根节点必须是映射: {path}")
    return data


def _root_path(relative: str) -> Path:
    candidate = (PACKAGE_ROOT / relative).resolve()
    try:
        candidate.relative_to(PACKAGE_ROOT.resolve())
    except ValueError as exc:
        raise ValueError(f"路径越出 WIT_isaac_sim: {relative}") from exc
    return candidate


@dataclass(frozen=True)
class ProductSpec:
    product_id: str
    display_name: str
    config_path: Path
    environment_path: Path
    workcell_asset_path: Path
    workcell_prim_path: str
    asset_path: Path
    preview_scene_path: Path
    urdf_path: Path
    end_effector_frame: str
    prim_path: str
    joint_names: tuple[str, ...]
    isaac_joint_signs: tuple[float, ...]
    initial_positions: tuple[float, ...]
    gripper_joint_names: tuple[str, ...]
    gripper_signs: tuple[float, ...]
    gripper_max: float
    position_stiffness: tuple[float, ...]
    position_damping: tuple[float, ...]
    max_effort: tuple[float, ...]
    max_velocity: tuple[float, ...]
    gripper_position_stiffness: tuple[float, ...]
    gripper_position_damping: tuple[float, ...]
    gripper_max_effort: tuple[float, ...]
    collision_filter_suffixes: tuple[str, ...]
    host: str
    command_port: int
    feedback_port: int
    motor_bridge_port: int
    environment: dict[str, Any]


def load_product(product_id: str) -> ProductSpec:
    if product_id not in PRODUCT_IDS:
        raise ValueError(f"未知产品 {product_id!r}；可选值: {', '.join(PRODUCT_IDS)}")
    config_path = PACKAGE_ROOT / "config" / PRODUCT_CONFIGS[product_id]
    data = _load_yaml(config_path)
    if data.get("schema_version") != 1 or data.get("product_id") != product_id:
        raise ValueError(f"产品配置标识不正确: {config_path}")

    robot = data["robot"]
    asset = data["asset"]
    network = data["network"]
    joints = tuple(str(value) for value in robot["joint_names"])
    isaac_joint_signs = tuple(float(value) for value in robot["isaac_joint_signs"])
    initial = tuple(float(value) for value in robot["initial_joint_positions_rad"])
    gripper_names = tuple(str(value) for value in robot.get("gripper_joint_names", ()))
    gripper_signs = tuple(float(value) for value in robot.get("gripper_signs", ()))
    actuator = robot["actuator"]
    position_stiffness = tuple(float(value) for value in actuator["position_stiffness"])
    position_damping = tuple(float(value) for value in actuator["position_damping"])
    max_effort = tuple(float(value) for value in actuator["max_effort"])
    max_velocity = tuple(float(value) for value in actuator["max_velocity"])
    gripper_position_stiffness = tuple(
        float(value) for value in actuator.get("gripper_position_stiffness", ())
    )
    gripper_position_damping = tuple(
        float(value) for value in actuator.get("gripper_position_damping", ())
    )
    gripper_max_effort = tuple(float(value) for value in actuator.get("gripper_max_effort", ()))
    if len(joints) != 6 or len(initial) != 6 or len(isaac_joint_signs) != 6:
        raise ValueError(f"{product_id} 必须配置 6 个主关节和 6 个初始角")
    if any(abs(abs(value) - 1.0) > 1e-12 for value in isaac_joint_signs):
        raise ValueError(f"{product_id} 的 Isaac 关节符号必须为 +1 或 -1")
    if len(gripper_names) != len(gripper_signs):
        raise ValueError(f"{product_id} 的夹爪关节与方向数量不一致")
    arm_lengths = {
        len(position_stiffness), len(position_damping), len(max_effort), len(max_velocity)
    }
    if arm_lengths != {len(joints)}:
        raise ValueError(f"{product_id} 的主关节驱动参数数量不一致")
    gripper_lengths = {
        len(gripper_position_stiffness),
        len(gripper_position_damping),
        len(gripper_max_effort),
    }
    if gripper_lengths != {len(gripper_names)}:
        raise ValueError(f"{product_id} 的夹爪驱动参数数量不一致")
    if any(value < 0 for value in (*position_stiffness, *position_damping, *max_effort)):
        raise ValueError(f"{product_id} 的主关节驱动参数不能为负数")
    if any(
        value < 0
        for value in (
            *gripper_position_stiffness,
            *gripper_position_damping,
            *gripper_max_effort,
        )
    ):
        raise ValueError(f"{product_id} 的夹爪驱动参数不能为负数")

    environment_path = _root_path(str(data["environment"]))
    environment = _load_yaml(environment_path)
    workcell = environment.get("asset", {})
    urdf_path = (MONOREPO_ROOT / str(data["kinematics"]["urdf"])).resolve()
    try:
        urdf_path.relative_to(MONOREPO_ROOT.resolve())
    except ValueError as exc:
        raise ValueError(f"URDF 路径越出仓库: {urdf_path}") from exc
    return ProductSpec(
        product_id=product_id,
        display_name=str(data["display_name"]),
        config_path=config_path,
        environment_path=environment_path,
        workcell_asset_path=_root_path(str(workcell["usd"])),
        workcell_prim_path=str(workcell["prim_path"]),
        asset_path=_root_path(str(asset["usd"])),
        preview_scene_path=_root_path(str(asset["preview_scene"])),
        urdf_path=urdf_path,
        end_effector_frame=str(data["kinematics"]["end_effector_frame"]),
        prim_path=str(asset["prim_path"]),
        joint_names=joints,
        isaac_joint_signs=isaac_joint_signs,
        initial_positions=initial,
        gripper_joint_names=gripper_names,
        gripper_signs=gripper_signs,
        gripper_max=float(robot.get("gripper_max_per_finger_m", 0.0)),
        position_stiffness=position_stiffness,
        position_damping=position_damping,
        max_effort=max_effort,
        max_velocity=max_velocity,
        gripper_position_stiffness=gripper_position_stiffness,
        gripper_position_damping=gripper_position_damping,
        gripper_max_effort=gripper_max_effort,
        collision_filter_suffixes=tuple(robot.get("collision_filter_suffixes", ())),
        host=str(network["sim_host"]),
        command_port=int(network["command_port"]),
        feedback_port=int(network["feedback_port"]),
        motor_bridge_port=int(network.get("motor_bridge_port", 9767)),
        environment=environment,
    )


def _check_usd_references(path: Path, visited: set[Path], errors: list[str]) -> None:
    path = path.resolve()
    # Only USDA is guaranteed to be UTF-8 text.  Binary USD and referenced
    # textures are existence-checked by their parent, but must not be parsed.
    if path in visited or path.suffix.lower() != ".usda":
        return
    visited.add(path)
    try:
        text = path.read_text(encoding="utf-8")
    except (OSError, UnicodeDecodeError) as exc:
        errors.append(f"无法读取 USD 文本 {path}: {exc}")
        return
    for reference in _REFERENCE_PATTERN.findall(text):
        if "://" in reference:
            continue
        target = (path.parent / reference).resolve()
        if not target.exists():
            errors.append(f"USD 引用不存在: {path} -> {reference}")
        else:
            _check_usd_references(target, visited, errors)


def validate_product(spec: ProductSpec) -> list[str]:
    errors: list[str] = []
    for path, label in (
        (spec.config_path, "产品配置"),
        (spec.environment_path, "共享环境配置"),
        (spec.workcell_asset_path, "共享工作站 USD"),
        (spec.asset_path, "USD 入口"),
        (spec.preview_scene_path, "Isaac 预览场景"),
        (spec.urdf_path, "运动学 URDF"),
    ):
        if not path.is_file():
            errors.append(f"{label}不存在: {path}")
    texture = _root_path(str(spec.environment.get("ground", {}).get("texture", "")))
    if not texture.is_file():
        errors.append(f"地面纹理不存在: {texture}")
    if spec.asset_path.is_file():
        visited: set[Path] = set()
        _check_usd_references(spec.asset_path, visited, errors)
        usd_text = "\n".join(
            path.read_text(encoding="utf-8", errors="ignore")
            for path in visited
            if path.suffix in {".usda", ".usd"}
        )
        for joint in (*spec.joint_names, *spec.gripper_joint_names):
            if joint not in usd_text:
                errors.append(f"USD 中未找到关节名: {joint}")
    if spec.workcell_asset_path.is_file():
        visited = set()
        _check_usd_references(spec.workcell_asset_path, visited, errors)
    if spec.preview_scene_path.is_file():
        visited = set()
        _check_usd_references(spec.preview_scene_path, visited, errors)
    physics = spec.environment.get("physics", {})
    for key in ("physics_hz", "render_hz"):
        if float(physics.get(key, 0.0)) <= 0:
            errors.append(f"物理配置 {key} 必须大于 0")
    if physics.get("control_mode") not in {"physics", "mirror"}:
        errors.append("物理配置 control_mode 必须是 physics 或 mirror")
    return errors
