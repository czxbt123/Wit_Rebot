"""读取和校验按机械臂产品隔离的 ROS2 工作区。"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
REPOSITORY_ROOT = PACKAGE_ROOT.parent
CONFIG_ROOT = PACKAGE_ROOT / "config"
ACTIVE_CONFIG = REPOSITORY_ROOT / "configs" / "active.yaml"
COMMON_WORKSPACE = PACKAGE_ROOT / "workspaces" / "common"
SIMULATION_WORKSPACE = REPOSITORY_ROOT / "WIT_gazebo" / "ros2_ws"
SIMULATION_PACKAGES = ("wit_gazebo",)
COMMON_PACKAGES = (
    "wit_description_ros",
    "wit_moveit_humble_compat",
    "wit_runtime_ros2_control",
)
PREFERRED_PRODUCTS = ("wit_rebot_ht_v1", "dm_rebot_v1")
DEFAULT_PRODUCT_ID = "wit_rebot_ht_v1"


@dataclass(frozen=True)
class ProductSpec:
    product_id: str
    display_name: str
    robot_platform: str
    motor_variant: str
    motor_vendor: str
    config_product: str
    ros_distro: str
    workspace: Path
    package_roles: dict[str, tuple[str, ...]]
    entrypoints: dict[str, tuple[str, ...]]
    external_dependencies: tuple[dict[str, str], ...]

    @property
    def packages(self) -> tuple[str, ...]:
        return tuple(package for values in self.package_roles.values() for package in values)


def _product_configs() -> dict[str, tuple[Path, dict]]:
    configs = {}
    for path in sorted(CONFIG_ROOT.glob("*.yaml")):
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
        key = data.get("product_id") if isinstance(data, dict) else None
        if not isinstance(key, str) or not key:
            raise ValueError(f"{path} 缺少 product_id")
        if key in configs:
            raise ValueError(f"{configs[key][0]} 和 {path} 重复登记了 {key}")
        configs[key] = (path, data)
    return configs


def available_products() -> tuple[str, ...]:
    discovered = set(_product_configs())
    preferred = [item for item in PREFERRED_PRODUCTS if item in discovered]
    return tuple(preferred + sorted(discovered - set(preferred)))


def active_product_id() -> str:
    """Resolve the ROS product from the repository's single active profile."""
    if not ACTIVE_CONFIG.is_file():
        raise FileNotFoundError(f"找不到活动产品配置：{ACTIVE_CONFIG}")
    raw = yaml.safe_load(ACTIVE_CONFIG.read_text(encoding="utf-8")) or {}
    config_product = str(raw.get("product") or "").strip()
    if not config_product:
        raise ValueError(f"{ACTIVE_CONFIG} 缺少 product")
    matches = [
        product_id
        for product_id, (_, config) in _product_configs().items()
        if config["config_product"] == config_product
    ]
    if len(matches) != 1:
        choices = ", ".join(matches) or "无"
        raise ValueError(
            f"活动产品 {config_product!r} 对应的ROS产品数量不是1：{choices}"
        )
    return matches[0]


def load_product(product_id: str) -> ProductSpec:
    configs = _product_configs()
    if product_id not in configs:
        choices = ", ".join(configs) or "无"
        raise KeyError(f"未知产品 {product_id!r}；可选产品：{choices}")
    _, raw = configs[product_id]
    return ProductSpec(
        product_id=product_id,
        display_name=raw["display_name"],
        robot_platform=raw["robot_platform"],
        motor_variant=raw["motor_variant"],
        motor_vendor=raw["motor_vendor"],
        config_product=raw["config_product"],
        ros_distro=raw["ros_distro"],
        workspace=PACKAGE_ROOT / raw["workspace"],
        package_roles={
            role: tuple(packages) for role, packages in raw.get("packages", {}).items()
        },
        entrypoints={
            name: tuple(command) for name, command in raw.get("entrypoints", {}).items()
        },
        external_dependencies=tuple(raw.get("external_dependencies", ())),
    )


def discover_packages(workspace: Path) -> dict[str, Path]:
    discovered: dict[str, Path] = {}
    source = workspace / "src"
    if not source.is_dir():
        return discovered
    for manifest in sorted(source.rglob("package.xml")):
        # Match colcon's treatment of disabled packages and subtrees.
        if any((directory / "COLCON_IGNORE").is_file()
               for directory in manifest.parents if directory.is_relative_to(source)):
            continue
        root = ET.parse(manifest).getroot()
        name_node = root.find("name")
        if name_node is None or not (name_node.text or "").strip():
            raise ValueError(f"package.xml 缺少包名：{manifest}")
        name = (name_node.text or "").strip()
        if name in discovered:
            raise ValueError(f"工作区中存在重复ROS包 {name}：{discovered[name]} 与 {manifest}")
        discovered[name] = manifest.parent
    return discovered


def validate_product(product: ProductSpec) -> tuple[str, ...]:
    errors: list[str] = []
    if not product.workspace.is_dir():
        return (f"工作区不存在：{product.workspace}",)
    discovered = discover_packages(product.workspace)
    common_discovered = discover_packages(COMMON_WORKSPACE)
    simulation_discovered = discover_packages(SIMULATION_WORKSPACE)
    expected = set(product.packages)
    actual = set(discovered)
    for name in sorted(expected - actual):
        errors.append(f"配置登记但未找到ROS包：{name}")
    for name in sorted(actual - expected):
        errors.append(f"发现未登记ROS包：{name}")
    if len(product.packages) != len(expected):
        errors.append("产品配置中存在重复包名")
    for entrypoint, command in product.entrypoints.items():
        if len(command) < 4 or command[:2] != ("ros2", "launch"):
            errors.append(f"入口 {entrypoint} 不是标准 ros2 launch 命令")
        elif (
            command[2] not in expected
            and command[2] not in COMMON_PACKAGES
            and command[2] not in SIMULATION_PACKAGES
        ):
            errors.append(f"入口 {entrypoint} 引用了未登记包：{command[2]}")
        elif (
            command[2] not in discovered
            and command[2] not in common_discovered
            and command[2] not in simulation_discovered
        ):
            errors.append(f"入口 {entrypoint} 对应的ROS包不存在：{command[2]}")
        else:
            package_root = discovered.get(
                command[2],
                common_discovered.get(command[2], simulation_discovered.get(command[2])),
            )
            assert package_root is not None
            launch_file = package_root / "launch" / command[3]
            if not launch_file.is_file():
                errors.append(f"入口 {entrypoint} 的Launch文件不存在：{launch_file}")
    return tuple(errors)


def validate_common_workspace() -> tuple[str, ...]:
    """校验跨产品公共ROS适配层；它不属于任何 product_id。"""
    if not COMMON_WORKSPACE.is_dir():
        return (f"公共工作区不存在：{COMMON_WORKSPACE}",)
    discovered = discover_packages(COMMON_WORKSPACE)
    expected = set(COMMON_PACKAGES)
    actual = set(discovered)
    errors = []
    for name in sorted(expected - actual):
        errors.append(f"公共工作区配置登记但未找到ROS包：{name}")
    for name in sorted(actual - expected):
        errors.append(f"公共工作区发现未登记ROS包：{name}")
    return tuple(errors)


def validate_simulation_workspace() -> tuple[str, ...]:
    """Validate ROS adapters owned by top-level simulation backends."""
    if not SIMULATION_WORKSPACE.is_dir():
        return (f"Gazebo ROS工作区不存在：{SIMULATION_WORKSPACE}",)
    discovered = discover_packages(SIMULATION_WORKSPACE)
    expected = set(SIMULATION_PACKAGES)
    actual = set(discovered)
    errors = []
    for name in sorted(expected - actual):
        errors.append(f"仿真工作区配置登记但未找到ROS包：{name}")
    for name in sorted(actual - expected):
        errors.append(f"仿真工作区发现未登记ROS包：{name}")
    return tuple(errors)
