"""按产品选择并加载 MJCF，隔离不同机械臂的模型资产。"""

from __future__ import annotations

from copy import deepcopy
from dataclasses import dataclass
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import mujoco
import yaml


DEFAULT_PRODUCT_ID = "wit_rebot_ht_v1"


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
REPOSITORY_ROOT = PACKAGE_ROOT.parent
CONFIG_ROOT = PACKAGE_ROOT / "config"
PREFERRED_PRODUCTS = ("wit_rebot_ht_v1", "dm_rebot_v1")


@dataclass(frozen=True)
class ModelSpec:
    name: str
    path: Path


@dataclass(frozen=True)
class ProductSpec:
    product_id: str
    display_name: str
    default_model: str
    models: dict[str, ModelSpec]
    environment_path: Path | None
    mesh_search_roots: tuple[Path, ...]
    required_joints: tuple[str, ...]
    joint_maps: dict[str, Path]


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
    """返回仓库中已经登记的产品标识。"""
    discovered = set(_product_configs())
    preferred = [item for item in PREFERRED_PRODUCTS if item in discovered]
    return tuple(preferred + sorted(discovered - set(preferred)))


def load_product(product_id: str) -> ProductSpec:
    """读取并校验一个产品的注册配置。"""
    configs = _product_configs()
    if product_id not in configs:
        choices = ", ".join(configs) or "无"
        raise KeyError(f"未知产品 {product_id!r}；可选产品：{choices}")

    config_path, raw = configs[product_id]

    models = {
        name: ModelSpec(name=name, path=PACKAGE_ROOT / item["path"])
        for name, item in raw["models"].items()
    }
    default_model = raw["default_model"]
    if default_model not in models:
        raise ValueError(f"{config_path} 的 default_model 未在 models 中登记")

    mesh_roots = tuple(REPOSITORY_ROOT / path for path in raw.get("mesh_search_roots", ()))
    joint_maps = {
        name: PACKAGE_ROOT / path for name, path in raw.get("joint_maps", {}).items()
    }
    product = ProductSpec(
        product_id=product_id,
        display_name=raw["display_name"],
        default_model=default_model,
        models=models,
        environment_path=(PACKAGE_ROOT / raw["environment"] if raw.get("environment") else None),
        mesh_search_roots=mesh_roots,
        required_joints=tuple(raw.get("required_joints", ())),
        joint_maps=joint_maps,
    )
    _validate_paths(product)
    return product


def _validate_paths(product: ProductSpec) -> None:
    missing = [str(spec.path) for spec in product.models.values() if not spec.path.is_file()]
    if product.environment_path is not None and not product.environment_path.is_file():
        missing.append(str(product.environment_path))
    missing += [str(path) for path in product.mesh_search_roots if not path.is_dir()]
    missing += [str(path) for path in product.joint_maps.values() if not path.is_file()]
    if missing:
        raise FileNotFoundError("产品配置引用了不存在的路径：\n" + "\n".join(missing))


def _mesh_index(search_roots: tuple[Path, ...]) -> dict[str, Path]:
    index: dict[str, Path] = {}
    for root in search_roots:
        for path in sorted(root.rglob("*")):
            if path.is_file():
                index.setdefault(path.name, path)
    return index


_LEGACY_ENVIRONMENT_ASSETS = {
    "floor_checker",
    "floor_mat",
    "table_mat",
    "pick_zone_mat",
    "place_zone_mat",
    "object_red_mat",
    "object_blue_mat",
    "object_yellow_mat",
    "target_mat",
    "wit_brand_blue",
    "wit_brand_navy",
    "wit_brand_white",
    "wit_logo_white",
    "wit_logo_texture",
    "wit_logo_material",
    "groundplane",
}
_LEGACY_ENVIRONMENT_BODIES = {
    "wit_brand_wall",
    "task_table",
    "red_cube",
    "blue_block",
    "yellow_cylinder",
    "ik_target",
}


def _apply_environment(root: ET.Element, environment_path: Path | None) -> None:
    """移除模型自带场景，并组合仓库登记的唯一共享环境。"""
    if environment_path is None:
        return
    environment = ET.parse(environment_path).getroot()
    if environment.tag != "environment":
        raise ValueError(f"共享环境根节点必须是 <environment>：{environment_path}")

    for visual in list(root.findall("visual")):
        root.remove(visual)
    shared_visual = environment.find("visual")
    if shared_visual is not None:
        root.append(deepcopy(shared_visual))

    asset = root.find("asset")
    if asset is None:
        asset = ET.Element("asset")
        root.insert(0, asset)
    for item in list(asset):
        if item.get("name") in _LEGACY_ENVIRONMENT_ASSETS:
            asset.remove(item)
    shared_asset = environment.find("asset")
    if shared_asset is not None:
        for item in shared_asset:
            asset.append(deepcopy(item))

    worldbody = root.find("worldbody")
    if worldbody is None:
        worldbody = ET.SubElement(root, "worldbody")
    for item in list(worldbody):
        name = item.get("name")
        is_legacy_scene = (
            item.tag in {"light", "camera"}
            or (item.tag == "geom" and name == "floor")
            or (item.tag == "body" and name in _LEGACY_ENVIRONMENT_BODIES)
        )
        if is_legacy_scene:
            worldbody.remove(item)
    shared_worldbody = environment.find("worldbody")
    if shared_worldbody is not None:
        for index, item in enumerate(shared_worldbody):
            worldbody.insert(index, deepcopy(item))


def _load_composed_model(product: ProductSpec, xml_path: Path) -> mujoco.MjModel:
    """组合共享环境并解析本地或 WIT_description 中的 Mesh。"""
    tree = ET.parse(xml_path)
    root = tree.getroot()
    if product.product_id == "wit_rebot_ht_v1":
        if str(REPOSITORY_ROOT) not in sys.path:
            sys.path.insert(0, str(REPOSITORY_ROOT))
        from WIT_description.simulation_model import apply_ht_accessories
        apply_ht_accessories(root)
    _apply_environment(root, product.environment_path)
    compiler = root.find("compiler")
    if compiler is not None:
        compiler.attrib.pop("meshdir", None)

    index = _mesh_index(product.mesh_search_roots)
    assets: dict[str, bytes] = {}
    unresolved: list[str] = []
    for mesh in root.findall(".//mesh[@file]"):
        original = mesh.attrib["file"]
        asset_name = Path(original).name
        source = index.get(asset_name) if product.mesh_search_roots else xml_path.parent / original
        if Path(original).is_absolute():
            source = Path(original)
        if source is None:
            unresolved.append(original)
            continue
        if not source.is_file():
            unresolved.append(original)
            continue
        mesh.attrib["file"] = asset_name
        assets[asset_name] = source.read_bytes()

    for texture in root.findall(".//texture[@file]"):
        original = texture.attrib["file"]
        source = Path(original)
        if not source.is_absolute():
            base = product.environment_path.parent if product.environment_path else xml_path.parent
            source = (base / source).resolve()
        if not source.is_file():
            unresolved.append(original)
            continue
        asset_name = source.name
        texture.attrib["file"] = asset_name
        assets[asset_name] = source.read_bytes()

    if unresolved:
        raise FileNotFoundError(
            f"{xml_path} 引用的 Mesh 未找到：{', '.join(unresolved)}"
        )
    xml = ET.tostring(root, encoding="unicode")
    return mujoco.MjModel.from_xml_string(xml, assets=assets)


def load_model(product_id: str, model_name: str | None = None) -> tuple[ProductSpec, ModelSpec, mujoco.MjModel]:
    """加载指定产品模型；未给出模型名时使用该产品默认模型。"""
    product = load_product(product_id)
    selected = model_name or product.default_model
    try:
        model_spec = product.models[selected]
    except KeyError as exc:
        choices = ", ".join(product.models)
        raise KeyError(f"产品 {product_id} 没有模型 {selected!r}；可选模型：{choices}") from exc

    model = _load_composed_model(product, model_spec.path)
    return product, model_spec, model


def missing_required_joints(product: ProductSpec, model: mujoco.MjModel) -> tuple[str, ...]:
    """检查模型是否具有产品接口要求的关节。"""
    return tuple(
        name
        for name in product.required_joints
        if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name) < 0
    )
