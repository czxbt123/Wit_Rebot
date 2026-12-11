"""Build the Web session model from its independent robot configuration."""

from __future__ import annotations

from functools import lru_cache
from pathlib import Path
from xml.etree import ElementTree as ET

import xacro

try:
    from wit_core.config.effective import (
        accessory_definitions,
        accessory_selection,
        instance_profile,
        update_accessory_selection,
    )
except ImportError:
    from WIT_core.wit_core.config.effective import (
        accessory_definitions,
        accessory_selection,
        instance_profile,
        update_accessory_selection,
    )


XACRO_NAME = "Wit_Rebot_HT.xacro"
ACCESSORIES_NAME = "Wit_Rebot_HT_accessories.yaml"
PACKAGE_PREFIX = "package://wit_description_ros/"


def _repository(description: Path) -> Path:
    return description.resolve().parent


def web_configuration_path(description: Path) -> Path:
    return instance_profile(_repository(description))[0]


def web_configuration(description: Path) -> dict:
    return instance_profile(_repository(description))[1]


def accessory_configuration(description: Path) -> dict:
    """Return accessories used by both Web rendering and its local witd."""
    return accessory_selection(_repository(description))


def accessory_options(description: Path) -> dict:
    _path, definitions = accessory_definitions(_repository(description))
    return {"camera_models": sorted(definitions.get("camera_profiles", {}))}


def update_accessory_configuration(description: Path, value: dict) -> dict:
    """Atomically update Web's robot session after validating product facts."""
    return update_accessory_selection(value, _repository(description))


def selected_camera_mesh(description: Path) -> Path | None:
    """Resolve the configured camera mesh used by compatibility endpoints."""
    _path, value = accessory_definitions(_repository(description))
    camera = accessory_configuration(description)["camera"]
    if not camera["enabled"]:
        return None
    profile = value["camera_profiles"][camera["model"]]
    mesh = profile.get("mesh")
    if not isinstance(mesh, str) or not mesh:
        raise RuntimeError(f"相机 {camera['model']} 缺少 mesh 配置")
    return description / "meshes" / mesh


def model_signature(description: Path) -> tuple[tuple[str, int, int], ...]:
    """Fingerprint inputs so a changed YAML is picked up without stale URDF."""
    paths = (
        description / "urdf" / XACRO_NAME,
        description / "urdf" / ACCESSORIES_NAME,
        web_configuration_path(description),
    )
    result = []
    for path in paths:
        stat = path.stat()
        result.append((str(path), stat.st_mtime_ns, stat.st_size))
    return tuple(result)


@lru_cache(maxsize=4)
def _expand_cached(
    description_text: str,
    signature: tuple[tuple[str, int, int], ...],
    camera_enabled: bool,
    camera_model: str,
    rings_enabled: bool,
    handle_enabled: bool,
) -> str:
    del signature  # Used only as the cache key.
    description = Path(description_text)
    xacro_path = description / "urdf" / XACRO_NAME
    mappings = {
        "use_collisions": "true",
        "use_mesh_collisions": "true",
        "with_camera": "true",
        "accessory_camera_enabled": "true" if camera_enabled else "false",
        "accessory_camera_model": camera_model,
        "accessory_finger_rings_enabled": "true" if rings_enabled else "false",
        "accessory_handle_enabled": "true" if handle_enabled else "false",
    }
    try:
        expanded = xacro.process_file(str(xacro_path), mappings=mappings).toxml()
    except Exception as error:
        raise RuntimeError(f"Wit_Rebot_HT.xacro 展开失败：{error}") from error
    try:
        root = ET.fromstring(expanded)
    except ET.ParseError as error:
        raise RuntimeError(f"xacro 输出不是有效 URDF：{error}") from error
    for mesh in root.iter("mesh"):
        filename = mesh.attrib.get("filename", "")
        if filename.startswith("../meshes/"):
            mesh.attrib["filename"] = PACKAGE_PREFIX + filename.removeprefix("../")
    return ET.tostring(root, encoding="unicode")


def active_urdf(description: Path) -> str:
    """Expand the canonical robot with Web's session accessory choices."""
    accessories = accessory_configuration(description)
    return _expand_cached(
        str(description.resolve()),
        model_signature(description),
        accessories["camera"]["enabled"],
        accessories["camera"]["model"],
        accessories["finger_rings"]["enabled"],
        accessories["handle"]["enabled"],
    )
