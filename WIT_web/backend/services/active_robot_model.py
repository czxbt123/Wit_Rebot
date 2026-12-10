"""Build the Web session model from its independent robot configuration."""

from __future__ import annotations

from functools import lru_cache
import os
from pathlib import Path
import shutil
import subprocess
from tempfile import NamedTemporaryFile
from xml.etree import ElementTree as ET

import yaml


XACRO_NAME = "Wit_Rebot_HT.xacro"
ACCESSORIES_NAME = "Wit_Rebot_HT_accessories.yaml"
WEB_CONFIG_NAME = "Wit_Rebot_web.yaml"
PACKAGE_PREFIX = "package://wit_description_ros/"


def _mapping(path: Path) -> dict:
    value = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    if not isinstance(value, dict):
        raise RuntimeError(f"{path} 必须包含 YAML 映射")
    return value


def web_configuration_path(description: Path) -> Path:
    return description.parent / "WIT_web" / "config" / WEB_CONFIG_NAME


def web_configuration(description: Path) -> dict:
    path = web_configuration_path(description)
    value = _mapping(path)
    if value.get("schema_version") != 1:
        raise RuntimeError(f"{path}: schema_version 必须为 1")
    return value


def accessory_configuration(description: Path) -> dict:
    """Return accessories used by both Web rendering and its local witd."""
    definitions = _mapping(description / "urdf" / ACCESSORIES_NAME)
    model = web_configuration(description).get("model", {})
    value = model.get("accessories", {})
    return _validate_accessories(definitions, value)


def _validate_accessories(definitions: dict, value: dict) -> dict:
    camera = value.get("camera", {})
    rings = value.get("finger_rings", {})
    handle = value.get("handle", {})
    profiles = definitions.get("camera_profiles", {})
    enabled = camera.get("enabled")
    model = camera.get("model")
    if not isinstance(enabled, bool):
        raise RuntimeError("Web model.accessories.camera.enabled 必须为布尔值")
    if model not in profiles:
        raise RuntimeError(f"Web 配置了未知相机型号：{model}")
    if not isinstance(rings.get("enabled"), bool):
        raise RuntimeError("Web model.accessories.finger_rings.enabled 必须为布尔值")
    if not isinstance(handle.get("enabled"), bool):
        raise RuntimeError("Web model.accessories.handle.enabled 必须为布尔值")
    return {
        "camera": {"enabled": enabled, "model": str(model)},
        "finger_rings": {"enabled": rings["enabled"]},
        "handle": {"enabled": handle["enabled"]},
    }


def accessory_options(description: Path) -> dict:
    definitions = _mapping(description / "urdf" / ACCESSORIES_NAME)
    return {"camera_models": sorted(definitions.get("camera_profiles", {}))}


def update_accessory_configuration(description: Path, value: dict) -> dict:
    """Atomically update Web's robot session after validating product facts."""
    definitions = _mapping(description / "urdf" / ACCESSORIES_NAME)
    validated = _validate_accessories(definitions, value)
    path = web_configuration_path(description)
    configuration = web_configuration(description)
    configuration.setdefault("model", {})["accessories"] = validated
    with NamedTemporaryFile(
        "w", encoding="utf-8", dir=path.parent, prefix=path.name, delete=False
    ) as stream:
        yaml.safe_dump(configuration, stream, allow_unicode=True, sort_keys=False)
        temporary = Path(stream.name)
    temporary.replace(path)
    return validated


def selected_camera_mesh(description: Path) -> Path | None:
    """Resolve the configured camera mesh used by compatibility endpoints."""
    value = _mapping(description / "urdf" / ACCESSORIES_NAME)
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


def _xacro_executable() -> Path:
    configured = os.environ.get("WIT_XACRO_EXECUTABLE")
    candidates = [
        Path(configured).expanduser() if configured else None,
        Path(found) if (found := shutil.which("xacro")) else None,
        Path("/opt/ros/humble/bin/xacro"),
    ]
    for candidate in candidates:
        if candidate is not None and candidate.is_file():
            return candidate
    raise RuntimeError(
        "未找到 xacro；请安装 ros-humble-xacro 或设置 WIT_XACRO_EXECUTABLE"
    )


def _xacro_environment(executable: Path) -> dict[str, str]:
    env = os.environ.copy()
    # Some Ubuntu ROS installations do not expose the ament Python path to
    # desktop launchers.  The xacro entry point uses /usr/bin/python3, so make
    # its pure-Python package discoverable without changing the Web venv.
    prefix = executable.parent.parent
    candidates = sorted((prefix / "local/lib").glob("python*/dist-packages/xacro"))
    if candidates:
        site = str(candidates[-1].parent)
        current = env.get("PYTHONPATH", "")
        env["PYTHONPATH"] = site if not current else f"{site}{os.pathsep}{current}"
    return env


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
    executable = _xacro_executable()
    completed = subprocess.run(
        [
            str(executable),
            str(xacro_path),
            "use_collisions:=true",
            "use_mesh_collisions:=true",
            "with_camera:=true",
            f"accessory_camera_enabled:={'true' if camera_enabled else 'false'}",
            f"accessory_camera_model:={camera_model}",
            f"accessory_finger_rings_enabled:={'true' if rings_enabled else 'false'}",
            f"accessory_handle_enabled:={'true' if handle_enabled else 'false'}",
        ],
        cwd=xacro_path.parent,
        env=_xacro_environment(executable),
        check=False,
        capture_output=True,
        text=True,
        timeout=15,
    )
    if completed.returncode != 0:
        detail = completed.stderr.strip() or completed.stdout.strip()
        raise RuntimeError(f"Wit_Rebot_HT.xacro 展开失败：{detail}")
    try:
        root = ET.fromstring(completed.stdout)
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
