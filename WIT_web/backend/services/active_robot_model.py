"""Build the Web robot model from the repository's active accessory config."""

from __future__ import annotations

from functools import lru_cache
import os
from pathlib import Path
import shutil
import subprocess
from xml.etree import ElementTree as ET

import yaml


XACRO_NAME = "Wit_Rebot_HT.xacro"
ACCESSORIES_NAME = "Wit_Rebot_HT_accessories.yaml"
PACKAGE_PREFIX = "package://wit_description_ros/"


def _mapping(path: Path) -> dict:
    value = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    if not isinstance(value, dict):
        raise RuntimeError(f"{path} 必须包含 YAML 映射")
    return value


def accessory_configuration(description: Path) -> dict:
    """Return a validated, small public view of the active accessories."""
    path = description / "urdf" / ACCESSORIES_NAME
    value = _mapping(path)
    camera = value.get("camera", {})
    rings = value.get("finger_rings", {})
    handle = value.get("handle", {})
    profiles = value.get("camera_profiles", {})
    enabled = camera.get("enabled")
    model = camera.get("model")
    if enabled not in (0, 1):
        raise RuntimeError("camera.enabled 必须为 0 或 1")
    if model not in profiles:
        raise RuntimeError(f"未知相机型号：{model}")
    if rings.get("enabled") not in (0, 1):
        raise RuntimeError("finger_rings.enabled 必须为 0 或 1")
    if handle.get("enabled") not in (0, 1):
        raise RuntimeError("handle.enabled 必须为 0 或 1")
    return {
        "camera": {"enabled": bool(enabled), "model": str(model)},
        "finger_rings": {"enabled": bool(rings["enabled"])},
        "handle": {"enabled": bool(handle["enabled"])},
    }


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
    """Expand the canonical Xacro with the current accessory YAML."""
    # Validate first to provide a short actionable error instead of a Xacro
    # expression traceback.
    accessory_configuration(description)
    return _expand_cached(str(description.resolve()), model_signature(description))
