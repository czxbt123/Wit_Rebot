"""Expand the same HT accessory selection used by commissioning and witd."""

from __future__ import annotations

from functools import lru_cache
import os
from pathlib import Path
from tempfile import NamedTemporaryFile
from threading import RLock
from xml.etree import ElementTree as ET

import xacro
import yaml


XACRO_NAME = "Wit_Rebot_HT.xacro"
ACCESSORIES_NAME = "Wit_Rebot_HT_accessories.yaml"
PACKAGE_PREFIX = "package://wit_description_ros/"
_PARTS = ("camera", "finger_rings", "handle")
_MODEL_LOCK = RLock()


def _accessories(description: Path) -> Path:
    active = yaml.safe_load((description.parent / "configs/active.yaml").read_bytes())
    if active.get("product") != "WIT_REBOT_HT_V1":
        raise ValueError("此上位机需要在 configs/active.yaml 中选择 WIT_REBOT_HT_V1")
    return description / "urdf" / ACCESSORIES_NAME


def _selection(value: dict, profiles: dict) -> dict:
    result = {}
    for part in _PARTS:
        enabled = value.get(part, {}).get("enabled")
        if enabled not in (0, 1):
            raise ValueError(f"{part}.enabled 必须为 0 或 1")
        result[part] = {"enabled": bool(enabled)}
    model = value["camera"].get("model")
    if not isinstance(model, str) or model not in profiles:
        raise ValueError(f"未定义的 HT 相机型号 {model!r}")
    result["camera"]["model"] = model
    return result


def accessory_configuration(description: Path) -> dict:
    value = yaml.safe_load(_accessories(description).read_bytes())
    return _selection(value, value["camera_profiles"])


def accessory_options(description: Path) -> dict:
    value = yaml.safe_load(_accessories(description).read_bytes())
    return {"camera_models": sorted(value["camera_profiles"])}


def update_accessory_configuration(description: Path, value: dict) -> dict:
    """Change only four scalars, preserving CAD data, comments and file mode."""
    with _MODEL_LOCK:
        path = _accessories(description)
        original = path.read_bytes()
        text = original.decode("utf-8")
        data = yaml.safe_load(text)
        selection = _selection(value, data["camera_profiles"])
        nodes = {key.value: node for key, node in yaml.compose(text).value}
        changes = []
        for part, fields in selection.items():
            current = {key.value: node for key, node in nodes[part].value}
            for name, field in fields.items():
                node = current.get(name)
                if not isinstance(node, yaml.ScalarNode):
                    raise ValueError(f"配件字段无效 {part}.{name}")
                replacement = str(int(field)) if name == "enabled" else field
                changes.append((node.start_mark.index, node.end_mark.index, replacement))
                data[part][name] = int(field) if name == "enabled" else field
        for start, end, replacement in sorted(changes, reverse=True):
            text = text[:start] + replacement + text[end:]
        if yaml.safe_load(text) != data:
            raise ValueError("配件配置写入校验失败")
        with NamedTemporaryFile(dir=path.parent, delete=False) as fp:
            tmp = Path(fp.name)
            fp.write(text.encode("utf-8"))
        try:
            tmp.chmod(path.stat().st_mode)
            if path.read_bytes() != original:
                raise RuntimeError("配件配置已被其他程序修改，请刷新后重试")
            os.replace(tmp, path)
        finally:
            tmp.unlink(missing_ok=True)
        _expand_cached.cache_clear()
        return selection


def model_signature(description: Path) -> tuple:
    result = []
    for path in (description / "urdf" / XACRO_NAME, _accessories(description)):
        stat = path.stat()
        result.append((str(path), stat.st_mtime_ns, stat.st_size))
    return tuple(result)


@lru_cache(maxsize=4)
def _expand_cached(signature: tuple) -> str:
    xacro_path = signature[0][0]
    try:
        expanded = xacro.process_file(xacro_path).toxml()
        root = ET.fromstring(expanded)
    except Exception as error:
        raise RuntimeError(f"Wit_Rebot_HT.xacro 展开失败，{error}") from error
    for mesh in root.iter("mesh"):
        filename = mesh.attrib.get("filename", "")
        if filename.startswith("../meshes/"):
            mesh.attrib["filename"] = PACKAGE_PREFIX + filename.removeprefix("../")
    return ET.tostring(root, encoding="unicode")


def active_urdf(description: Path) -> str:
    with _MODEL_LOCK:
        return _expand_cached(model_signature(description))
