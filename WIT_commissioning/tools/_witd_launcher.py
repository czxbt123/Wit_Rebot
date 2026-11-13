"""Shared configuration helpers for Python launchers that delegate to witd."""

from __future__ import annotations

from pathlib import Path

import yaml


PROJECT_ROOT = Path(__file__).resolve().parents[2]
ACTIVE_PATH = PROJECT_ROOT / "platform/active.yaml"


def load_yaml(path: Path) -> dict:
    data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    if not isinstance(data, dict):
        raise RuntimeError(f"{path} 必须包含 YAML 映射")
    return data


def active_profile() -> dict:
    return load_yaml(ACTIVE_PATH)


def active_package(name: str) -> tuple[Path, dict]:
    active = active_profile()
    packages = active.get("packages", {})
    relative = packages.get(name) if isinstance(packages, dict) else None
    if not isinstance(relative, str) or not relative:
        raise RuntimeError(f"platform/active.yaml 缺少 packages.{name}")
    path = PROJECT_ROOT / relative
    return path, load_yaml(path)


def commissioning_profile() -> dict:
    return active_package("commissioning")[1]


def active_file(key: str) -> tuple[Path, dict]:
    active = active_profile()
    relative = active.get(key)
    if not isinstance(relative, str) or not relative:
        raise RuntimeError(f"platform/active.yaml 缺少 {key}")
    path = PROJECT_ROOT / relative
    return path, load_yaml(path)


def active_controller(name: str) -> tuple[Path, dict]:
    active = active_profile()
    controllers = active.get("controllers", {})
    relative = controllers.get(name) if isinstance(controllers, dict) else None
    if not isinstance(relative, str) or not relative:
        raise RuntimeError(f"platform/active.yaml 缺少 controllers.{name}")
    path = PROJECT_ROOT / relative
    return path, load_yaml(path)


def find_witd(configured: str | None = None) -> Path:
    relative = configured or commissioning_profile().get(
        "witd",
        "build/cpp-pinocchio-fresh/WIT_runtime/witd",
    )
    candidates = [
        PROJECT_ROOT / str(relative),
        PROJECT_ROOT / "build/cpp-pinocchio/WIT_runtime/witd",
        PROJECT_ROOT / "build/WIT_runtime/witd",
    ]
    for candidate in candidates:
        if candidate.is_file():
            return candidate
    rendered = "\n".join(f"  - {path}" for path in candidates)
    raise FileNotFoundError(
        "没有找到带 Pinocchio 的 witd，请先编译。检查过：\n" + rendered,
    )
