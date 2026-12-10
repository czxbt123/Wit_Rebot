"""Shared configuration helpers for Python launchers that delegate to witd."""

from __future__ import annotations

from pathlib import Path

import yaml

try:
    from wit_core.config.effective import (
        active_controller as _core_active_controller,
        active_file as _core_active_file,
        active_payload as _core_active_payload,
        active_profile as _core_active_profile,
        payload_arguments as _core_payload_arguments,
        find_witd as _core_find_witd,
        verify_witd as _core_verify_witd,
        witd_environment as _core_witd_environment,
    )
except ImportError:  # Source checkout without an editable wit-core install.
    from WIT_core.wit_core.config.effective import (
        active_controller as _core_active_controller,
        active_file as _core_active_file,
        active_payload as _core_active_payload,
        active_profile as _core_active_profile,
        payload_arguments as _core_payload_arguments,
        find_witd as _core_find_witd,
        verify_witd as _core_verify_witd,
        witd_environment as _core_witd_environment,
    )


PROJECT_ROOT = Path(__file__).resolve().parents[2]
ACTIVE_PATH = PROJECT_ROOT / "configs/active.yaml"


def load_yaml(path: Path) -> dict:
    data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    if not isinstance(data, dict):
        raise RuntimeError(f"{path} 必须包含 YAML 映射")
    return data


def active_profile() -> dict:
    return _core_active_profile(PROJECT_ROOT)


def commissioning_profile() -> dict:
    return active_file("commissioning")[1]


def active_file(key: str) -> tuple[Path, dict]:
    return _core_active_file(key, PROJECT_ROOT)


def active_controller(name: str) -> tuple[Path, dict]:
    return _core_active_controller(name, PROJECT_ROOT)


def active_payload(
    override: Path | None = None,
    accessory_selection: dict | None = None,
) -> tuple[Path, dict]:
    """Load the selected fixed payload, with an optional per-session override."""
    if accessory_selection is not None:
        raise RuntimeError(
            "per-application accessory overrides were removed; update the active instance"
        )
    return _core_active_payload(override, PROJECT_ROOT)


def payload_arguments(payload: dict) -> list[str]:
    """Convert a validated payload profile to witd command-line fields."""
    return _core_payload_arguments(payload)


def find_witd(configured: str | None = None) -> Path:
    return _core_find_witd(configured, PROJECT_ROOT)


def witd_environment(executable: Path | None = None) -> dict[str, str]:
    """Return an isolated environment for the non-ROS hardware runtime.

    Panthera's official Python SDK bundles ``libserialport.so.0`` beside its
    extension module.  Development builds may link that library without
    installing it system-wide. ROS2 also exports its own Pinocchio, Coal,
    Boost and URDF libraries. Mixing those with the CMake build's cmeel stack
    can load two incompatible ABIs and crash at process exit, so witd does not
    inherit the caller's ROS ``LD_LIBRARY_PATH``.
    """
    return _core_witd_environment(executable, PROJECT_ROOT)


def verify_witd(configured: str | None = None) -> Path:
    """Check that witd and its current shared libraries can start safely.

    ``--version`` never opens a motor transport. Running it before an
    interactive confirmation catches stale executables and loader/ABI errors
    before the operator prepares the real arm for motion.
    """
    return _core_verify_witd(configured, PROJECT_ROOT)
