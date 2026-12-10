"""Resolve the one effective robot instance shared by every application."""

from __future__ import annotations

from copy import deepcopy
import hashlib
import math
import os
from pathlib import Path
import subprocess
from tempfile import NamedTemporaryFile
from typing import Any

import yaml


def repository_root(repository: str | Path | None = None) -> Path:
    if repository is not None:
        root = Path(repository).expanduser().resolve()
    elif configured := os.environ.get("WIT_REBOT_ROOT"):
        root = Path(configured).expanduser().resolve()
    else:
        root = Path(__file__).resolve().parents[3]
    if not (root / "configs/active.yaml").is_file():
        raise FileNotFoundError(f"Wit_Rebot repository is invalid: {root}")
    return root


def load_yaml(path: str | Path) -> dict[str, Any]:
    source = Path(path)
    value = yaml.safe_load(source.read_text(encoding="utf-8")) or {}
    if not isinstance(value, dict):
        raise RuntimeError(f"{source} must contain a YAML mapping")
    return value


def active_profile(repository: str | Path | None = None) -> dict[str, Any]:
    root = repository_root(repository)
    profile = load_yaml(root / "configs/active.yaml")
    expected = os.environ.get("WIT_EXPECTED_PRODUCT", "").strip()
    actual = str(profile.get("product", "")).strip()
    if expected and actual != expected:
        raise RuntimeError(
            f"selected product {expected!r} 与 configs/active.yaml不一致 "
            f"(active product: {actual!r})"
        )
    return profile


def active_file(
    key: str, repository: str | Path | None = None
) -> tuple[Path, dict[str, Any]]:
    root = repository_root(repository)
    relative = active_profile(root).get(key)
    if not isinstance(relative, str) or not relative:
        raise RuntimeError(f"configs/active.yaml is missing {key}")
    path = (root / relative).resolve()
    return path, load_yaml(path)


def active_controller(
    name: str, repository: str | Path | None = None
) -> tuple[Path, dict[str, Any]]:
    root = repository_root(repository)
    controllers = active_profile(root).get("controllers", {})
    relative = controllers.get(name) if isinstance(controllers, dict) else None
    if not isinstance(relative, str) or not relative:
        raise RuntimeError(f"configs/active.yaml is missing controllers.{name}")
    path = (root / relative).resolve()
    return path, load_yaml(path)


def instance_profile(
    repository: str | Path | None = None,
) -> tuple[Path, dict[str, Any]]:
    path, value = active_file("instance", repository)
    active = active_profile(repository)
    if value.get("product") != active.get("product"):
        raise RuntimeError(f"{path}: instance product does not match configs/active.yaml")
    return path, value


def accessory_definitions(
    repository: str | Path | None = None,
) -> tuple[Path, dict[str, Any]]:
    root = repository_root(repository)
    _, robot = active_file("robot_profile", root)
    relative = robot.get("description", {}).get("accessories")
    if not isinstance(relative, str) or not relative:
        raise RuntimeError("active robot has no description.accessories")
    path = (root / relative).resolve()
    return path, load_yaml(path)


def _validate_accessories(definitions: dict, selected: dict) -> dict:
    camera = selected.get("camera", {})
    rings = selected.get("finger_rings", {})
    handle = selected.get("handle", {})
    enabled = camera.get("enabled")
    model = camera.get("model")
    if not isinstance(enabled, bool):
        raise RuntimeError("accessories.camera.enabled must be boolean")
    if model not in definitions.get("camera_profiles", {}):
        raise RuntimeError(f"unknown camera model: {model}")
    if not isinstance(rings.get("enabled"), bool):
        raise RuntimeError("accessories.finger_rings.enabled must be boolean")
    if not isinstance(handle.get("enabled"), bool):
        raise RuntimeError("accessories.handle.enabled must be boolean")
    return {
        "camera": {"enabled": enabled, "model": str(model)},
        "finger_rings": {"enabled": rings["enabled"]},
        "handle": {"enabled": handle["enabled"]},
    }


def accessory_selection(repository: str | Path | None = None) -> dict:
    _, definitions = accessory_definitions(repository)
    _, instance = instance_profile(repository)
    return _validate_accessories(definitions, instance.get("accessories", {}))


def update_accessory_selection(
    selected: dict, repository: str | Path | None = None
) -> dict:
    path, instance = instance_profile(repository)
    _, definitions = accessory_definitions(repository)
    value = _validate_accessories(definitions, selected)
    instance["accessories"] = value
    with NamedTemporaryFile(
        "w", encoding="utf-8", dir=path.parent, prefix=path.name, delete=False
    ) as stream:
        yaml.safe_dump(instance, stream, allow_unicode=True, sort_keys=False)
        temporary = Path(stream.name)
    temporary.replace(path)
    return deepcopy(value)


def effective_profile(repository: str | Path | None = None) -> dict:
    root = repository_root(repository)
    active_path = root / "configs/active.yaml"
    instance_path, instance = instance_profile(root)
    definitions_path, _ = accessory_definitions(root)
    selected = accessory_selection(root)
    digest = hashlib.sha256()
    for path in (active_path, instance_path, definitions_path):
        digest.update(path.read_bytes())
    return {
        "active": active_profile(root),
        "instance": instance,
        "accessories": selected,
        "configuration_hash": digest.hexdigest(),
        "repository": str(root),
    }


def _validated_payload(payload: dict, path: Path) -> dict:
    try:
        mass = float(payload["mass_kg"])
        center = [float(value) for value in payload["center_of_mass_m"]]
        inertia = [[float(value) for value in row] for row in payload["inertia_kg_m2"]]
    except (KeyError, TypeError, ValueError) as exc:
        raise RuntimeError(f"{path}: invalid payload values") from exc
    if not math.isfinite(mass) or mass < 0.0:
        raise RuntimeError(f"{path}: mass_kg must be finite and non-negative")
    if len(center) != 3 or len(inertia) != 3 or any(len(row) != 3 for row in inertia):
        raise RuntimeError(f"{path}: payload needs a 3D center and 3x3 inertia")
    result = dict(payload)
    result.update(mass_kg=mass, center_of_mass_m=center, inertia_kg_m2=inertia)
    if not isinstance(result.get("frame"), str) or not result["frame"]:
        raise RuntimeError(f"{path}: payload frame is missing")
    return result


def active_payload(
    override: str | Path | None = None,
    repository: str | Path | None = None,
) -> tuple[Path, dict]:
    """Resolve payload from the active instance, never from a UI-local copy."""
    root = repository_root(repository)
    if override is not None:
        path = Path(override).expanduser().resolve()
        return path, _validated_payload(load_yaml(path), path)
    definitions_path, definitions = accessory_definitions(root)
    selected = accessory_selection(root)
    camera = selected["camera"]
    synthesized = bool(camera["enabled"])
    if camera["enabled"]:
        payload = definitions["camera_profiles"][camera["model"]]
        path = definitions_path
    else:
        path, payload = active_file("payload", root)
    result = _validated_payload(payload, path)
    parts = []
    if selected["finger_rings"]["enabled"]:
        parts.extend(("left_ring", "right_ring"))
    if selected["handle"]["enabled"]:
        parts.append("handle")
    if parts:
        synthesized = True
        result = _combine_payload(
            result,
            root / active_file("robot_profile", root)[1]["description"]["urdf"],
            {name: definitions["parts"][name] for name in parts},
        )
    if synthesized:
        path = _payload_snapshot(result)
    return path, result


def _payload_snapshot(payload: dict) -> Path:
    """Materialize an effective payload for legacy subprocess arguments."""
    content = yaml.safe_dump(payload, allow_unicode=True, sort_keys=False)
    cache = Path.home() / ".cache/wit_rebot/payloads"
    cache.mkdir(parents=True, exist_ok=True)
    path = cache / (hashlib.sha256(content.encode("utf-8")).hexdigest() + ".yaml")
    if not path.is_file():
        with NamedTemporaryFile(
            "w", encoding="utf-8", dir=cache, prefix="payload_", delete=False
        ) as stream:
            stream.write(content)
            temporary = Path(stream.name)
        temporary.replace(path)
    return path


def _combine_payload(payload: dict, model_path: Path, parts: dict) -> dict:
    """Aggregate optional wrist parts in the selected payload frame."""
    try:
        import numpy as np
        import pinocchio as pin
    except ImportError as exc:
        raise RuntimeError(
            "installed rings/handle require wit-core[runtime] (numpy and pinocchio)"
        ) from exc
    model = pin.buildModelFromUrdf(str(model_path))
    names = {payload["frame"], *(part["frame"] for part in parts.values())}
    if any(not model.existFrame(name) for name in names):
        raise RuntimeError("payload/accessory frame is absent from the active URDF")
    target = model.frames[model.getFrameId(payload["frame"])]
    if any(model.frames[model.getFrameId(name)].parentJoint != target.parentJoint for name in names):
        raise RuntimeError("payload and wrist accessories must share one parent joint")

    def inertia(value: dict):
        return pin.Inertia(
            value["mass_kg"],
            np.asarray(value["center_of_mass_m"]),
            np.asarray(value["inertia_kg_m2"]),
        )

    combined = inertia(payload)
    for part in parts.values():
        frame = model.frames[model.getFrameId(part["frame"])]
        combined += (target.placement.inverse() * frame.placement).act(inertia(part))
    return dict(
        payload,
        payload="+".join([str(payload.get("payload", "custom")), *parts]),
        mass_kg=float(combined.mass),
        center_of_mass_m=combined.lever.tolist(),
        inertia_kg_m2=combined.inertia.tolist(),
        ht_accessory_parts={name: part["mass_kg"] for name, part in parts.items()},
    )


def payload_arguments(payload: dict) -> list[str]:
    return [
        "--payload-frame", str(payload["frame"]),
        "--payload-mass-kg", f"{float(payload['mass_kg']):.17g}",
        "--payload-com-m", ",".join(f"{float(v):.17g}" for v in payload["center_of_mass_m"]),
        "--payload-inertia-kg-m2", ",".join(
            f"{float(v):.17g}" for row in payload["inertia_kg_m2"] for v in row
        ),
    ]


def _compiled_pinocchio_library_dir(executable: Path | None) -> Path | None:
    if executable is None:
        return None
    cache = executable.resolve().parents[1] / "CMakeCache.txt"
    if not cache.is_file():
        return None
    for line in cache.read_text(encoding="utf-8", errors="ignore").splitlines():
        if line.startswith("pinocchio_DIR:") and "=" in line:
            cmake_dir = Path(line.split("=", 1)[1]).expanduser()
            if len(cmake_dir.parents) >= 2:
                library_dir = cmake_dir.parents[1]
                if (library_dir / "libpinocchio_default.so").is_file():
                    return library_dir.resolve()
    return None


def witd_environment(
    executable: str | Path | None = None,
    repository: str | Path | None = None,
) -> dict[str, str]:
    """Build a loader-safe environment for the active HT runtime."""
    root = repository_root(repository)
    executable_path = Path(executable) if executable is not None else None
    environment = os.environ.copy()
    library_dirs: list[Path] = []
    compiled = _compiled_pinocchio_library_dir(executable_path)
    if compiled is not None:
        library_dirs.append(compiled)
    configured = environment.get("WIT_HIGH_TORQUE_LIBRARY_DIR", "").strip()
    if configured:
        library_dirs.append(Path(configured).expanduser())
    library_dirs.extend(
        sorted((root / "miniforge3/envs/panthera/lib").glob(
            "python*/site-packages/hightorque_robot"
        ))
    )
    valid: list[Path] = []
    for path in library_dirs:
        resolved = path.resolve()
        if resolved.is_dir() and resolved not in valid:
            valid.append(resolved)
    if valid:
        environment["LD_LIBRARY_PATH"] = os.pathsep.join(map(str, valid))
    else:
        environment.pop("LD_LIBRARY_PATH", None)
    return environment


def find_witd(
    configured: str | Path | None = None,
    repository: str | Path | None = None,
) -> Path:
    root = repository_root(repository)
    if configured:
        candidate = Path(configured)
        candidate = candidate if candidate.is_absolute() else root / candidate
        if candidate.is_file():
            return candidate.resolve()
        raise FileNotFoundError(f"configured witd does not exist: {candidate}")
    candidates: list[Path] = []
    try:
        _, deployment = active_file("deployment", root)
        executable = deployment.get("runtime", {}).get("executable")
        if executable:
            candidates.append(root / str(executable))
    except (KeyError, RuntimeError, FileNotFoundError):
        pass
    candidates.extend((
        root / "build/cpp-pinocchio-fresh/WIT_runtime/witd",
        root / "build/cpp-pinocchio/WIT_runtime/witd",
        root / "build/WIT_runtime/witd",
    ))
    for candidate in candidates:
        if candidate.is_file():
            return candidate.resolve()
    raise FileNotFoundError("witd is not built; checked:\n" + "\n".join(map(str, candidates)))


def verify_witd(
    configured: str | Path | None = None,
    repository: str | Path | None = None,
) -> Path:
    root = repository_root(repository)
    executable = find_witd(configured, root)
    result = subprocess.run(
        [str(executable), "--version"], cwd=root,
        env=witd_environment(executable, root), text=True,
        capture_output=True, timeout=10.0, check=False,
    )
    if result.returncode != 0:
        details = (result.stderr or result.stdout).strip() or "no error output"
        raise RuntimeError(f"witd loader check failed: {executable}\n{details}")
    return executable
