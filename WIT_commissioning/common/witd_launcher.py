"""Shared configuration helpers for Python launchers that delegate to witd."""

from __future__ import annotations

import hashlib
import math
import os
from pathlib import Path
import subprocess
from tempfile import NamedTemporaryFile

import yaml


PROJECT_ROOT = Path(__file__).resolve().parents[2]
ACTIVE_PATH = PROJECT_ROOT / "configs/active.yaml"


def load_yaml(path: Path) -> dict:
    data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    if not isinstance(data, dict):
        raise RuntimeError(f"{path} 必须包含 YAML 映射")
    return data


def active_profile() -> dict:
    profile = load_yaml(ACTIVE_PATH)
    expected = os.environ.get("WIT_EXPECTED_PRODUCT", "").strip()
    actual = str(profile.get("product", "")).strip()
    if expected and actual != expected:
        raise RuntimeError(
            "ROS2选择的产品与configs/active.yaml不一致，已拒绝启动硬件任务：\n"
            f"  ROS2产品：{expected}\n"
            f"  active.yaml：{actual or '未配置'}\n"
            "请先完整切换active.yaml中的robot、calibration、deployment、"
            "payload和controllers，不能只切换ROS2工作区。"
        )
    return profile


def commissioning_profile() -> dict:
    return active_file("commissioning")[1]


def active_file(key: str) -> tuple[Path, dict]:
    active = active_profile()
    relative = active.get(key)
    if not isinstance(relative, str) or not relative:
        raise RuntimeError(f"configs/active.yaml 缺少 {key}")
    path = PROJECT_ROOT / relative
    return path, load_yaml(path)


def active_controller(name: str) -> tuple[Path, dict]:
    active = active_profile()
    controllers = active.get("controllers", {})
    relative = controllers.get(name) if isinstance(controllers, dict) else None
    if not isinstance(relative, str) or not relative:
        raise RuntimeError(f"configs/active.yaml 缺少 controllers.{name}")
    path = PROJECT_ROOT / relative
    return path, load_yaml(path)


def active_payload(
    override: Path | None = None,
    accessory_selection: dict | None = None,
) -> tuple[Path, dict]:
    """Load the selected fixed payload, with an optional per-session override."""
    profile = active_profile()
    accessories = None
    camera_model = None
    accessories_path = PROJECT_ROOT / "WIT_description/urdf/Wit_Rebot_HT_accessories.yaml"
    if profile.get("product") == "WIT_REBOT_HT_V1":
        accessories = load_yaml(accessories_path)
        if accessory_selection is not None:
            selected = accessory_selection.get("model", {}).get(
                "accessories", accessory_selection.get("accessories", accessory_selection)
            )
            camera = selected.get("camera", {})
            rings = selected.get("finger_rings", {})
            handle = selected.get("handle", {})
            accessories["camera"] = {
                "enabled": int(bool(camera.get("enabled"))),
                "model": camera.get("model"),
            }
            accessories["finger_rings"] = {"enabled": int(bool(rings.get("enabled")))}
            accessories["handle"] = {"enabled": int(bool(handle.get("enabled")))}
        for name in ("camera", "finger_rings", "handle"):
            if accessories[name]["enabled"] not in (0, 1):
                raise RuntimeError(f"{accessories_path}: {name}.enabled 必须为 0 或 1")
        if override is None and accessories["camera"]["enabled"]:
            camera_model = accessories["camera"].get("model")
            if not isinstance(camera_model, str) or not camera_model:
                raise RuntimeError(f"{accessories_path}: camera.model 必须指定相机型号")
        elif override is not None:
            # Keep explicit --payload paths from the earlier split configuration usable.
            legacy_profiles = {
                PROJECT_ROOT / "configs/payloads/Wit_Rebot_HT_camera_cad.yaml": "gemini_pro_plus",
                accessories_path.with_name("Wit_Rebot_HT_Gemini_Pro_Plus.yaml"): "gemini_pro_plus",
                accessories_path.with_name("Wit_Rebot_HT_RealSense_D405.yaml"): "realsense_d405",
            }
            override_path = override.expanduser().resolve()
            if not override_path.is_file():
                camera_model = legacy_profiles.get(override_path)
    if camera_model is not None:
        path = accessories_path
        payload = accessories["camera_profiles"].get(camera_model)
        if payload is None:
            raise RuntimeError(f"{path}: 未配置相机型号 {camera_model}")
    elif override is not None:
        path = override.expanduser().resolve()
        payload = load_yaml(path)
    elif accessories is not None:
        path = PROJECT_ROOT / "configs/payloads/empty_tool.yaml"
        payload = load_yaml(path)
    else:
        path, payload = active_file("payload")
    frame = payload.get("frame")
    mass = payload.get("mass_kg")
    center = payload.get("center_of_mass_m")
    inertia = payload.get("inertia_kg_m2")
    if not isinstance(frame, str) or not frame:
        raise RuntimeError(f"{path} 的 frame 不能为空")
    try:
        mass_value = float(mass)
        center_values = [float(value) for value in center]
        inertia_rows = [
            [float(value) for value in row]
            for row in inertia
        ]
    except (TypeError, ValueError) as exc:
        raise RuntimeError(f"{path} 的负载参数必须为数值") from exc
    if not math.isfinite(mass_value) or mass_value < 0.0:
        raise RuntimeError(f"{path} 的 mass_kg 必须为有限非负数")
    if len(center_values) != 3 or len(inertia_rows) != 3 or any(
        len(row) != 3 for row in inertia_rows
    ):
        raise RuntimeError(
            f"{path} 必须包含3维质心和3x3惯量矩阵"
        )
    if not all(math.isfinite(value) for value in center_values + sum(inertia_rows, [])):
        raise RuntimeError(f"{path} 的负载质心和惯量必须为有限数值")
    result = dict(payload)
    result["frame"] = frame
    result["mass_kg"] = mass_value
    result["center_of_mass_m"] = center_values
    result["inertia_kg_m2"] = inertia_rows
    if accessories is not None and "ht_accessory_parts" not in result:
        selected = ["left_ring", "right_ring"] if accessories["finger_rings"]["enabled"] else []
        if accessories["handle"]["enabled"]:
            selected.append("handle")
        if selected:
            parts = accessories["parts"]
            model_path = PROJECT_ROOT / load_yaml(PROJECT_ROOT / profile["robot_profile"])["description"]["urdf"]
            return _combined_payload(result, model_path, {name: parts[name] for name in selected})
    if camera_model is not None:
        path = _payload_snapshot(result)
    return path, result


def _combined_payload(payload: dict, model_path: Path, parts: dict) -> tuple[Path, dict]:
    """Combine wrist accessories in the payload frame of the six-axis runtime."""
    import numpy as np
    import pinocchio as pin

    model = pin.buildModelFromUrdf(str(model_path))
    names = {payload["frame"], *(part["frame"] for part in parts.values())}
    if any(not model.existFrame(name) for name in names):
        raise RuntimeError(f"负载或配件坐标系不在模型中：{', '.join(sorted(names))}")
    target = model.frames[model.getFrameId(payload["frame"])]
    if any(model.frames[model.getFrameId(name)].parentJoint != target.parentJoint for name in names):
        raise RuntimeError("指环、长握把与负载必须安装在同一末端关节下")

    def inertia(part: dict) -> pin.Inertia:
        return pin.Inertia(part["mass_kg"], np.asarray(part["center_of_mass_m"]), np.asarray(part["inertia_kg_m2"]))
    combined = inertia(payload)
    for part in parts.values():
        frame = model.frames[model.getFrameId(part["frame"])]
        combined += (target.placement.inverse() * frame.placement).act(inertia(part))
    result = dict(
        payload,
        payload="+".join([str(payload.get("payload", "custom")), *parts]),
        mass_kg=float(combined.mass),
        center_of_mass_m=combined.lever.tolist(),
        inertia_kg_m2=combined.inertia.tolist(),
        ht_accessory_parts={name: part["mass_kg"] for name, part in parts.items()},
    )
    return _payload_snapshot(result), result


def _payload_snapshot(payload: dict) -> Path:
    """Keep a standalone payload for subprocesses that accept a YAML path."""
    content = yaml.safe_dump(payload, allow_unicode=True)
    cache = Path.home() / ".cache/wit_rebot/payloads"
    cache.mkdir(parents=True, exist_ok=True)
    path = cache / (hashlib.sha256(content.encode()).hexdigest() + ".yaml")
    if not path.is_file():
        with NamedTemporaryFile(mode="w", encoding="utf-8", dir=cache, delete=False) as temporary:
            temporary.write(content)
        Path(temporary.name).replace(path)
    return path


def payload_arguments(payload: dict) -> list[str]:
    """Convert a validated payload profile to witd command-line fields."""
    center = payload["center_of_mass_m"]
    inertia = [
        value
        for row in payload["inertia_kg_m2"]
        for value in row
    ]
    return [
        "--payload-frame", str(payload["frame"]),
        "--payload-mass-kg", f"{float(payload['mass_kg']):.17g}",
        "--payload-com-m",
        ",".join(f"{float(value):.17g}" for value in center),
        "--payload-inertia-kg-m2",
        ",".join(f"{float(value):.17g}" for value in inertia),
    ]


def find_witd(configured: str | None = None) -> Path:
    if configured:
        candidate = PROJECT_ROOT / str(configured)
        if candidate.is_file():
            return candidate
        raise FileNotFoundError(
            "当前deployment指定的witd不存在，禁止回退到其他机器人二进制：\n"
            f"  - {candidate}"
        )

    relative = commissioning_profile().get(
        "witd", "build/cpp-pinocchio-fresh/WIT_runtime/witd"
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


def _compiled_pinocchio_library_dir(executable: Path | None) -> Path | None:
    """Read the exact Pinocchio library prefix used by this CMake build."""
    if executable is None:
        return None
    build_root = executable.resolve().parents[1]
    cache = build_root / "CMakeCache.txt"
    if not cache.is_file():
        return None
    for line in cache.read_text(encoding="utf-8", errors="ignore").splitlines():
        if not line.startswith("pinocchio_DIR:") or "=" not in line:
            continue
        cmake_dir = Path(line.split("=", 1)[1]).expanduser()
        # <prefix>/lib/cmake/pinocchio -> <prefix>/lib
        if len(cmake_dir.parents) >= 2:
            library_dir = cmake_dir.parents[1]
            if (library_dir / "libpinocchio_default.so").is_file():
                return library_dir.resolve()
    return None


def witd_environment(executable: Path | None = None) -> dict[str, str]:
    """Return an isolated environment for the non-ROS hardware runtime.

    Panthera's official Python SDK bundles ``libserialport.so.0`` beside its
    extension module.  Development builds may link that library without
    installing it system-wide. ROS2 also exports its own Pinocchio, Coal,
    Boost and URDF libraries. Mixing those with the CMake build's cmeel stack
    can load two incompatible ABIs and crash at process exit, so witd does not
    inherit the caller's ROS ``LD_LIBRARY_PATH``.
    """
    environment = os.environ.copy()
    library_dirs: list[Path] = []

    compiled_pinocchio = _compiled_pinocchio_library_dir(executable)
    if compiled_pinocchio is not None:
        library_dirs.append(compiled_pinocchio)

    configured = environment.get("WIT_HIGH_TORQUE_LIBRARY_DIR", "").strip()
    if configured:
        library_dirs.append(Path(configured).expanduser())

    panthera_environment = PROJECT_ROOT / "miniforge3/envs/panthera/lib"
    library_dirs.extend(
        sorted(
            panthera_environment.glob(
                "python*/site-packages/hightorque_robot"
            )
        )
    )
    valid_dirs = []
    for path in library_dirs:
        resolved = path.resolve()
        if resolved.is_dir() and resolved not in valid_dirs:
            valid_dirs.append(resolved)
    if valid_dirs:
        environment["LD_LIBRARY_PATH"] = os.pathsep.join(
            str(path) for path in valid_dirs
        )
    else:
        environment.pop("LD_LIBRARY_PATH", None)
    return environment


def verify_witd(configured: str | None = None) -> Path:
    """Check that witd and its current shared libraries can start safely.

    ``--version`` never opens a motor transport. Running it before an
    interactive confirmation catches stale executables and loader/ABI errors
    before the operator prepares the real arm for motion.
    """
    executable = find_witd(configured)
    result = subprocess.run(
        [str(executable), "--version"],
        cwd=PROJECT_ROOT,
        env=witd_environment(executable),
        text=True,
        capture_output=True,
        timeout=10.0,
        check=False,
    )
    if result.returncode != 0:
        details = (result.stderr or result.stdout).strip() or "无错误输出"
        raise RuntimeError(
            "witd启动前动态链接检查失败；请重新构建当前deployment对应的"
            f"C++目标：\n  {executable}\n{details}"
        )
    return executable
