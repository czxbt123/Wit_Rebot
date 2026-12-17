"""Resolve a replaceable RGB-D backend from its camera YAML."""

from __future__ import annotations

import importlib.util
from pathlib import Path
import sys
from types import ModuleType

import yaml

from .base import CameraBackend


_BACKEND_CLASSES = {
    "geminiproplus": "GeminiProPlusCamera",
    "orbbec_gemini305": "OrbbecGemini305Camera",
    "realsense_d405": "RealSenseD405Camera",
}


def _load_backend_module(camera_root: Path, backend: str) -> ModuleType:
    module_path = camera_root / "src" / "camera.py"
    if not module_path.is_file():
        raise FileNotFoundError(f"camera backend module is missing: {module_path}")
    module_name = f"wit_camera_backend_{backend}"
    spec = importlib.util.spec_from_file_location(module_name, module_path)
    if spec is None or spec.loader is None:
        raise ImportError(f"cannot load camera backend: {module_path}")
    module = importlib.util.module_from_spec(spec)
    # The legacy SDK and the Gemini 305 wheel both import as pyorbbecsdk.
    # Only the legacy adapter needs the bundled v1 extension on its import path.
    legacy_lib = str(camera_root / "vendor/pyorbbecsdk/install/lib")
    use_legacy = backend == "geminiproplus" and legacy_lib not in sys.path
    if use_legacy:
        sys.path.insert(0, legacy_lib)
    try:
        spec.loader.exec_module(module)
    finally:
        if use_legacy:
            sys.path.remove(legacy_lib)
    return module


def open_camera(config_path: str | Path) -> CameraBackend:
    """Construct (but do not start) the backend selected by ``config_path``."""

    path = Path(config_path).expanduser().resolve()
    settings = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    backend = str(settings.get("backend", "")).strip().lower()
    class_name = _BACKEND_CLASSES.get(backend)
    if class_name is None:
        supported = ", ".join(sorted(_BACKEND_CLASSES))
        raise ValueError(f"unsupported camera backend {backend!r}; choose {supported}")
    camera_root = path.parent.parent
    module = _load_backend_module(camera_root, backend)
    camera_class = getattr(module, class_name, None)
    if camera_class is None:
        raise ImportError(f"{module.__file__} does not define {class_name}")
    camera = camera_class(path)
    if not isinstance(camera, CameraBackend):
        raise TypeError(f"{class_name} does not implement CameraBackend")
    return camera
