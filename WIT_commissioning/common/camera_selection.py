"""Resolve the active Wit_Rebot_HT camera from the shared accessory profile."""

from __future__ import annotations

from dataclasses import dataclass
import json
from pathlib import Path
import subprocess

import yaml


PROJECT_ROOT = Path(__file__).resolve().parents[2]
ACCESSORIES_PATH = (
    PROJECT_ROOT / "WIT_description/urdf/Wit_Rebot_HT_accessories.yaml"
)
VISION_ROOT = PROJECT_ROOT / "WIT_vision/camera"

@dataclass(frozen=True)
class CameraSelection:
    model: str
    root: Path
    config_path: Path
    config: dict
    payload_profile: dict


@dataclass(frozen=True)
class UsbDevice:
    sysfs_path: Path
    vendor_id: int
    product_id: int
    serial: str
    product: str
    speed_mbps: int | None


@dataclass(frozen=True)
class CameraIdentity:
    backend: str
    serial: str


def _load_yaml(path: Path) -> dict:
    value = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    if not isinstance(value, dict):
        raise RuntimeError(f"YAML 顶层必须是映射：{path}")
    return value


def _identifier(value: object, label: str) -> int:
    if isinstance(value, int):
        return value
    if isinstance(value, str):
        try:
            return int(value, 0)
        except ValueError as error:
            raise RuntimeError(f"{label} 不是有效的USB标识：{value}") from error
    raise RuntimeError(f"{label} 必须是整数或0x开头的字符串")


def selected_ht_camera(
    accessories_path: Path = ACCESSORIES_PATH,
    vision_root: Path = VISION_ROOT,
) -> CameraSelection:
    """Return the backend selected by Wit_Rebot_HT_accessories.yaml."""
    accessories = _load_yaml(accessories_path)
    camera = accessories.get("camera")
    if not isinstance(camera, dict):
        raise RuntimeError(f"{accessories_path} 缺少 camera 配置")
    if camera.get("enabled") != 1:
        raise RuntimeError(
            f"{accessories_path} 当前 camera.enabled != 1，不能执行视觉标定"
        )
    model = camera.get("model")
    profiles = accessories.get("camera_profiles")
    if not isinstance(profiles, dict) or model not in profiles:
        supported = ", ".join(sorted(profiles or {}))
        raise RuntimeError(
            f"{accessories_path} 的 camera.model={model!r} 不受支持；可选：{supported}"
        )
    payload_profile = profiles[model]
    if not isinstance(payload_profile, dict):
        raise RuntimeError(f"{accessories_path} 的 camera_profiles.{model} 必须是映射")
    camera_directory = payload_profile.get("camera_directory")
    if not isinstance(camera_directory, str) or not camera_directory:
        raise RuntimeError(
            f"{accessories_path} 的 camera_profiles.{model}.camera_directory 不能为空"
        )
    root = (vision_root / camera_directory).resolve()
    try:
        root.relative_to(vision_root.resolve())
    except ValueError as error:
        raise RuntimeError(
            f"camera_profiles.{model}.camera_directory 不能离开 {vision_root}"
        ) from error
    config_path = root / "config/camera.yaml"
    if not config_path.is_file():
        raise FileNotFoundError(f"所选相机缺少配置文件：{config_path}")
    return CameraSelection(
        model=str(model),
        root=root,
        config_path=config_path,
        config=_load_yaml(config_path),
        payload_profile=payload_profile,
    )


def _configured_product_ids(device_config: dict) -> list[int]:
    values: list[tuple[str, object]] = []
    if "product_id" in device_config:
        values.append(("device.product_id", device_config["product_id"]))
    else:
        for name in ("depth_product_id", "color_product_id"):
            if name in device_config:
                values.append((f"device.{name}", device_config[name]))
    if not values:
        raise RuntimeError(
            "device 必须配置 product_id，或同时配置 depth_product_id/color_product_id"
        )
    product_ids = [_identifier(value, label) for label, value in values]
    return list(dict.fromkeys(product_ids))


def discover_usb_devices(
    sysfs_root: Path = Path("/sys/bus/usb/devices"),
) -> list[UsbDevice]:
    devices: list[UsbDevice] = []
    if not sysfs_root.is_dir():
        return devices
    for directory in sorted(sysfs_root.iterdir()):
        vendor_path = directory / "idVendor"
        product_path = directory / "idProduct"
        if not vendor_path.is_file() or not product_path.is_file():
            continue
        try:
            vendor = int(vendor_path.read_text(encoding="ascii").strip(), 16)
            product_id = int(product_path.read_text(encoding="ascii").strip(), 16)
        except (OSError, ValueError):
            continue

        def optional_text(name: str) -> str:
            try:
                return (directory / name).read_text(encoding="utf-8").strip()
            except (FileNotFoundError, OSError, UnicodeError):
                return ""

        speed_text = optional_text("speed")
        try:
            speed = int(round(float(speed_text))) if speed_text else None
        except ValueError:
            speed = None
        devices.append(
            UsbDevice(
                sysfs_path=directory,
                vendor_id=vendor,
                product_id=product_id,
                serial=optional_text("serial"),
                product=optional_text("product"),
                speed_mbps=speed,
            )
        )
    return devices


def verify_selected_camera_usb(
    selection: CameraSelection,
    sysfs_root: Path = Path("/sys/bus/usb/devices"),
) -> UsbDevice:
    """Fail before motor startup when model, serial or USB speed is wrong."""
    device_config = selection.config.get("device")
    if not isinstance(device_config, dict):
        raise RuntimeError(f"{selection.config_path} 缺少 device 配置")
    vendor = _identifier(device_config.get("vendor_id"), "device.vendor_id")
    product_ids = _configured_product_ids(device_config)
    devices = discover_usb_devices(sysfs_root)
    matches_by_product = {
        product_id: [
            item
            for item in devices
            if item.vendor_id == vendor and item.product_id == product_id
        ]
        for product_id in product_ids
    }
    missing_products = [
        product_id for product_id, matches in matches_by_product.items() if not matches
    ]
    if missing_products:
        rendered_products = ", ".join(
            f"{vendor:04x}:{product_id:04x}" for product_id in missing_products
        )
        raise RuntimeError(
            f"未检测到所选相机 {selection.model} "
            f"所需的USB设备 ({rendered_products})；请检查接线，或修改 "
            f"{ACCESSORIES_PATH.name} 的 camera.model"
        )
    matches = [
        item
        for product_id in product_ids
        for item in matches_by_product[product_id]
    ]
    ambiguous = {
        product_id: product_matches
        for product_id, product_matches in matches_by_product.items()
        if len(product_matches) > 1
    }
    if ambiguous:
        serials = sorted(
            {
                item.serial or "未知"
                for product_matches in ambiguous.values()
                for item in product_matches
            }
        )
        raise RuntimeError(
            f"检测到多台 {selection.model}（USB描述符：{', '.join(serials)}）；"
            f"请在 {selection.config_path} 的 device.serial 绑定本机使用的设备"
        )
    selected = matches[0]
    required_speed = int(device_config.get("require_usb_speed_mbps") or 0)
    slow = [
        item
        for item in matches
        if required_speed > 0
        and item.speed_mbps is not None
        and item.speed_mbps < required_speed
    ]
    if slow:
        speeds = ", ".join(
            f"{item.vendor_id:04x}:{item.product_id:04x}={item.speed_mbps} Mbps"
            for item in slow
        )
        raise RuntimeError(
            f"{selection.model} USB速度不足（{speeds}），要求至少 "
            f"{required_speed} Mbps"
        )
    return selected


def probe_selected_camera_identity(
    selection: CameraSelection,
    timeout_s: float = 30.0,
) -> CameraIdentity:
    """Read the SDK identity used by calibration and stream selection.

    USB descriptors are only suitable for checking transport.  Some cameras,
    notably D405, expose a different USB descriptor serial than the RealSense
    SDK calibration serial.  Calibration identity must therefore come from
    the same backend that will acquire images.
    """
    runner = selection.root / "Wit_Rebot_run.sh"
    probe = PROJECT_ROOT / "WIT_vision/tools/Wit_Rebot_camera_identity.py"
    result = subprocess.run(
        [str(runner), str(probe)],
        cwd=PROJECT_ROOT,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        errors="replace",
        timeout=timeout_s,
        check=False,
    )
    marker = "WIT_CAMERA_IDENTITY="
    payload = next(
        (line[len(marker) :] for line in result.stdout.splitlines() if line.startswith(marker)),
        None,
    )
    if result.returncode or payload is None:
        tail = "\n".join(result.stdout.splitlines()[-20:])
        raise RuntimeError(
            f"无法通过 {selection.model} SDK 读取相机身份（退出码 {result.returncode}）：\n"
            f"{tail}"
        )
    try:
        document = json.loads(payload)
    except (TypeError, ValueError) as error:
        raise RuntimeError("相机身份探测返回了无效JSON") from error
    serial = str(document.get("serial") or "").strip()
    backend = str(document.get("backend") or "").strip()
    if not serial or not backend:
        raise RuntimeError(f"相机SDK未返回有效身份：{document}")
    return CameraIdentity(backend=backend, serial=serial)


def calibration_serial(document: dict) -> str:
    """Read a device identity from either an intrinsic or hand-eye file."""
    device = document.get("device")
    if isinstance(device, dict):
        serial = str(device.get("serial") or "").strip()
        if serial:
            return serial
    installation = document.get("installation")
    if isinstance(installation, dict):
        return str(installation.get("camera_serial") or "").strip()
    return ""


def require_calibration_serial(
    path: Path,
    actual_serial: str,
    label: str,
) -> dict:
    """Reject reuse of calibration from a different physical camera."""
    document = _load_yaml(path)
    calibrated_serial = calibration_serial(document)
    actual = str(actual_serial or "").strip()
    if not actual:
        raise RuntimeError(f"无法读取当前相机序列号，不能核对{label}身份")
    if not calibrated_serial:
        raise RuntimeError(f"{path} 没有记录相机序列号，不能安全使用{label}")
    if calibrated_serial != actual:
        raise RuntimeError(
            f"{label}属于序列号 {calibrated_serial}，当前实机为 {actual}。"
            "同型号相机也必须分别导出内参并重新进行手眼标定。"
        )
    return document
