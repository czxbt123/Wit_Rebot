"""WIT-compatible motion protocol helpers.

This module deliberately contains no serial or web code.  Keeping byte packing
isolated makes it possible to test every command without a connected motor.

The current WIT firmware is wire-compatible with the previously tested motion
frames.  The product-facing API deliberately uses the name ``WIT_compatible``;
the historical protocol name is only an implementation detail.
"""

from __future__ import annotations

from dataclasses import dataclass
import struct


TAU = 2.0 * 3.141592653589793


@dataclass(frozen=True)
class Limits:
    pmax: float = 12.5
    vmax: float = 30.0
    tmax: float = 10.0


@dataclass(frozen=True)
class CanFrame:
    arbitration_id: int
    data: bytes
    extended: bool = False

    def __post_init__(self) -> None:
        if not 0 <= self.arbitration_id <= 0x1FFFFFFF:
            raise ValueError("CAN ID out of range")
        if not 0 <= len(self.data) <= 8:
            raise ValueError("CAN payload must contain at most 8 bytes")


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, float(value)))


def float_to_uint(value: float, low: float, high: float, bits: int) -> int:
    clipped = _clamp(value, low, high)
    return int((clipped - low) * ((1 << bits) - 1) / (high - low))


def uint_to_float(value: int, low: float, high: float, bits: int) -> float:
    return float(value) * (high - low) / ((1 << bits) - 1) + low


def enable_payload() -> bytes:
    return b"\xFF\xFF\xFF\xFF\xFF\xFF\xFF\xFC"


def disable_payload() -> bytes:
    return b"\xFF\xFF\xFF\xFF\xFF\xFF\xFF\xFD"


def clear_error_payload() -> bytes:
    return b"\xFF\xFF\xFF\xFF\xFF\xFF\xFF\xFB"


def set_zero_payload() -> bytes:
    return b"\xFF\xFF\xFF\xFF\xFF\xFF\xFF\xFE"


def feedback_request_payload(motor_id: int) -> bytes:
    return struct.pack("<H", motor_id) + b"\xCC\x00\x00\x00\x00\x00"


def register_read_payload(motor_id: int, rid: int) -> bytes:
    return struct.pack("<HBBI", motor_id, 0x33, rid, 0)


def register_write_payload(motor_id: int, rid: int, raw_value: bytes) -> bytes:
    if len(raw_value) != 4:
        raise ValueError("register value must contain four bytes")
    return struct.pack("<HBB", motor_id, 0x55, rid) + raw_value


def store_parameters_payload(motor_id: int) -> bytes:
    return struct.pack("<HBBI", motor_id, 0xAA, 0x01, 0)


def encode_mit(
    position: float,
    velocity: float,
    kp: float,
    kd: float,
    torque: float,
    limits: Limits,
) -> bytes:
    p = float_to_uint(position, -limits.pmax, limits.pmax, 16)
    v = float_to_uint(velocity, -limits.vmax, limits.vmax, 12)
    k_p = float_to_uint(kp, 0.0, 500.0, 12)
    k_d = float_to_uint(kd, 0.0, 5.0, 12)
    t = float_to_uint(torque, -limits.tmax, limits.tmax, 12)
    return bytes(
        [
            (p >> 8) & 0xFF,
            p & 0xFF,
            (v >> 4) & 0xFF,
            ((v & 0xF) << 4) | ((k_p >> 8) & 0xF),
            k_p & 0xFF,
            (k_d >> 4) & 0xFF,
            ((k_d & 0xF) << 4) | ((t >> 8) & 0xF),
            t & 0xFF,
        ]
    )


def encode_pos_vel(position: float, velocity_limit: float) -> bytes:
    return struct.pack("<ff", float(position), max(0.0, float(velocity_limit)))


def encode_velocity(velocity: float) -> bytes:
    return struct.pack("<f", float(velocity)) + b"\x00\x00\x00\x00"


def decode_feedback(data: bytes, limits: Limits) -> dict[str, float | int | str]:
    if len(data) != 8:
        raise ValueError("feedback must contain eight bytes")
    motor_id = data[0] & 0x0F
    status = data[0] >> 4
    p = (data[1] << 8) | data[2]
    v = (data[3] << 4) | (data[4] >> 4)
    t = ((data[4] & 0x0F) << 8) | data[5]
    names = {
        0x0: "DISABLED",
        0x1: "ENABLED",
        0x8: "OVER_VOLTAGE",
        0x9: "UNDER_VOLTAGE",
        0xA: "OVER_CURRENT",
        0xB: "MOS_OVER_TEMP",
        0xC: "ROTOR_OVER_TEMP",
        0xD: "LOST_COMM",
        0xE: "OVERLOAD",
    }
    return {
        "motor_id": motor_id,
        "status": status,
        "status_name": names.get(status, "UNKNOWN"),
        "position": uint_to_float(p, -limits.pmax, limits.pmax, 16),
        "velocity": uint_to_float(v, -limits.vmax, limits.vmax, 12),
        "torque": uint_to_float(t, -limits.tmax, limits.tmax, 12),
        "mos_temp": float(data[6]),
        "motor_temp": float(data[7]),
    }


def decode_register(data: bytes) -> tuple[int, int, bytes] | None:
    if len(data) != 8 or data[2] not in (0x33, 0x55):
        return None
    motor_id = int.from_bytes(data[0:2], "little")
    return motor_id, data[3], data[4:8]


def rad_to_rev(value: float) -> float:
    return float(value) / TAU


def rev_to_rad(value: float) -> float:
    return float(value) * TAU


def wit_usb2can_tx_frame(arbitration_id: int, data: bytes) -> bytes:
    """Encode one classic CAN frame for the WIT USB2CAN serial bridge."""
    if not 0 <= arbitration_id <= 0x7FF:
        raise ValueError("only 11-bit CAN identifiers are supported")
    if len(data) > 8:
        raise ValueError("classic CAN payload must contain at most eight bytes")
    frame = bytearray([
        0x55, 0xAA, 0x1E, 0x03,
        0x01, 0x00, 0x00, 0x00,
        0x0A, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, len(data), 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00,
    ])
    frame[13:17] = int(arbitration_id).to_bytes(4, "little")
    frame[21:21 + len(data)] = data
    return bytes(frame)


def extract_wit_usb2can_rx_frames(buffer: bytearray) -> list[CanFrame]:
    """Extract 16-byte adapter receive packets, retaining an incomplete tail."""
    frames: list[CanFrame] = []
    while len(buffer) >= 16:
        try:
            start = buffer.index(0xAA)
        except ValueError:
            buffer.clear()
            break
        if start:
            del buffer[:start]
        if len(buffer) < 16:
            break
        if buffer[15] != 0x55:
            del buffer[0]
            continue
        packet = bytes(buffer[:16])
        del buffer[:16]
        data_length = packet[2] & 0x0F
        if data_length > 8:
            continue
        arbitration_id = int.from_bytes(packet[3:7], "little")
        frames.append(CanFrame(arbitration_id, packet[7:7 + data_length]))
    return frames


# Source compatibility for the first WIT_web implementation. New code must use
# the product-facing WIT names above.
dm_usbcan_tx_frame = wit_usb2can_tx_frame
extract_dm_usbcan_rx_frames = extract_wit_usb2can_rx_frames


def sdo_upload_request(index: int, subindex: int = 0) -> bytes:
    return struct.pack("<BHB4x", 0x40, index, subindex)


def sdo_download_request(index: int, subindex: int, value: int | float,
                         data_type: str) -> bytes:
    formats = {
        "i8": (0x2F, "<b"), "u8": (0x2F, "<B"),
        "i16": (0x2B, "<h"), "u16": (0x2B, "<H"),
        "i32": (0x23, "<i"), "u32": (0x23, "<I"),
        "f32": (0x23, "<f"),
    }
    if data_type not in formats:
        raise ValueError(f"unsupported SDO data type: {data_type}")
    command, fmt = formats[data_type]
    raw = struct.pack(fmt, value)
    return struct.pack("<BHB", command, index, subindex) + raw.ljust(4, b"\x00")


def decode_sdo_response(data: bytes) -> tuple[int, int, bytes | None, int | None]:
    """Return (index, subindex, value bytes, abort code)."""
    if len(data) != 8:
        raise ValueError("SDO response must contain eight bytes")
    command, index, subindex = struct.unpack("<BHB", data[:4])
    if command == 0x80:
        return index, subindex, None, struct.unpack("<I", data[4:8])[0]
    if command == 0x60:
        return index, subindex, b"", None
    if command & 0xE0 != 0x40 or not (command & 0x02):
        raise ValueError(f"unsupported SDO response command 0x{command:02X}")
    unused = (command >> 2) & 0x03 if command & 0x01 else 0
    return index, subindex, data[4:8 - unused], None

