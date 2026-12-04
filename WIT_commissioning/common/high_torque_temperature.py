"""Low-rate, read-only temperature from a dedicated SocketCAN FD interface."""

from __future__ import annotations

import socket
import struct
import threading
import time


CANFD_FRAME = struct.Struct("=IBBBB64s")
CAN_FILTER = struct.Struct("=II")
# Give diagnostic replies their own destination instead of the control board's 0.
DIAGNOSTIC_HOST = 0x7E
READ_TEMPERATURE = b"\x15\x0e"  # Read one int16 from register 0x0E.
TEMPERATURE_REPLY = b"\x25\x0e"
REPLY_TIMEOUT_S = 0.06
POLL_INTERVAL_S = 0.15
MAX_AGE_S = 3.0


def temperature_request(motor_id: int) -> bytes:
    if not 1 <= motor_id <= 7:
        raise ValueError("高擎测温支持 ID 1～7")
    # Extended ID with the reply bit set. BRS off for this two-byte request.
    can_id = socket.CAN_EFF_FLAG | 0x8000 | (DIAGNOSTIC_HOST << 8) | motor_id
    return CANFD_FRAME.pack(can_id, len(READ_TEMPERATURE), 0, 0, 0, READ_TEMPERATURE)


def reply_id(motor_id: int) -> int:
    return (motor_id << 8) | DIAGNOSTIC_HOST


def decode_temperature(frame: bytes, motor_id: int) -> float | None:
    if len(frame) != CANFD_FRAME.size:
        return None
    can_id, length, _, _, _, data = CANFD_FRAME.unpack(frame)
    if can_id != reply_id(motor_id) or length != 4 or data[:2] != TEMPERATURE_REPLY:
        return None
    (raw,) = struct.unpack_from("<h", data, 2)
    # The protocol reserves 0x8000 as the invalid int16 value.
    return None if raw == -32768 else raw / 10.0


class HighTorqueTemperatureMonitor:
    def __init__(self, interface: str, motor_ids: tuple[int, ...]) -> None:
        if not motor_ids:
            raise ValueError("当前快照没有高擎电机 ID")
        self._queries = tuple((motor_id, temperature_request(motor_id)) for motor_id in motor_ids)
        filter_mask = socket.CAN_SFF_MASK | socket.CAN_EFF_FLAG | socket.CAN_RTR_FLAG
        filters = b"".join(CAN_FILTER.pack(reply_id(motor_id), filter_mask) for motor_id in motor_ids)
        self._socket = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            self._socket.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
            self._socket.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filters)
            self._socket.bind((interface,))
        except BaseException:
            self._socket.close()
            raise
        self._stop = threading.Event()
        self._first_sweep = threading.Event()
        self._lock = threading.Lock()
        self._values: dict[int, tuple[float, float]] = {}
        self._error = None
        self._thread = threading.Thread(target=self._poll, name="high-torque-temperature")

    def __enter__(self) -> HighTorqueTemperatureMonitor:
        self._thread.start()
        return self

    def __exit__(self, *_exc: object) -> None:
        self._stop.set()
        self._thread.join()
        self._socket.close()

    def wait_first_sweep(self) -> None:
        self._first_sweep.wait(len(self._queries) * (POLL_INTERVAL_S + 2 * REPLY_TIMEOUT_S) + 0.2)

    def snapshot(self) -> tuple[dict[int, float], str | None]:
        now = time.monotonic()
        with self._lock:
            temperatures = {
                motor_id: value
                for motor_id, (value, timestamp) in self._values.items()
                if now - timestamp <= MAX_AGE_S
            }
            return temperatures, self._error

    def _read(self, motor_id: int, query: bytes) -> float | None:
        self._socket.settimeout(REPLY_TIMEOUT_S)
        try:
            self._socket.send(query)
            deadline = time.monotonic() + REPLY_TIMEOUT_S
            while not self._stop.is_set():
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                self._socket.settimeout(remaining)
                value = decode_temperature(self._socket.recv(CANFD_FRAME.size), motor_id)
                if value is not None:
                    return value
        except TimeoutError:
            return None
        return None

    def _poll(self) -> None:
        try:
            while not self._stop.is_set():
                for motor_id, query in self._queries:
                    if self._stop.is_set():
                        return
                    value = self._read(motor_id, query)
                    if value is not None:
                        with self._lock:
                            self._values[motor_id] = (value, time.monotonic())
                    if self._stop.wait(POLL_INTERVAL_S):
                        return
                self._first_sweep.set()
        except OSError as error:
            with self._lock:
                self._error = str(error)
                self._values.clear()
        finally:
            self._first_sweep.set()
