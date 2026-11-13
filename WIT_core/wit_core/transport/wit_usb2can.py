"""Raw classic-CAN access through the WIT USB2CAN serial adapter."""

from __future__ import annotations

import threading
import time

import serial

from ..protocol.wit_compatible import (
    CanFrame,
    extract_wit_usb2can_rx_frames,
    wit_usb2can_tx_frame,
)


class WitUsb2CanBus:
    def __init__(self, port: str, baudrate: int = 921600) -> None:
        self._serial = serial.Serial(port=port, baudrate=baudrate, timeout=0.01)
        self._write_lock = threading.Lock()
        self._buffer = bytearray()
        self._pending: list[CanFrame] = []

    @property
    def is_open(self) -> bool:
        return bool(self._serial and self._serial.is_open)

    def send(self, arbitration_id: int, data: bytes) -> None:
        packet = wit_usb2can_tx_frame(arbitration_id, data)
        with self._write_lock:
            self._serial.write(packet)

    def recv(self, timeout: float = 0.05) -> CanFrame | None:
        if self._pending:
            return self._pending.pop(0)
        deadline = time.monotonic() + max(0.0, timeout)
        while self.is_open and time.monotonic() < deadline:
            waiting = self._serial.in_waiting
            chunk = self._serial.read(waiting if waiting else 1)
            if chunk:
                self._buffer.extend(chunk)
                self._pending.extend(extract_wit_usb2can_rx_frames(self._buffer))
                if self._pending:
                    return self._pending.pop(0)
        return None

    def shutdown(self) -> None:
        if self._serial and self._serial.is_open:
            self._serial.close()


# Temporary compatibility alias for the existing Web controller.  New code
# must use WitUsb2CanBus and expose the transport name WIT_USB2CAN.
DmUsbCanBus = WitUsb2CanBus
