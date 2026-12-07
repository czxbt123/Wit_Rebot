"""Threaded localhost JSON-lines server used by witd."""

from __future__ import annotations

import json
import socket
import threading
from typing import Any, Callable

from . import PROTOCOL_NAME, SCHEMA_VERSION


class MotorServer:
    def __init__(self, host: str, port: int, product_id: str, handler: Callable[[dict[str, Any]], dict[str, Any]]) -> None:
        if host not in {"127.0.0.1", "localhost"}:
            raise ValueError("Gazebo motor bridge is restricted to localhost")
        self.host, self.port, self.product_id, self.handler = host, port, product_id, handler
        self.stop_event = threading.Event()
        self.socket: socket.socket | None = None
        self.thread: threading.Thread | None = None

    def start(self) -> None:
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind((self.host, self.port))
        server.listen(8)
        server.settimeout(0.5)
        self.socket = server
        self.thread = threading.Thread(target=self._accept, daemon=True)
        self.thread.start()

    def stop(self) -> None:
        self.stop_event.set()
        if self.socket is not None:
            self.socket.close()
        if self.thread is not None:
            # ROS launch may deliver a second SIGINT while the main thread is
            # already joining this daemon.  That is a normal shutdown path,
            # not a bridge failure, so do not leak a KeyboardInterrupt stack.
            try:
                self.thread.join(timeout=2.0)
            except KeyboardInterrupt:
                pass

    def _accept(self) -> None:
        while not self.stop_event.is_set():
            try:
                assert self.socket is not None
                connection, _ = self.socket.accept()
            except (OSError, socket.timeout):
                continue
            threading.Thread(target=self._connection, args=(connection,), daemon=True).start()

    def _connection(self, connection: socket.socket) -> None:
        with connection:
            connection.settimeout(6.0)
            connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            source = connection.makefile("r", encoding="utf-8")
            while not self.stop_event.is_set():
                try:
                    line = source.readline(1_000_001)
                    if not line:
                        return
                    if len(line) > 1_000_000:
                        raise ValueError("control request is too large")
                    request = json.loads(line)
                    if int(request.get("schema_version", -1)) != SCHEMA_VERSION:
                        raise ValueError("unsupported schema_version")
                    if request.get("product_id") != self.product_id:
                        raise ValueError("product_id does not match Gazebo model")
                    if request.get("command") == "hello":
                        payload = {"protocol": PROTOCOL_NAME, "schema_version": SCHEMA_VERSION, "product_id": self.product_id, "motor_count": 7}
                    else:
                        payload = self.handler(request)
                    response = {"ok": True, **payload}
                except Exception as exc:
                    response = {"ok": False, "error": str(exc)}
                try:
                    connection.sendall(
                        (json.dumps(response, separators=(",", ":")) + "\n").encode()
                    )
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return
