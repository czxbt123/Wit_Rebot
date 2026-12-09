"""Manage multiple local witd instances without sharing hardware ownership."""

from __future__ import annotations

import os
import threading
from typing import Callable

from backend.witd_client import WitdClientController, backend_display_name


DEFAULT_ENDPOINTS = (
    ("panthera_ht", "127.0.0.1:8765"),
)


def configured_endpoints(raw: str | None = None) -> list[tuple[str, str]]:
    """Parse NAME=HOST:PORT pairs from WITD_ENDPOINTS."""
    value = raw if raw is not None else os.environ.get("WITD_ENDPOINTS", "")
    if not value.strip():
        return list(DEFAULT_ENDPOINTS)

    endpoints: list[tuple[str, str]] = []
    for index, item in enumerate(value.split(","), start=1):
        item = item.strip()
        if not item:
            continue
        if "=" in item:
            name, channel = item.split("=", 1)
        else:
            name, channel = f"runtime_{index}", item
        name = name.strip()
        channel = channel.strip()
        if not name or not channel:
            raise ValueError("WITD_ENDPOINTS 必须使用 name=127.0.0.1:port 格式")
        endpoints.append((name, channel))
    if not endpoints:
        raise ValueError("WITD_ENDPOINTS 没有有效端点")
    return endpoints


class RuntimeRegistry:
    """Keep several local runtime clients connected and select one for control."""

    def __init__(
        self,
        endpoints: list[tuple[str, str]] | None = None,
        client_factory: Callable[[], WitdClientController] = WitdClientController,
    ) -> None:
        self._lock = threading.RLock()
        self._listeners: list[Callable[[dict], None]] = []
        self._names: dict[str, str] = {}
        self._clients: dict[str, WitdClientController] = {}
        for name, channel in endpoints or configured_endpoints():
            self._register(name, channel, client_factory())
        self._active_channel = next(iter(self._clients))
        self._client_factory = client_factory

    def _register(
        self, name: str, channel: str, client: WitdClientController
    ) -> WitdClientController:
        if channel in self._clients:
            raise ValueError(f"重复的 witd 端点: {channel}")
        self._names[channel] = name
        self._clients[channel] = client
        client.channel = channel
        client.add_listener(
            lambda message, source=channel: self._forward_event(source, message)
        )
        return client

    @property
    def active(self) -> WitdClientController:
        with self._lock:
            return self._clients[self._active_channel]

    @property
    def runtime_name(self) -> str:
        with self._lock:
            return self._names[self._active_channel]

    def __getattr__(self, name: str):
        # Preserve the old single-controller surface for all motor APIs.
        return getattr(self.active, name)

    def add_listener(self, callback: Callable[[dict], None]) -> None:
        self._listeners.append(callback)

    def _forward_event(self, channel: str, message: dict) -> None:
        with self._lock:
            if channel != self._active_channel:
                return
            tagged = {
                **message,
                "runtime_name": self._names[channel],
                "runtime_channel": channel,
            }
        for callback in tuple(self._listeners):
            try:
                callback(tagged)
            except Exception:
                pass

    def connect(
        self,
        interface: str = "witd",
        channel: str = "127.0.0.1:8765",
        bitrate: int = 0,
    ) -> None:
        with self._lock:
            previous = self._clients.get(self._active_channel)
            client = self._clients.get(channel)
            if client is None:
                client = self._register(
                    f"runtime_{len(self._clients) + 1}",
                    channel,
                    self._client_factory(),
                )
        # Only one arm may own an active Web connection at a time.
        if previous is not None and previous is not client and previous.connected:
            previous.disconnect()
        if not client.connected:
            client.connect(interface, channel, bitrate)
        with self._lock:
            self._active_channel = channel

    def select(self, channel: str) -> None:
        with self._lock:
            client = self._clients.get(channel)
            if client is None:
                raise ValueError(f"未配置 runtime: {channel}")
            if not client.connected:
                raise RuntimeError(f"runtime 尚未连接: {channel}")
            self._active_channel = channel

    def disconnect(self) -> None:
        self.active.disconnect()

    def disconnect_all(self) -> None:
        with self._lock:
            clients = list(self._clients.values())
        for client in clients:
            client.disconnect()

    def adapters(self) -> list[dict]:
        with self._lock:
            items = list(self._clients.items())
            active_channel = self._active_channel
        return [
            {
                "interface": "witd",
                "runtime_name": self._names[channel],
                "channel": channel,
                "description": (
                    f"{self._names[channel]} · "
                    f"{backend_display_name(client.backend)} · 本机 C++ witd"
                ),
                "recommended": channel == DEFAULT_ENDPOINTS[0][1],
                "connected": client.connected,
                "current": channel == active_channel,
            }
            for channel, client in items
        ]

    def runtimes(self) -> list[dict]:
        with self._lock:
            items = list(self._clients.items())
            active_channel = self._active_channel
        return [
            {
                "runtime_name": self._names[channel],
                "instance_id": client.instance_id,
                "channel": channel,
                "connected": client.connected,
                "current": channel == active_channel,
                "backend": client.backend,
                "backend_label": backend_display_name(client.backend),
                "motion_protocol": client.motion_protocol,
                "vendor_extension": client.vendor_extension,
                "vendor_parameter_access": client.vendor_parameter_access,
                "temperature_feedback": getattr(
                    client, "temperature_feedback", True
                ),
            }
            for channel, client in items
        ]
