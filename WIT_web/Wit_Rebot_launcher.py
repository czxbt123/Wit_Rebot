"""Desktop launcher for the WTZN application and its local API server."""

from __future__ import annotations

import os
import socket
import threading
import time

import uvicorn
import webview

from app import app


HOST = "127.0.0.1"
DEFAULT_PORT = 8088


def available_port(start: int = DEFAULT_PORT, attempts: int = 10) -> int:
    """Use 8088 when possible, otherwise select the next free local port."""
    for port in range(start, start + attempts):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
            try:
                probe.bind((HOST, port))
            except OSError:
                continue
            return port
    raise RuntimeError(f"{start}～{start + attempts - 1} 端口均被占用")


def wait_until_ready(port: int, timeout: float = 12.0) -> None:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
            probe.settimeout(0.2)
            if probe.connect_ex((HOST, port)) == 0:
                return
        time.sleep(0.05)
    raise RuntimeError("本地服务启动超时")


def main() -> None:
    port = available_port()
    url = f"http://{HOST}:{port}"
    if os.getenv("WTZN_HEADLESS") == "1":
        uvicorn.run(app, host=HOST, port=port, access_log=False)
        return

    config = uvicorn.Config(app, host=HOST, port=port, access_log=False, log_level="warning")
    server = uvicorn.Server(config)
    server.install_signal_handlers = lambda: None
    server_thread = threading.Thread(target=server.run, name="wtzn-local-api", daemon=True)
    server_thread.start()
    wait_until_ready(port)

    window = webview.create_window(
        "WTZN Motion Studio",
        url,
        width=1480,
        height=920,
        min_size=(1100, 720),
        background_color="#edf3f1",
    )
    window.events.closed += lambda: setattr(server, "should_exit", True)
    try:
        webview.start(gui="edgechromium", debug=False, private_mode=False)
    finally:
        server.should_exit = True
        server_thread.join(timeout=3.0)


if __name__ == "__main__":
    main()

