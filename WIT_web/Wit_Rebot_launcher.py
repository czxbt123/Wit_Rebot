"""Desktop launcher for the installed WTZN application and its local API server."""

from __future__ import annotations

import argparse
from contextlib import contextmanager
from http.client import HTTPConnection, HTTPException
import json
import os
import threading
import time

import uvicorn

from app import APP_VERSION, UI_BUILD, app


HOST = "127.0.0.1"
DEFAULT_PORT = 8088


def existing_server(web_only: bool) -> bool:
    """Reuse only a matching service, never start competing servers on other ports."""
    connection = HTTPConnection(HOST, DEFAULT_PORT, timeout=2)
    try:
        connection.request("GET", "/api/status")
        response = connection.getresponse()
        status = json.loads(response.read(1 << 20)) if response.status == 200 else None
    except ConnectionRefusedError:
        return False
    except (HTTPException, OSError, ValueError) as error:
        raise RuntimeError(f"无法验证 {DEFAULT_PORT} 端口的服务，请先关闭旧进程。") from error
    finally:
        connection.close()
    if (isinstance(status, dict)
            and status.get("app_version") == APP_VERSION
            and status.get("ui_build") == UI_BUILD
            and status.get("web_only") is web_only
            and status.get("protocol") == "WIT_RPC/1"
            and isinstance(status.get("connected"), bool)
            and isinstance(status.get("motors"), list)):
        return True
    raise RuntimeError(f"{DEFAULT_PORT} 端口的服务版本或启动模式不匹配，请先关闭旧进程。")


@contextmanager
def desktop_server(reuse: bool):
    if reuse:
        yield
        return
    config = uvicorn.Config(app, host=HOST, port=DEFAULT_PORT, access_log=False, log_level="warning")
    server = uvicorn.Server(config)
    thread = threading.Thread(target=server.run, name="wtzn-local-api", daemon=True)
    thread.start()
    try:
        deadline = time.monotonic() + 12
        while not server.started:
            if not thread.is_alive() or time.monotonic() >= deadline:
                raise RuntimeError(f"无法启动 {DEFAULT_PORT} 端口的本地服务")
            time.sleep(0.05)
        yield
    finally:
        server.should_exit = True
        thread.join(timeout=3.0)


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--web-only", "-WebOnly", action="store_true", help="只使用已启动的 witd")
    args = parser.parse_args(argv)
    web_only = args.web_only or os.environ.get("WTZN_WEB_ONLY") == "1"
    os.environ["WTZN_WEB_ONLY"] = "1" if web_only else "0"
    reuse = existing_server(web_only)
    if os.getenv("WTZN_HEADLESS") == "1":
        if not reuse:
            uvicorn.run(app, host=HOST, port=DEFAULT_PORT, access_log=False)
        return

    import webview

    with desktop_server(reuse):
        webview.create_window(
            "WTZN Motion Studio",
            f"http://{HOST}:{DEFAULT_PORT}",
            width=1480,
            height=920,
            min_size=(1100, 720),
            background_color="#edf3f1",
        )
        webview.start(gui="edgechromium", debug=False, private_mode=False)


if __name__ == "__main__":
    main()
