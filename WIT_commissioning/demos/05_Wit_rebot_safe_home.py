#!/usr/bin/env python3
"""通过当前 Motion Studio 连接执行受控回零并失能。"""

from __future__ import annotations

import argparse
import json
import sys
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen


def parse_arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="复用 Motion Studio 当前拥有的 witd，慢速回零后失能"
    )
    parser.add_argument(
        "--endpoint",
        default="http://127.0.0.1:8088",
        help="Motion Studio 地址，默认 http://127.0.0.1:8088",
    )
    parser.add_argument(
        "--velocity-limit",
        type=float,
        default=0.2,
        help="回零关节速度上限 rad/s，范围 0.05～1.0，默认 0.2",
    )
    parser.add_argument(
        "--confirm",
        action="store_true",
        help="已在外部完成安全确认；省略时由终端交互确认",
    )
    return parser.parse_args()


def request_safe_home(endpoint: str, velocity_limit: float) -> dict:
    url = endpoint.rstrip("/") + "/api/arm/exit"
    body = json.dumps(
        {
            "policy": "home",
            "velocity_limit": velocity_limit,
            "safety_confirmed": True,
        }
    ).encode("utf-8")
    request = Request(
        url,
        data=body,
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    with urlopen(request, timeout=90.0) as response:
        return json.loads(response.read().decode("utf-8"))


def main() -> int:
    arguments = parse_arguments()
    if not 0.05 <= arguments.velocity_limit <= 1.0:
        print("错误：--velocity-limit 必须在 0.05～1.0 rad/s。", file=sys.stderr)
        return 2

    print("本程序复用 Motion Studio 当前连接，不会启动第二个 witd。")
    print(
        f"动作：以不超过 {arguments.velocity_limit:.2f} rad/s 受控回到模型零位，随后失能。"
    )
    if not arguments.confirm:
        try:
            answer = input(
                "确认回零路径无障碍、机械臂已受控且急停可用，输入 HOME 继续 > "
            ).strip()
        except (EOFError, KeyboardInterrupt):
            print("\n已取消，未发送运动命令。")
            return 0
        if answer != "HOME":
            print("已取消，未发送运动命令。")
            return 0

    try:
        result = request_safe_home(arguments.endpoint, arguments.velocity_limit)
    except HTTPError as exc:
        detail = exc.read().decode("utf-8", errors="replace")
        print(f"回零请求被拒绝（HTTP {exc.code}）：{detail}", file=sys.stderr)
        return 2
    except URLError as exc:
        print(
            f"无法连接 Motion Studio：{exc.reason}。请确认 Web 正在运行且实机已普通连接。",
            file=sys.stderr,
        )
        return 2

    if not result.get("ok", True):
        print(f"回零失败：{result}", file=sys.stderr)
        return 2
    print("受控回零完成，机械臂已失能。网页显示未连接属于正常现象，可按需重新连接。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
