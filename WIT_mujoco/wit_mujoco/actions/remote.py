"""动作脚本连接常驻 MuJoCo 仿真的本机客户端。"""

from __future__ import annotations

import json
import socket
from typing import Any


DEFAULT_HOST = "127.0.0.1"
# witd owns 8765.  Keep the lower-level simulator bridge on a distinct port so
# the two services can run together.
DEFAULT_PORT = 9765


class ActionClient:
    def __init__(self, host: str = DEFAULT_HOST, port: int = DEFAULT_PORT, timeout: float = 5.0) -> None:
        self.host = host
        self.port = port
        self.timeout = timeout

    def request(self, command: str, **parameters: Any) -> dict:
        message = json.dumps({"command": command, **parameters}, ensure_ascii=False) + "\n"
        try:
            with socket.create_connection((self.host, self.port), timeout=self.timeout) as connection:
                connection.sendall(message.encode("utf-8"))
                response_file = connection.makefile("r", encoding="utf-8")
                line = response_file.readline()
        except OSError as exc:
            raise ConnectionError(
                f"无法连接 MuJoCo 控制服务 {self.host}:{self.port}；请先运行 wit_mujoco serve"
            ) from exc
        if not line:
            raise ConnectionError("MuJoCo 控制服务未返回数据")
        response = json.loads(line)
        if not response.get("ok"):
            raise RuntimeError(response.get("error", "MuJoCo 控制命令执行失败"))
        return response

    def status(self) -> dict:
        return self.request("status")

    def state(self) -> dict:
        return self.request("state")

    def set_target(self, joints: list[float] | dict[str, float]) -> dict:
        return self.request("set_target", joints=joints)

    def set_gripper(self, opening: float) -> dict:
        return self.request("set_gripper", opening=opening)

    def set_control(self, enabled: bool, *, hold_current: bool = True) -> dict:
        return self.request("set_control", enabled=enabled, hold_current=hold_current)

    def reset_arm(self) -> dict:
        return self.request("reset_arm")

    def reset_scene(self) -> dict:
        return self.request("reset_scene")

    def reset_object(self, name: str, position: list[float]) -> dict:
        return self.request("reset_object", name=name, position=position)

    def object_state(self, name: str) -> dict:
        return self.request("object_state", name=name)

    def contacts(self) -> dict:
        return self.request("contacts")
