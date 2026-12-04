"""单终端 MuJoCo 电机版本与动作交互菜单。"""

from __future__ import annotations

from dataclasses import dataclass
import math
import os
from pathlib import Path
import socket
import subprocess
import sys
import threading
import time

import yaml

from .actions.remote import ActionClient, DEFAULT_HOST
from .actions.server import run_control_server
from .registry import DEFAULT_PRODUCT_ID, load_product


MODULE_ROOT = Path(__file__).resolve().parents[1]
ACTION_ROOT = MODULE_ROOT / "examples" / "actions"
ACTION_CONFIG_ROOT = MODULE_ROOT / "config" / "actions"


@dataclass(frozen=True)
class ActionMenuItem:
    number: str
    title: str
    filename: str


ACTION_MENU = (
    ActionMenuItem("1", "回到 Home 姿态", "01_Wit_rebot_home_pose.py"),
    ActionMenuItem("2", "单关节位置测试", "02_Wit_rebot_single_joint_step.py"),
    ActionMenuItem("3", "单关节正弦运动", "03_Wit_rebot_joint_sine.py"),
    ActionMenuItem("4", "多点关节轨迹", "04_Wit_rebot_joint_sequence.py"),
    ActionMenuItem("5", "重力补偿对比", "05_Wit_rebot_gravity_compensation.py"),
    ActionMenuItem("6", "方块接触测试", "06_Wit_rebot_contact_test.py"),
)

def _choose(
    prompt: str, choices: dict[str, str], *, default: str | None = None
) -> str:
    while True:
        selected = input(prompt).strip().lower() or (default or "")
        if selected in choices:
            return choices[selected]
        print("输入无效，请输入菜单中的编号。程序仅在按 Ctrl+C 时退出。")


def choose_action() -> ActionMenuItem:
    print("\n请选择要运行的 MuJoCo 动作：")
    for item in ACTION_MENU:
        print(f"  {item.number}. {item.title}")
    number = _choose("输入编号并回车：", {item.number: item.number for item in ACTION_MENU})
    return next(item for item in ACTION_MENU if item.number == number)


def _available_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
        probe.bind((DEFAULT_HOST, 0))
        return int(probe.getsockname()[1])


def _subprocess_environment() -> dict[str, str]:
    environment = os.environ.copy()
    current = environment.get("PYTHONPATH")
    environment["PYTHONPATH"] = str(MODULE_ROOT) + (os.pathsep + current if current else "")
    environment["PYTHONDONTWRITEBYTECODE"] = "1"
    return environment


def _run_action(item: ActionMenuItem, product_id: str, port: int) -> int:
    script = ACTION_ROOT / item.filename
    command = [
        sys.executable,
        str(script),
        "--product",
        product_id,
        "--host",
        DEFAULT_HOST,
        "--port",
        str(port),
    ]
    command.extend(_action_arguments(item, product_id, port))
    print(f"\n开始动作：{item.title}")
    completed = subprocess.run(command, env=_subprocess_environment(), check=False)
    if completed.returncode == 0:
        print(f"动作完成：{item.title}")
    else:
        print(f"动作结束但返回错误码 {completed.returncode}：{item.title}")
    return completed.returncode


def _prompt_float(
    prompt: str,
    *,
    minimum: float | None = None,
    maximum: float | None = None,
    default: float | None = None,
) -> float:
    while True:
        suffix = f" [默认 {default:g}]" if default is not None else ""
        raw = input(f"{prompt}{suffix}：").strip()
        if not raw and default is not None:
            value = default
        else:
            try:
                value = float(raw)
            except ValueError:
                print("请输入有效数字。")
                continue
        if minimum is not None and value < minimum:
            print(f"输入不能小于 {minimum:g}。")
            continue
        if maximum is not None and value > maximum:
            print(f"输入不能大于 {maximum:g}。")
            continue
        return value


def _choose_joint(status: dict) -> tuple[str, int, float, float]:
    names = status["joint_names"]
    ranges = status["joint_ranges"]
    print("\n请选择关节：")
    choices: dict[str, str] = {}
    for index, (name, limits) in enumerate(zip(names, ranges), start=1):
        low_deg, high_deg = map(math.degrees, limits)
        print(f"  {index}. {name}  范围 [{low_deg:.1f}°, {high_deg:.1f}°]")
        choices[str(index)] = str(index - 1)
    selected = int(_choose("输入关节编号并回车：", choices))
    low, high = map(float, ranges[selected])
    return names[selected], selected, low, high


def _load_action_config(filename: str) -> dict:
    return yaml.safe_load((ACTION_CONFIG_ROOT / filename).read_text(encoding="utf-8"))


def _action_arguments(item: ActionMenuItem, product_id: str, port: int) -> list[str]:
    if item.number not in {"2", "3"}:
        return []

    client = ActionClient(DEFAULT_HOST, port)
    status = client.status()
    joint_name, joint_index, low, high = _choose_joint(status)
    low_deg, high_deg = math.degrees(low), math.degrees(high)

    if item.number == "2":
        target_deg = _prompt_float(
            f"输入 {joint_name} 目标角度(°)，允许范围 [{low_deg:.1f}, {high_deg:.1f}]",
            minimum=low_deg,
            maximum=high_deg,
        )
        duration = _prompt_float("输入运动时间(s)，直接回车使用默认值", minimum=0.1, default=2.0)
        return ["--joint", joint_name, "--target", str(math.radians(target_deg)), "--duration", str(duration)]

    home = _load_action_config("Wit_Rebot_home.yaml")["products"][product_id]["joints"]
    sine = _load_action_config("Wit_Rebot_sine.yaml")
    default_center_deg = math.degrees(float(home[joint_index]))
    center_margin_deg = 0.1
    center_deg = _prompt_float(
        f"输入 {joint_name} 正弦中心角度(°)，允许范围 "
        f"[{low_deg+center_margin_deg:.1f}, {high_deg-center_margin_deg:.1f}]",
        minimum=low_deg + center_margin_deg,
        maximum=high_deg - center_margin_deg,
        default=default_center_deg,
    )
    maximum_amplitude_deg = min(center_deg - low_deg, high_deg - center_deg)
    default_amplitude_deg = min(math.degrees(float(sine["amplitude"])), maximum_amplitude_deg)
    amplitude_deg = _prompt_float(
        f"输入摆动幅度(°)，最大 {maximum_amplitude_deg:.1f}",
        minimum=0.1,
        maximum=maximum_amplitude_deg,
        default=default_amplitude_deg,
    )
    frequency = _prompt_float(
        "输入正弦频率(Hz)，直接回车使用默认值",
        minimum=0.01,
        default=float(sine["frequency"]),
    )
    duration = _prompt_float(
        "输入动作持续时间(s)，直接回车使用默认值",
        minimum=0.1,
        default=float(sine["duration"]),
    )
    return [
        "--joint",
        joint_name,
        "--center",
        str(math.radians(center_deg)),
        "--amplitude",
        str(math.radians(amplitude_deg)),
        "--frequency",
        str(frequency),
        "--duration",
        str(duration),
    ]


def _wait_for_server(client: ActionClient, errors: list[BaseException], timeout: float = 15.0) -> None:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if errors:
            raise RuntimeError("MuJoCo服务启动失败") from errors[0]
        try:
            client.status()
            return
        except ConnectionError:
            time.sleep(0.1)
    raise TimeoutError("等待MuJoCo服务启动超时")


def run_interactive_menu(product_id: str = DEFAULT_PRODUCT_ID) -> int:
    """使用指定产品循环执行动作，Ctrl+C 才结束整个程序。"""
    product = load_product(product_id)
    port = _available_port()
    stop_event = threading.Event()
    ready_event = threading.Event()
    errors: list[BaseException] = []

    def server_target() -> None:
        try:
            run_control_server(
                product_id,
                host=DEFAULT_HOST,
                port=port,
                viewer=True,
                stop_event=stop_event,
                ready_event=ready_event,
            )
        except BaseException as exc:
            errors.append(exc)
            ready_event.set()

    server_thread = threading.Thread(target=server_target, name="wit-mujoco-server", daemon=True)
    server_thread.start()
    client = ActionClient(DEFAULT_HOST, port)

    try:
        if not ready_event.wait(15.0):
            raise TimeoutError("等待MuJoCo窗口启动超时")
        _wait_for_server(client, errors)
        print(f"\nMuJoCo已启动：{product.display_name}")
        print("可连续运行动作；只有按 Ctrl+C 才会关闭MuJoCo并退出。")

        while True:
            item = choose_action()
            _run_action(item, product_id, port)
            while input("输入 q 并回车：复位机械臂并返回动作菜单：").strip().lower() != "q":
                print("请输入 q。整个程序仅在按 Ctrl+C 时退出。")
            client.reset_scene()
            print("机械臂和场景已复位。")
    except (KeyboardInterrupt, EOFError):
        print("\n收到退出信号，正在关闭MuJoCo……")
    finally:
        stop_event.set()
        server_thread.join(timeout=8.0)
        if server_thread.is_alive():
            print("警告：MuJoCo后台线程未在预期时间内结束。")
    return 0
