"""动作客户端共享的连接、配置和目标发送工具。"""

from __future__ import annotations

import argparse
from collections.abc import Callable
from pathlib import Path
import time

import yaml

from wit_mujoco.actions import ActionClient
from wit_mujoco.actions.remote import DEFAULT_HOST, DEFAULT_PORT
from wit_mujoco.registry import available_products


MODULE_ROOT = Path(__file__).resolve().parents[2]
ACTION_CONFIG_ROOT = MODULE_ROOT / "config" / "actions"


def add_connection_arguments(parser: argparse.ArgumentParser, *, duration: float | None = None) -> None:
    parser.add_argument("--product", choices=available_products(), help="可选；用于核对当前服务的电机版本")
    if duration is not None:
        parser.add_argument("--duration", type=float, default=duration)
    parser.add_argument("--host", default=DEFAULT_HOST)
    parser.add_argument("--port", type=int, default=DEFAULT_PORT)
    parser.add_argument("--rate", type=float, default=50.0, help="发送目标频率Hz（默认50）")


def load_config(name: str) -> dict:
    path = ACTION_CONFIG_ROOT / name
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def connect(args: argparse.Namespace) -> tuple[ActionClient, dict]:
    client = ActionClient(args.host, args.port)
    status = client.status()
    if args.product and status["product"] != args.product:
        raise RuntimeError(
            f"当前打开的是 {status['product']}，但动作要求 {args.product}；请连接正确的电机版本"
        )
    print(f"已连接：{status['product']} / {status['model']} ({args.host}:{args.port})")
    return client, status


def stream_targets(
    client: ActionClient,
    duration: float,
    rate: float,
    target_at: Callable[[float], list[float]],
) -> None:
    if duration <= 0 or rate <= 0:
        raise ValueError("动作时长和发送频率必须大于0")
    started = time.monotonic()
    period = 1.0 / rate
    next_tick = started
    while True:
        elapsed = time.monotonic() - started
        if elapsed >= duration:
            break
        client.set_target(target_at(elapsed))
        next_tick += period
        remaining = next_tick - time.monotonic()
        if remaining > 0:
            time.sleep(remaining)
    client.set_target(target_at(duration))


def print_state(client: ActionClient) -> None:
    state = client.state()
    values = ", ".join(f"{value:+.3f}" for value in state["joints"])
    print(f"最终关节角(rad)：[{values}]")
