"""WIT_mujoco 统一命令行入口。"""

from __future__ import annotations

import argparse
import math
import time

import mujoco
import numpy as np

from .control import PoseHoldController
from .actions.remote import DEFAULT_HOST, DEFAULT_PORT
from .actions.server import run_control_server
from .interactive import run_interactive_menu
from .registry import (
    DEFAULT_PRODUCT_ID,
    available_products,
    load_model,
    load_product,
    missing_required_joints,
)


def _product_argument(parser: argparse.ArgumentParser, *, allow_all: bool = False) -> None:
    choices = list(available_products())
    if allow_all:
        choices.insert(0, "all")
    parser.add_argument(
        "--product",
        default=DEFAULT_PRODUCT_ID,
        choices=choices,
        help=f"机械臂电机配置版本（默认 {DEFAULT_PRODUCT_ID}，Panthera-HT电机）",
    )


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="WIT 仓库统一 MuJoCo 后端")
    subparsers = parser.add_subparsers(dest="command")

    menu = subparsers.add_parser("menu", help="交互选择动作（默认使用Panthera-HT电机）")
    _product_argument(menu)

    subparsers.add_parser("list", help="列出产品及其模型")

    validate = subparsers.add_parser("validate", help="加载模型并执行短时步进检查")
    _product_argument(validate, allow_all=True)
    validate.add_argument("--model", help="只检查指定模型；仅支持单一产品")
    validate.add_argument("--steps", type=int, default=20, help="检查步数（默认 20）")

    run = subparsers.add_parser("run", help="运行一个产品模型")
    _product_argument(run)
    run.add_argument("--model", help="模型变体；默认读取产品配置")
    run.add_argument(
        "--seconds",
        type=float,
        help="仿真时长；查看器默认运行到手动关闭，无界面默认 360 秒",
    )
    run.add_argument("--viewer", action="store_true", help="打开 MuJoCo 被动查看器")
    run.add_argument(
        "--viewer-fps",
        type=float,
        default=60.0,
        help="查看器状态同步帧率（默认 60；不改变物理步长）",
    )
    run.add_argument(
        "--show-collision",
        action="store_true",
        help="显示 group 3 碰撞网格；默认隐藏以提高渲染性能",
    )
    run.add_argument(
        "--passive",
        action="store_true",
        help="关闭默认的重力补偿与初始姿态保持，观察自然动力学",
    )

    serve = subparsers.add_parser("serve", help="打开常驻MuJoCo并接受动作脚本控制")
    _product_argument(serve)
    serve.add_argument("--model", help="模型变体；默认读取产品配置")
    serve.add_argument("--host", default=DEFAULT_HOST, help="监听地址（默认仅本机）")
    serve.add_argument("--port", type=int, default=DEFAULT_PORT, help="控制端口（默认8765）")
    serve_view = serve.add_mutually_exclusive_group()
    serve_view.add_argument(
        "--viewer",
        dest="viewer",
        action="store_true",
        help="打开 MuJoCo 查看器（默认）",
    )
    serve_view.add_argument(
        "--headless",
        dest="viewer",
        action="store_false",
        help="不打开查看器",
    )
    serve.set_defaults(viewer=True)
    serve.add_argument("--viewer-fps", type=float, default=60.0)
    serve.add_argument("--show-collision", action="store_true")
    return parser


def command_list() -> int:
    for product_id in available_products():
        product = load_product(product_id)
        names = ", ".join(
            f"{name}{' (默认)' if name == product.default_model else ''}"
            for name in product.models
        )
        print(f"{product.product_id}: {product.display_name}\n  模型: {names}")
    return 0


def _validate_one(product_id: str, model_name: str | None, steps: int) -> None:
    product, spec, model = load_model(product_id, model_name)
    missing = missing_required_joints(product, model)
    if missing:
        raise RuntimeError(f"缺少必要关节：{', '.join(missing)}")
    data = mujoco.MjData(model)
    for _ in range(steps):
        mujoco.mj_step(model, data)
    if not np.isfinite(data.qpos).all() or not np.isfinite(data.qvel).all():
        raise RuntimeError("步进后状态包含 NaN 或 Inf")
    print(
        f"通过  {product.product_id}/{spec.name}  "
        f"nq={model.nq} nv={model.nv} nu={model.nu} steps={steps}"
    )


def command_validate(product_id: str, model_name: str | None, steps: int) -> int:
    if steps <= 0:
        raise ValueError("--steps 必须大于 0")
    if product_id == "all":
        if model_name:
            raise ValueError("--product all 不能与 --model 同时使用")
        for item in available_products():
            product = load_product(item)
            for name in product.models:
                _validate_one(item, name, steps)
    else:
        _validate_one(product_id, model_name, steps)
    return 0


def _run_viewer(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    seconds: float | None,
    viewer_fps: float,
    show_collision: bool,
    controller: PoseHoldController | None,
) -> None:
    """物理按模型步长运行，场景状态只按显示帧率同步。"""
    if viewer_fps <= 0:
        raise ValueError("--viewer-fps 必须大于 0")

    from mujoco import viewer as mujoco_viewer

    simulation_start = data.time
    simulation_end = math.inf if seconds is None else simulation_start + seconds
    frame_period = 1.0 / viewer_fps
    next_frame_time = simulation_start
    wall_start = time.perf_counter()

    with mujoco_viewer.launch_passive(model, data) as window:
        # 高精度碰撞网格统一放在 group 3。物理仍然使用它们，只是不送去渲染。
        window.opt.geomgroup[3] = int(show_collision)
        while window.is_running() and data.time < simulation_end:
            next_frame_time = min(simulation_end, next_frame_time + frame_period)
            while data.time < next_frame_time:
                if controller is not None:
                    controller.apply(data)
                mujoco.mj_step(model, data)

            target_wall_time = wall_start + (data.time - simulation_start)
            remaining = target_wall_time - time.perf_counter()
            if remaining > 0:
                time.sleep(remaining)
            window.sync()

    # MuJoCo 被动查看器的 close() 只发退出请求。等待后台窗口线程释放模型，
    # 避免短时 --seconds 运行结束时解释器提前销毁 C++ 资源。
    shutdown_deadline = time.perf_counter() + 5.0
    while window.m is not None and time.perf_counter() < shutdown_deadline:
        time.sleep(0.01)


def command_run(
    product_id: str,
    model_name: str | None,
    seconds: float | None,
    viewer: bool,
    viewer_fps: float,
    show_collision: bool,
    passive: bool,
) -> int:
    if seconds is not None and seconds <= 0:
        raise ValueError("--seconds 必须大于 0")
    product, spec, model = load_model(product_id, model_name)
    data = mujoco.MjData(model)
    controller = None if passive else PoseHoldController(product, model, data)
    duration = seconds if seconds is not None else (None if viewer else 360.0)
    duration_text = "直到关闭窗口" if duration is None else f"{duration:g} 秒"
    print(f"运行 {product.display_name} / {spec.name}，仿真时长 {duration_text}")
    print("控制模式：" + ("无控制自然动力学" if passive else "重力补偿 + 初始姿态保持"))

    if viewer:
        _run_viewer(model, data, duration, viewer_fps, show_collision, controller)
    else:
        assert duration is not None
        steps = math.ceil(duration / model.opt.timestep)
        for _ in range(steps):
            if controller is not None:
                controller.apply(data)
            mujoco.mj_step(model, data)
        print(f"完成 {steps} 步，最终仿真时间 {data.time:.3f} 秒")
    return 0


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.command is None:
        return run_interactive_menu(DEFAULT_PRODUCT_ID)
    if args.command == "menu":
        return run_interactive_menu(args.product)
    if args.command == "list":
        return command_list()
    if args.command == "validate":
        return command_validate(args.product, args.model, args.steps)
    if args.command == "run":
        return command_run(
            args.product,
            args.model,
            args.seconds,
            args.viewer,
            args.viewer_fps,
            args.show_collision,
            args.passive,
        )
    if args.command == "serve":
        return run_control_server(
            args.product,
            args.model,
            host=args.host,
            port=args.port,
            viewer=args.viewer,
            viewer_fps=args.viewer_fps,
            show_collision=args.show_collision,
        )
    raise AssertionError(f"未处理的命令：{args.command}")
