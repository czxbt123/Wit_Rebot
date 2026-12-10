"""Small ROS-free CLI built on the public Wit_Rebot SDK."""

from __future__ import annotations

import argparse
import os
import sys

from .client import WitRebotClient, WitRebotError


def _confirm(args: argparse.Namespace, action: str) -> None:
    if args.confirm:
        return
    answer = input(
        f"{action}：确认机械臂已支撑、工作区已清空且急停可用？[y/N] "
    ).strip().lower()
    if answer not in {"y", "yes"}:
        raise KeyboardInterrupt


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="wit-rebot")
    parser.add_argument(
        "--endpoint", default=os.environ.get("WITD_ENDPOINT", "127.0.0.1:8765")
    )
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("state", help="读取 J1～J7 状态，不使能电机")

    gravity = commands.add_parser("gravity", help="启动阻尼/自由重力补偿")
    gravity.add_argument("--mode", choices=("damped", "free", "velocity_lock"), default="damped")
    gravity.add_argument("--csv", action="store_true")
    gravity.add_argument("--confirm", action="store_true")

    move = commands.add_parser("movej", help="POS_VEL 运动到六关节弧度目标")
    move.add_argument("positions", nargs=6, type=float, metavar="RAD")
    move.add_argument("--velocity", type=float, default=0.2)
    move.add_argument("--confirm", action="store_true")

    grasp = commands.add_parser("grasp", help="执行 J7 接触夹持")
    grasp.add_argument("--mode", choices=("soft", "standard"), default="soft")
    grasp.add_argument("--minimum-travel", type=float, default=0.05)
    grasp.add_argument("--confirm", action="store_true")

    commands.add_parser("release", help="停止保持并失能（若当前会话拥有控制）")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = _parser().parse_args(argv)
    try:
        with WitRebotClient(args.endpoint) as robot:
            if args.command == "state":
                state = robot.state(telemetry=True)
                print(f"runtime={state.runtime_state} backend={state.backend}")
                for motor in state.motors:
                    print(
                        f"J{motor.get('motor_id')}: q={float(motor.get('position', 0.0)):+.6f} rad "
                        f"dq={float(motor.get('velocity', 0.0)):+.6f} rad/s "
                        f"tau={float(motor.get('torque', 0.0)):+.3f} N·m"
                    )
            elif args.command == "gravity":
                _confirm(args, "启动重力补偿")
                robot.start_gravity(args.mode, record_csv=args.csv)
                input("重力补偿运行中，按 Enter 停止并失能…")
                robot.stop_demo(home=False)
            elif args.command == "movej":
                _confirm(args, "发送关节运动")
                robot.enable_hold(args.velocity, safety_confirmed=True)
                robot.move_joints_posvel(args.positions, args.velocity)
                input("命令已发送，按 Enter 停止保持并失能…")
                robot.release()
            elif args.command == "grasp":
                _confirm(args, "闭合夹爪")
                robot.grasp(args.mode, args.minimum_travel)
                print(robot.wait_for_grasp())
            elif args.command == "release":
                robot.release()
        return 0
    except KeyboardInterrupt:
        print("已取消。")
        return 130
    except (OSError, ValueError, WitRebotError, TimeoutError) as error:
        print(f"错误：{error}", file=sys.stderr)
        return 1
