#!/usr/bin/env python3
"""Read Wit_Rebot_HT SDK, CANboard and motor firmware versions safely."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import re
import subprocess
import sys
import unicodedata


PROJECT_ROOT = Path(__file__).resolve().parents[2]
SDK_PATTERN = re.compile(r"Got params SDK_version:\s*v(?P<version>\d+\.\d+\.\d+)")
BOARD_PATTERN = re.compile(
    r"CANboard\((?P<id>\d+)\) version is:\s*v(?P<version>\d+\.\d+\.\d+)"
)
MOTOR_PATTERN = re.compile(
    r"motors\[\d+\]:\s*id:(?P<id>\d+)\s+v(?P<version>\d+\.\d+\.\d+)"
)
FUNCTION_PATTERN = re.compile(r"fun_v\s*=\s*(?P<version>\d+)")


def parse_version_report(output: str) -> dict:
    """Parse the stable version lines printed by the official HT SDK."""
    sdk = SDK_PATTERN.search(output)
    boards = {
        int(match.group("id")): match.group("version")
        for match in BOARD_PATTERN.finditer(output)
    }
    motors = {
        int(match.group("id")): match.group("version")
        for match in MOTOR_PATTERN.finditer(output)
    }
    function = FUNCTION_PATTERN.search(output)
    return {
        "sdk": sdk.group("version") if sdk else None,
        "canboards": boards,
        "motors": motors,
        "function_version": int(function.group("version")) if function else None,
    }


def display_width(value: object) -> int:
    """Return the number of terminal columns used by Chinese/ASCII text."""
    return sum(
        2 if unicodedata.east_asian_width(character) in {"W", "F"} else 1
        for character in str(value)
    )


def pad_display(value: object, width: int) -> str:
    text = str(value)
    return text + " " * max(0, width - display_width(text))


def render_report(report: dict) -> str:
    lines = [
        "",
        "Wit_Rebot_HT 固件版本",
        "=" * 54,
        f"高擎 SDK              v{report['sdk'] or '未读取'}",
    ]
    for board_id, version in sorted(report["canboards"].items()):
        lines.append(f"CANboard {board_id:<2}           v{version}")
    joint_width = 12
    motor_id_width = 14
    lines.extend((
        "-" * 54,
        pad_display("关节", joint_width)
        + pad_display("电机 ID", motor_id_width)
        + "固件版本",
    ))
    for motor_id in range(1, 8):
        label = "J7 夹爪" if motor_id == 7 else f"J{motor_id}"
        version = report["motors"].get(motor_id, "未读取")
        lines.append(
            pad_display(label, joint_width)
            + pad_display(motor_id, motor_id_width)
            + f"v{version}"
        )
    if report["function_version"] is not None:
        lines.extend(("-" * 54, f"协议功能版本          fun_v{report['function_version']}"))
    lines.extend((
        "=" * 54,
        "查询完成：本程序未使能电机，也未发送运动命令。",
    ))
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="只读查看 Wit_Rebot_HT 的 SDK、CANboard 与 J1～J7 固件版本"
    )
    parser.add_argument("--json", action="store_true", help="输出机器可读 JSON")
    parser.add_argument("--raw", action="store_true", help="同时输出 HT SDK 原始日志")
    args = parser.parse_args(argv)

    if str(PROJECT_ROOT) not in sys.path:
        sys.path.insert(0, str(PROJECT_ROOT))
    try:
        from WIT_commissioning.common.witd_launcher import (
            active_file,
            verify_witd,
            witd_environment,
        )

        runtime = active_file("deployment")[1]["runtime"]
        transport = runtime["transport"]
        if transport["type"] != "high_torque_sdk_serial":
            raise RuntimeError("请先在 configs/active.yaml 选用 Wit_Rebot_HT")
        executable = verify_witd(runtime["executable"])
        command = [
            str(executable), "--hardware-info",
            "--backend", "high_torque",
            "--transport", transport["type"],
            "--device", runtime["device"],
            "--baud", str(runtime["baud"]),
            "--vendor-config", str(PROJECT_ROOT / transport["vendor_config"]),
        ]
        result = subprocess.run(
            command,
            cwd=PROJECT_ROOT,
            env=witd_environment(executable),
            capture_output=True,
            text=True,
            timeout=15,
            check=False,
        )
        output = result.stdout + result.stderr
        if result.returncode:
            detail = next(
                (line.removeprefix("witd: ") for line in output.splitlines()
                 if line.startswith("witd:")),
                output.strip() or f"witd 退出码 {result.returncode}",
            )
            raise RuntimeError(detail)

        report = parse_version_report(output)
        missing = []
        if report["sdk"] is None:
            missing.append("SDK")
        if not report["canboards"]:
            missing.append("CANboard")
        missing_motors = sorted(set(range(1, 8)) - set(report["motors"]))
        if missing_motors:
            missing.append("电机 " + ", ".join(f"J{item}" for item in missing_motors))
        if missing:
            raise RuntimeError("版本回包不完整：" + "、".join(missing))

        if args.raw:
            print(output.rstrip())
        if args.json:
            print(json.dumps(report, ensure_ascii=False, sort_keys=True))
        else:
            print(render_report(report))
        return 0
    except ModuleNotFoundError as error:
        if error.name != "yaml":
            raise
        from WIT_commissioning.common.python_environment import (
            reexec_with_project_python,
        )
        try:
            reexec_with_project_python(
                PROJECT_ROOT, Path(__file__), argv or sys.argv[1:], "yaml"
            )
        except RuntimeError as environment_error:
            print(str(environment_error), file=sys.stderr)
    except subprocess.TimeoutExpired:
        print("版本查询超时，请检查通信板、电源和串口占用。", file=sys.stderr)
    except (KeyError, OSError, RuntimeError, TypeError, ValueError) as error:
        print(f"版本查询失败：{error}", file=sys.stderr)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
