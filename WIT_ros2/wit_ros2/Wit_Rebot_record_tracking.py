"""Record ROS controller tracking and the latest read-only witd command."""

import argparse
import csv
import json
import math
from pathlib import Path
import socket
import time

import rclpy
from control_msgs.msg import JointTrajectoryControllerState


def main():
    parser = argparse.ArgumentParser(description="记录 ROS 轨迹参考、关节反馈和 witd 下发位置")
    parser.add_argument("output", type=Path)
    parser.add_argument("--topic", default="/arm_controller/controller_state")
    parser.add_argument("--rpc-port", type=int, default=8765)
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    names = tuple(f"joint{axis}" for axis in range(1, 7))
    signals = ("target_rad", "command_rad", "actual_rad", "target_velocity_rad_s",
               "actual_velocity_rad_s", "feedback_age_ms")
    header = ["elapsed_s", "stamp_s", "state", "rpc_ms", *(
        f"j{axis}_{signal}" for axis in range(1, 7) for signal in signals
    )]

    with socket.create_connection(("127.0.0.1", args.rpc_port), timeout=0.1) as connection:
        with connection.makefile("rb") as reader, args.output.open("x", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(header)
            rclpy.init()
            node = rclpy.create_node("wit_tracking_csv")
            first_stamp = last_stamp = None
            rows = 0

            def sample(message):
                nonlocal first_stamp, last_stamp, rows
                reference = message.reference if message.reference.positions else message.desired
                feedback = message.feedback if message.feedback.positions else message.actual
                if any(name not in message.joint_names for name in names):
                    return
                positions = len(message.joint_names)
                if len(reference.positions) != positions or len(feedback.positions) != positions:
                    return
                stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
                if last_stamp is not None and stamp <= last_stamp:
                    return
                # ROS reference and feedback share a timestamp. The wire target
                # is the separate, read-only snapshot taken just after this sample.
                started = time.monotonic()
                connection.sendall(b"TELEMETRY\n")
                reply = json.loads(reader.readline(1024 * 1024))
                if not reply.get("ok"):
                    raise RuntimeError(f"witd 拒绝记录查询：{reply.get('error')}")
                rpc_ms = (time.monotonic() - started) * 1000
                motors = {motor["motor_id"]: motor for motor in reply.get("motors", [])}
                if first_stamp is None:
                    first_stamp = stamp
                    print(f"开始记录 {args.output}", flush=True)
                row = [stamp - first_stamp, stamp, reply.get("state"), rpc_ms]
                for axis, name in enumerate(names, 1):
                    index = message.joint_names.index(name)
                    motor = motors.get(axis, {})
                    row.extend((
                        reference.positions[index], motor.get("target_position"),
                        feedback.positions[index],
                        reference.velocities[index] if len(reference.velocities) == positions else math.nan,
                        feedback.velocities[index] if len(feedback.velocities) == positions else math.nan,
                        motor.get("feedback_age_ms"),
                    ))
                writer.writerow(row)
                rows += 1
                if rows % 50 == 0 or rows == 1:
                    stream.flush()
                last_stamp = stamp

            node.create_subscription(JointTrajectoryControllerState, args.topic, sample, 10)
            try:
                rclpy.spin(node)
            except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
                pass
            finally:
                node.destroy_node()
                rclpy.try_shutdown()
                print(f"CSV 已保存，共 {rows} 个样本。{args.output}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
