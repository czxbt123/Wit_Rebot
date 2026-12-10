#!/usr/bin/env python3
"""Minimal guarded POS_VEL example; no ROS 2 is involved."""

import argparse

from wit_rebot_sdk import WitRebotClient


parser = argparse.ArgumentParser()
parser.add_argument("positions", nargs=6, type=float, metavar="RAD")
parser.add_argument("--velocity", type=float, default=0.2)
parser.add_argument("--confirm", action="store_true")
args = parser.parse_args()
if not args.confirm:
    parser.error("clear the workspace, support the arm, then pass --confirm")

with WitRebotClient() as robot:
    robot.enable_hold(args.velocity, safety_confirmed=True)
    robot.move_joints_posvel(args.positions, args.velocity)
    input("Motion sent. Press Enter to disable the arm...")
    robot.release()
