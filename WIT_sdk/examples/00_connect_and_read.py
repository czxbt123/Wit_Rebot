#!/usr/bin/env python3
"""Connect without ROS 2 and print J1..J7 feedback."""

from wit_rebot_sdk import WitRebotClient


with WitRebotClient() as robot:
    state = robot.state()
    print(f"runtime={state.runtime_state} backend={state.backend} fault={state.fault or '-'}")
    for motor in state.motors:
        print(
            f"J{motor['motor_id']}: position={float(motor.get('position', 0.0)):+.6f} rad "
            f"velocity={float(motor.get('velocity', 0.0)):+.6f} rad/s"
        )
