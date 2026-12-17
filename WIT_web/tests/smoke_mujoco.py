"""Explicit offline integration check. No discovery or hardware fallback."""

import asyncio
from contextlib import ExitStack
import os
from pathlib import Path
import secrets
import socket
import subprocess
import sys
import time
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "WIT_web"))

import app
from backend.local_runtime import LocalRuntime, launcher


def local_port():
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def stop_process(process):
    if process.poll() is None:
        process.terminate()
        process.wait(timeout=5)


def launch(stack, command, port, env):
    process = subprocess.Popen(command, env=env, cwd=ROOT)
    stack.callback(stop_process, process)
    for _ in range(200):
        if process.poll() is not None:
            raise RuntimeError(f"Simulation service exited with {process.returncode}")
        try:
            with socket.create_connection(("127.0.0.1", port), timeout=0.1):
                return process
        except ConnectionRefusedError:
            time.sleep(0.05)
    raise TimeoutError("Simulation startup failed")


async def exercise(runtime):
    result = await app.connect(app.ConnectBody(channel=runtime.endpoint, auto_start=False))
    try:
        if (result["backend"] != "mujoco" or
                result["motion_protocol"] != "wit_simulator_motor_bridge" or
                "shutdown_idle" not in result["features"]):
            raise RuntimeError("Expected a dedicated MuJoCo backend")
        print("Connected", result["backend"], result["features"])
        await asyncio.sleep(0.25)
        hold = await app.hold_arm(app.ArmHoldBody(safety_confirmed=True))
        assert hold["ok"]
        await asyncio.sleep(0.1)
        await app.diagnostic_record_start()
        state = await app.status()
        assert len(state["motors"]) == 7
        joints = [m["position"] for m in state["motors"][:6]]
        print("Initial feedback", joints)
        points = [[joints[0] + step * 0.002, *joints[1:]] for step in range(11)]
        path = await app.move_arm_path(app.ArmPathBody(
            mode="pos_vel", points=points, velocity_limit=0.3, safety_confirmed=True,
        ))
        assert path["ok"] and path["command_count"] == 1
        print("Executed", path)
        await asyncio.sleep(0.15)
        delta = (await app.status())["motors"][0]["position"] - joints[0]
        print("MuJoCo J1 feedback delta", delta)
        assert delta > 0.005
        try:
            await asyncio.to_thread(runtime.stop)
        except RuntimeError as exc:
            print("Refused busy shutdown", exc)
        else:
            raise AssertionError("active hold must prevent shutdown")
        await app.diagnostic_record_stop()
        await app.safe_exit_arm(app.ArmExitBody(policy="home", velocity_limit=0.2, safety_confirmed=True))
        print("Return home confirmed")
    finally:
        await app.disconnect()
    await asyncio.to_thread(runtime.stop)
    assert runtime.process is None
    print("Idle shutdown confirmed")
    await app.diagnostic_recording.plot()
    assert app.diagnostic_recording.last_png.read_bytes().startswith(b"\x89PNG")
    print("CSV and PNG generated")


def main():
    with ExitStack() as stack:
        app.diagnostic_recording.record_directory = Path(stack.enter_context(TemporaryDirectory()))
        port = local_port()
        launch(stack, [
            str(ROOT / "miniforge3/envs/wit-rebot/bin/python"), "-m", "wit_mujoco", "serve",
            "--product", "wit_rebot_ht_v1", "--headless", "--port", str(port),
        ], port, {**os.environ, "PYTHONPATH": str(ROOT / "WIT_mujoco")})
        rpc_port = local_port()
        runtime = LocalRuntime(ROOT, f"127.0.0.1:{rpc_port}")
        command = runtime.command() + ["--simulator", f"mujoco@127.0.0.1:{port}"]
        env = launcher.witd_environment(Path(command[0]))
        runtime._owner_token = secrets.token_hex(32)
        env["WITD_WEB_OWNER_TOKEN"] = runtime._owner_token
        runtime.process = launch(stack, command, rpc_port, env)
        asyncio.run(exercise(runtime))


if __name__ == "__main__":
    main()
