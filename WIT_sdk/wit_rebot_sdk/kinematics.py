"""Structured ownership of one ``witd --kinematics-console`` session.

The SDK talks to a stable machine marker instead of scraping translated human
prompts.  The proven C++ controller remains the sole hardware owner.
"""

from __future__ import annotations

from pathlib import Path
import queue
import re
import subprocess
import threading
import time
from typing import Any
from urllib.parse import urlsplit

try:
    from wit_core.config.effective import (
        active_controller, active_file, active_payload, find_witd,
        payload_arguments, repository_root, witd_environment,
    )
except ImportError:
    from WIT_core.wit_core.config.effective import (
        active_controller, active_file, active_payload, find_witd,
        payload_arguments, repository_root, witd_environment,
    )


READY = "WIT_EVENT READY"


def _six(value: Any, name: str) -> list[float]:
    if not isinstance(value, list) or len(value) != 6:
        raise RuntimeError(f"{name} must contain six values")
    return [float(item) for item in value]


def kinematics_command(
    repository: str | Path,
    control_mode: str,
    *,
    payload: str | Path | None = None,
    timing: dict | None = None,
    simulator: str | None = None,
) -> list[str]:
    """Build a non-interactive control command from active product profiles."""
    root = repository_root(repository)
    if control_mode not in {"posvel", "mit"}:
        raise ValueError("control_mode must be posvel or mit")
    _, deployment = active_file("deployment", root)
    _, commissioning = active_file("commissioning", root)
    defaults = commissioning.get("console", {}).get(
        "kinematics_console", {}
    ).get("real_arm_defaults", {})
    runtime = deployment["runtime"]
    executable = find_witd(runtime.get("executable"), root)
    timing = timing or {}
    rate = float(defaults.get(
        "mit_rate_hz" if control_mode == "mit" else "rate_hz",
        runtime.get("control_rate_hz", 200),
    ))
    duration = float(timing.get("minimum_move_s", defaults.get("move_duration_s", 4)))
    settle = float(timing.get("settle_s", defaults.get("settle_s", 1)))
    settle_timeout = float(timing.get(
        "settle_timeout_s", defaults.get("settle_timeout_s", 8)
    ))
    joint_limits = _six(defaults.get(
        "joint_velocity_limits_rad_s", [0.5, 0.5, 0.5, 1, 1, 1]
    ), "joint_velocity_limits_rad_s")
    if "joint_velocity_limits_rad_s" in timing:
        joint_limits = _six(timing["joint_velocity_limits_rad_s"], "joint_velocity_limits_rad_s")
    command = [
        str(executable), "--kinematics-console", "--console-machine-protocol",
        "--confirm-kinematics-console", "--control-mode", control_mode,
        "--device", str(runtime.get("device", "/dev/ttyACM0")),
        "--rate-hz", f"{rate:g}", "--move-duration-s", f"{duration:g}",
        "--settle-s", f"{settle:g}", "--console-settle-timeout-s",
        f"{settle_timeout:g}", "--safe-home-velocity-limit",
        f"{float(defaults.get('safe_home_velocity_limit_rad_s', 0.5)):g}",
        "--joint-velocity-limits", ",".join(f"{value:g}" for value in joint_limits),
        "--movel-linear-speed", f"{float(defaults.get('movel_linear_speed_m_s', 0.05)):g}",
        "--movel-angular-speed", f"{float(defaults.get('movel_angular_speed_rad_s', 0.5)):g}",
    ]
    if defaults.get("safe_home_on_exit", True):
        command.append("--safe-home-on-exit")
    if defaults.get("read_only_rpc", False):
        endpoint = urlsplit(str(commissioning.get("runtime_url", "http://127.0.0.1:8765")))
        if endpoint.hostname not in {"127.0.0.1", "localhost"}:
            raise RuntimeError("kinematics read-only RPC must use localhost")
        command += [
            "--read-only-rpc", "--rpc-host", str(endpoint.hostname),
            "--rpc-port", str(endpoint.port or 8765),
        ]
    if simulator:
        command += ["--simulator", simulator]
    _payload_path, payload_value = active_payload(payload, root)
    command += payload_arguments(payload_value)

    if control_mode == "mit":
        _, controller = active_controller("mit", root)
        fields = (
            ("kp", "--mit-kp-list"), ("kd", "--mit-kd-list"),
            ("tau_scale", "--mit-tau-scales"),
            ("negative_direction_bias_nm", "--mit-negative-direction-biases"),
            ("positive_direction_bias_nm", "--mit-positive-direction-biases"),
        )
        for key, option in fields:
            command += [option, ",".join(f"{v:g}" for v in _six(controller[key], key))]
        command += [
            "--mit-direction-velocity-deadband",
            f"{float(controller['direction_velocity_deadband_rad_s']):g}",
            "--mit-direction-bias-ramp", f"{float(controller['bias_ramp_nm_per_s']):g}",
        ]
    else:
        _, controller = active_controller("posvel", root)
        trajectory = controller.get("trajectory", {})
        if trajectory.get("type") == "ruckig":
            command += [
                "--posvel-jerk-limited-trajectory", "--posvel-minimum-duration-s",
                f"{float(trajectory.get('minimum_duration_s', 0.5)):g}",
                "--posvel-trajectory-velocity-limits",
                ",".join(f"{v:g}" for v in (
                    joint_limits if "joint_velocity_limits_rad_s" in timing
                    else _six(trajectory["max_velocity_rad_s"], "max_velocity")
                )),
                "--posvel-max-accelerations",
                ",".join(f"{v:g}" for v in _six(trajectory["max_acceleration_rad_s2"], "max_acceleration")),
                "--posvel-max-jerks",
                ",".join(f"{v:g}" for v in _six(trajectory["max_jerk_rad_s3"], "max_jerk")),
            ]
        trim = controller.get("continuous_tracking_compensation", {})
        if trim.get("enabled", False):
            deadband = trim.get("correction_deadband_rad", 0.0001)
            command += [
                "--posvel-cartesian-trim",
                "--posvel-cartesian-trim-rate-hz", f"{float(trim.get('rate_hz', 10)):g}",
                "--posvel-cartesian-trim-gain", f"{float(trim.get('gain', 0.25)):g}",
                "--posvel-cartesian-trim-step", f"{float(trim.get('maximum_step_rad', 0.002)):g}",
                "--posvel-cartesian-trim-limit", f"{float(trim.get('maximum_total_rad', 0.02)):g}",
                "--posvel-cartesian-trim-deadband",
                f"{float(deadband[0] if isinstance(deadband, list) else deadband):g}",
                "--posvel-cartesian-trim-delay-s", f"{float(trim.get('delay_s', 0.5)):g}",
                "--posvel-cartesian-trim-velocity-gate",
                f"{float(trim.get('velocity_gate_rad_s', 0.05)):g}",
                "--posvel-cartesian-trim-settle-velocity-limit",
                f"{float(trim.get('settle_velocity_limit_rad_s', 0.10)):g}",
                "--posvel-cartesian-trim-start-fraction",
                f"{float(trim.get('start_fraction', 0.5)):g}",
                "--posvel-cartesian-trim-motors",
                ",".join(str(int(value)) for value in trim.get("motor_ids", range(1, 7))),
            ]
            if isinstance(deadband, list):
                command += [
                    "--posvel-cartesian-trim-deadbands",
                    ",".join(f"{float(value):g}" for value in _six(deadband, "deadband")),
                ]
    return command


class KinematicsSession:
    """Typed command boundary for an enabled arm session.

    ``safety_confirmed`` must be explicitly true at the call site. Starting a
    session can enable real motors; constructing the object cannot.
    """

    def __init__(
        self, repository: str | Path, control_mode: str, *,
        payload: str | Path | None = None, timing: dict | None = None,
        simulator: str | None = None, safety_confirmed: bool = False,
        startup_timeout: float = 60.0,
    ):
        if not safety_confirmed:
            raise PermissionError("real-arm session requires safety_confirmed=True")
        self.repository = repository_root(repository)
        self.command = kinematics_command(
            self.repository, control_mode, payload=payload, timing=timing,
            simulator=simulator,
        )
        self.process = subprocess.Popen(
            self.command, cwd=self.repository,
            env=witd_environment(Path(self.command[0]), self.repository),
            stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT, text=True, bufsize=1,
        )
        self._lines: queue.Queue[str | None] = queue.Queue()
        self._reader = threading.Thread(target=self._read_output, daemon=True)
        self._reader.start()
        self.startup_output = self._wait_ready(startup_timeout)

    def _read_output(self) -> None:
        assert self.process.stdout is not None
        for line in self.process.stdout:
            self._lines.put(line)
        self._lines.put(None)

    def _wait_ready(self, timeout: float) -> str:
        deadline = time.monotonic() + timeout
        output: list[str] = []
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("witd machine protocol did not become ready")
            try:
                line = self._lines.get(timeout=remaining)
            except queue.Empty as exc:
                raise TimeoutError("witd machine protocol timed out") from exc
            if line is None:
                raise RuntimeError("witd exited before READY:\n" + "".join(output[-30:]))
            if line.rstrip("\r\n") == READY:
                return "".join(output)
            output.append(line)

    def is_alive(self) -> bool:
        return self.process.poll() is None

    def execute_command(self, command: str, label: str = "command", phase: str | None = None) -> str:
        if not self.is_alive() or self.process.stdin is None:
            raise RuntimeError("witd session is not running")
        if "\n" in command or "\r" in command:
            raise ValueError("command must be one line")
        if phase:
            self.process.stdin.write(f"phase {phase}\n")
            self.process.stdin.flush()
            phase_output = self._wait_ready(15.0)
            if f"Phase set: {phase}" not in phase_output:
                raise RuntimeError(f"witd rejected phase {phase}")
        self.process.stdin.write(command + "\n")
        self.process.stdin.flush()
        output = self._wait_ready(180.0)
        lowered = output.lower()
        if "fault:" in lowered or "target rejected:" in lowered or "gripper target rejected:" in lowered:
            raise RuntimeError(f"{label} failed:\n{output[-1600:]}")
        return output

    def set_phase(self, label: str) -> None:
        self.execute_command("state", "phase", label)

    def move_joints(
        self, joints_rad, *, label: str = "move_j", phase: str = "move_j",
        velocity_limit_rad_s: float | None = None,
        acceleration_limit_rad_s2: float | None = None,
        tcp_velocity_limit_m_s: float | None = None,
    ) -> str:
        joints = [float(value) for value in joints_rad]
        if len(joints) != 6:
            raise ValueError("move_joints requires six joint values")
        values = " ".join(f"{value:.12f}" for value in joints)
        limits = (
            velocity_limit_rad_s,
            acceleration_limit_rad_s2,
            tcp_velocity_limit_m_s,
        )
        if all(value is None for value in limits):
            command = f"jr {values}"
        elif any(value is None for value in limits):
            raise ValueError("limited move requires velocity, acceleration and TCP limits")
        else:
            command = "jr-limited " + " ".join(
                f"{float(value):.6g}" for value in limits
            ) + " " + values
        return self.execute_command(command, label, phase)

    def set_gripper(self, position_rad: float, *, label: str = "gripper") -> str:
        return self.execute_command(f"g {float(position_rad):.12f}", label, "gripper")

    def home(self) -> str:
        return self.execute_command("home", "safe home", "safe_home")

    def read_joints(self) -> list[float]:
        output = self.execute_command("state", "state")
        rows = re.findall(r"当前 J1.*?\[°\]:\s*([^\r\n]+)", output)
        if rows:
            values = [float(value) for value in rows[-1].split()]
            if len(values) == 6:
                from math import radians
                return [radians(value) for value in values]
        matches = re.findall(r"J([1-6]):\s*([-+0-9.eE]+)\s*->", output)
        by_index = {int(index): float(value) for index, value in matches}
        if set(by_index) == set(range(1, 7)):
            return [by_index[index] for index in range(1, 7)]
        raise RuntimeError("witd state contained no six-axis joint vector")

    def close_until_contact(self, grip: str, minimum_travel_rad: float) -> str:
        output = self.execute_command(
            f"grasp {grip} {minimum_travel_rad:.12f}", "gripper contact-close", "gripper"
        )
        match = re.search(r"J7 grasp result: ([A-Z_]+)", output)
        if match is None or match.group(1) != "HELD":
            result = match.group(1) if match else "UNKNOWN"
            raise RuntimeError(f"gripper did not confirm contact: {result}")
        return output

    def abort(self) -> None:
        self.close(safe_home=True)

    def close(self, *, safe_home: bool = True) -> None:
        if not self.is_alive():
            return
        assert self.process.stdin is not None
        self.process.stdin.write(("q" if safe_home else "stop") + "\n")
        self.process.stdin.flush()
        try:
            self.process.wait(timeout=60 if safe_home else 10)
        except subprocess.TimeoutExpired:
            self.process.terminate()
            try:
                self.process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=5)

    def __enter__(self) -> "KinematicsSession":
        return self

    def __exit__(self, _type, _value, _traceback) -> None:
        self.close(safe_home=True)
