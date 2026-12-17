"""Build test-only checks from the selected YAML, independent of the production generator."""

import math
from pathlib import Path
import sys

import yaml


def checks(robot, calibration, deployment, gravity, mit, posvel):
    def check(field, value):
        if isinstance(value, list):
            values = ", ".join(number(v) for v in value)
            expected = f"std::vector<double>({{{values}}})"
        elif isinstance(value, bool):
            expected = str(value).lower()
        else:
            expected = number(value)
        return f"  assert({field} == {expected});"

    def number(value):
        value = float(value)
        if not math.isfinite(value):
            raise ValueError("profile test inputs must be finite")
        return repr(value)

    for joint in robot["joints"]:
        index = int(joint["motor_id"]) - 1
        entry = f"profiles.at({index})"
        zero = calibration["joints"][joint["joint_name"]]
        yield check(f"{entry}.motor_id", index + 1)
        yield check(f"{entry}.direction", zero["direction"])
        yield check(f"{entry}.zero_offset_rad", zero["zero_offset_rad"])
        yield check(f"{entry}.safety_limits.command_velocity_max_rad_s", joint["velocity_max"])

    for field in ("commissioning_rate_hz", "control_rate_hz", "baud", "feedback_timeout_ms"):
        yield check(f"deployment.{field}", deployment["runtime"][field])
    yield check("gravity.kp", gravity["kp"])
    yield check("gravity.kd", gravity["kd"])
    yield check("gravity.target_scales", gravity["tau_scale"])
    yield check("gravity.torque_limits", gravity["torque_limit_nm"])
    yield check("gravity.preload_target_scales", gravity.get("preload_full_gravity", False))
    yield check("gravity.j4_auto_lock", gravity["j4_auto_lock"])
    for field in (
        "kp", "kd", "tau_scale", "negative_direction_bias_nm", "positive_direction_bias_nm",
        "hold_integral_ki_nm_per_rad_s", "hold_integral_limit_nm", "positive_breakaway_peak_nm",
        "positive_breakaway_error_threshold_rad", "positive_breakaway_velocity_threshold_rad_s",
        "positive_breakaway_ramp_s", "positive_breakaway_max_duration_s",
    ):
        yield check(f"mit.{field}", mit[field])
    for field in ("position_bias_rad", "fade_start_abs_position_rad", "fade_full_abs_position_rad"):
        yield check(f"posvel.{field}", posvel[field])


def main(destination, *profiles):
    inputs = [yaml.safe_load(path.read_text(encoding="utf-8")) for path in profiles]
    result = [
        "// Test-only reference values from the active YAML files.",
        "inline void checkActiveProfile() {",
        "  using namespace wit::runtime;",
        "  const auto& profiles = witAllJointProfiles();",
        "  const auto deployment = witDeploymentProfile();",
        "  const auto gravity = witGravityControllerConfig();",
        "  const auto& mit = witMitTrajectoryProfile();",
        "  const auto& posvel = witPosVelCompensationProfile();",
        *checks(*inputs),
        "}",
    ]
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_text("\n".join(result) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main(*map(Path, sys.argv[1:]))
