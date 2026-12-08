from __future__ import annotations

from typing import Any


def grasp_diagnostic_payload(
    *,
    start_position_rad: float | None,
    target_position_rad: float | None,
    measured_position_rad: float | None,
    velocity_rad_s: float | None,
    torque_nm: float | None,
    required_travel_rad: float | None,
    required_lag_rad: float | None,
    required_torque_nm: float | None,
    contact_since: float | None,
    now: float | None,
) -> dict[str, Any]:
    """Return the complete, JSON-safe J7 HELD decision snapshot."""

    measured = (
        None if measured_position_rad is None else float(measured_position_rad)
    )
    target = None if target_position_rad is None else float(target_position_rad)
    velocity = None if velocity_rad_s is None else abs(float(velocity_rad_s))
    torque = None if torque_nm is None else abs(float(torque_nm))
    travel = (
        None if start_position_rad is None or measured is None
        else float(start_position_rad - measured)
    )
    lag = (
        None if measured is None or target is None
        else float(measured - target)
    )
    dwell = (
        0.0 if contact_since is None or now is None
        else max(0.0, float(now - contact_since))
    )
    checks = {
        "travel": bool(
            travel is not None and required_travel_rad is not None
            and travel >= required_travel_rad
        ),
        "velocity": bool(velocity is not None and velocity <= 0.03),
        "torque": bool(
            torque is not None and required_torque_nm is not None
            and torque >= required_torque_nm
        ),
        "lag": bool(
            lag is not None and required_lag_rad is not None
            and lag >= required_lag_rad
        ),
        "dwell": bool(contact_since is not None and dwell >= 0.12),
    }
    labels = {
        "travel": "minimum_travel",
        "velocity": "low_velocity",
        "torque": "torque_rise",
        "lag": "target_lag",
        "dwell": "contact_dwell",
    }
    return {
        "grasp_target_position_rad": target,
        "grasp_measured_position_rad": measured,
        "grasp_velocity_rad_s": velocity,
        "grasp_torque_nm": torque,
        "grasp_closure_travel_rad": travel,
        "grasp_required_travel_rad": required_travel_rad,
        "grasp_target_lag_rad": lag,
        "grasp_required_lag_rad": required_lag_rad,
        "grasp_required_torque_nm": required_torque_nm,
        "grasp_contact_dwell_s": dwell,
        "grasp_required_dwell_s": 0.12,
        "grasp_held_criteria": checks,
        "grasp_unmet_criteria": [
            labels[key] for key, passed in checks.items() if not passed
        ],
    }
