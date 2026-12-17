from __future__ import annotations

import pytest

from wit_panthera_lerobot.common import (
    ACTION_KEYS,
    BridgeDataError,
    action_positions,
    clip_follower_targets,
    map_leader_positions,
    positions_from_snapshot,
    positions_to_action,
)


def snapshot(*, stale_motor: int | None = None, offline_motor: int | None = None):
    return {
        "ok": True,
        "motors": [
            {
                "motor_id": motor_id,
                "online": motor_id != offline_motor,
                "position": float(motor_id) / 10,
                "feedback_age_ms": 101.0 if motor_id == stale_motor else 2.0,
            }
            for motor_id in range(1, 8)
        ],
    }


def test_snapshot_requires_all_fresh_online_motors():
    assert positions_from_snapshot(snapshot(), 100.0) == pytest.approx(tuple(i / 10 for i in range(1, 8)))
    with pytest.raises(BridgeDataError, match="stale"):
        positions_from_snapshot(snapshot(stale_motor=4), 100.0)
    with pytest.raises(BridgeDataError, match="unavailable"):
        positions_from_snapshot(snapshot(offline_motor=7), 100.0)


def test_pair_mapping_applies_direction_offset_and_absolute_limits():
    mapped = map_leader_positions(
        [1, 2, 3, 4, 5, 6, 7],
        [1, -1, 1, -1, 1, -1, 1],
        [0, 0.5, 0, 0, 0, 0, 0],
        [-2] * 7,
        [2] * 7,
    )
    assert mapped == pytest.approx((1, -1.5, 2, -2, 2, -2, 2))


def test_follower_clips_absolute_and_relative_targets():
    clipped = clip_follower_targets(
        [10, -10, 0.2, 0.2, 0.2, 0.2, 0.2],
        [0] * 7,
        [-1] * 7,
        [1] * 7,
        [0.03] * 7,
    )
    assert clipped == pytest.approx((0.03, -0.03, 0.03, 0.03, 0.03, 0.03, 0.03))


def test_action_schema_round_trip_and_missing_field_rejected():
    action = positions_to_action(range(7))
    assert tuple(action) == ACTION_KEYS
    assert action_positions(action) == pytest.approx(tuple(range(7)))
    action.pop(ACTION_KEYS[-1])
    with pytest.raises(BridgeDataError, match="missing fields"):
        action_positions(action)
