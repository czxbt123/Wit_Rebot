import json

import pytest

from wit_isaac_sim.protocol import (
    JointCommand,
    StateRequest,
    StateResponse,
    decode_packet,
    encode_packet,
)


def test_joint_command_round_trip() -> None:
    command = JointCommand(7, (0, 1, 2, 3, 4, 5), 0.02, source="test")
    decoded = decode_packet(encode_packet(command))
    assert isinstance(decoded, JointCommand)
    assert decoded.sequence == command.sequence
    assert decoded.joint_positions == command.joint_positions
    assert decoded.gripper_position == command.gripper_position
    assert decoded.source == command.source


def test_legacy_command_is_supported() -> None:
    raw = json.dumps({"sequence": 1, "joint_positions": [0] * 6}).encode()
    command = decode_packet(raw)
    assert isinstance(command, JointCommand)
    assert command.source == "legacy"


def test_feedback_request_alias_is_supported() -> None:
    packet = decode_packet(b'{"type":"feedback_request"}')
    assert packet == StateRequest("legacy")


def test_invalid_joint_count_is_rejected() -> None:
    with pytest.raises(ValueError):
        JointCommand(0, (0, 1))


def test_measured_state_round_trip() -> None:
    state = StateResponse(
        request_id="sample",
        joint_positions=(0, 1, 2, 3, 4, 5),
        joint_velocities=(5, 4, 3, 2, 1, 0),
        gripper_position=0.02,
        simulation_time=1.25,
        last_command_sequence=17,
    )
    assert decode_packet(encode_packet(state)) == state
