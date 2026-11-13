import math

import pytest

from wit_core.protocol.wit_compatible import (
    Limits,
    decode_feedback,
    decode_sdo_response,
    wit_usb2can_tx_frame,
    encode_mit,
    encode_pos_vel,
    extract_wit_usb2can_rx_frames,
    rad_to_rev,
    register_read_payload,
    rev_to_rad,
    sdo_download_request,
    sdo_upload_request,
)


def test_command_layouts_match_captured_wit_compatible_frames():
    assert register_read_payload(7, 21) == bytes.fromhex("0700331500000000")
    assert len(encode_pos_vel(-0.2, 0.5)) == 8


def test_mit_and_feedback_are_bounded():
    limits = Limits(12.5, 30.0, 10.0)
    payload = encode_mit(100, -100, 900, 12, 50, limits)
    assert len(payload) == 8
    decoded = decode_feedback(
        bytes([0x17, payload[0], payload[1], payload[2], payload[3], payload[7], 35, 33]),
        limits,
    )
    assert -limits.pmax <= decoded["position"] <= limits.pmax
    assert math.isfinite(decoded["velocity"])


def test_wit_usb2can_serial_frame_layout():
    frame = wit_usb2can_tx_frame(0x607, bytes.fromhex("4060600000000000"))
    assert len(frame) == 30
    assert frame[:4] == bytes.fromhex("55AA1E03")
    assert frame[13:17] == bytes.fromhex("07060000")
    assert frame[18] == 8
    assert frame[21:29] == bytes.fromhex("4060600000000000")


def test_receive_parser_keeps_incomplete_tail():
    packet = (
        bytes([0xAA, 0x11, 0x08, 0x87, 0x02, 0, 0])
        + bytes.fromhex("0000803F00000040")
        + bytes([0x55])
    )
    buffer = bytearray(b"noise" + packet + packet[:5])
    frames = extract_wit_usb2can_rx_frames(buffer)
    assert len(frames) == 1
    assert frames[0].arbitration_id == 0x287
    assert frames[0].data == bytes.fromhex("0000803F00000040")
    assert buffer == bytearray(packet[:5])


def test_sdo_helpers_and_unit_conversion():
    assert sdo_upload_request(0x6064, 0) == bytes.fromhex("4064600000000000")
    assert sdo_download_request(0x6060, 0, 1, "i8") == bytes.fromhex(
        "2F60600001000000"
    )
    index, subindex, raw, abort = decode_sdo_response(
        bytes.fromhex("436460000000803F")
    )
    assert (index, subindex, abort) == (0x6064, 0, None)
    assert raw == bytes.fromhex("0000803F")
    assert rev_to_rad(rad_to_rev(1.234)) == pytest.approx(1.234)
