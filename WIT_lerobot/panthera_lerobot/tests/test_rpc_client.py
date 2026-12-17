from __future__ import annotations

import json
import socketserver
import threading
from collections.abc import Callable
from contextlib import contextmanager

import pytest

from wit_panthera_lerobot.rpc_client import (
    WitRpcClient,
    WitRpcConnectionError,
    WitRpcRejectedError,
)


class Handler(socketserver.StreamRequestHandler):
    def handle(self):
        while line := self.rfile.readline():
            command = line.decode().rstrip("\r\n")
            self.server.commands.append(command)  # type: ignore[attr-defined]
            response = self.server.responder(command)  # type: ignore[attr-defined]
            self.wfile.write(json.dumps(response).encode() + b"\n")


@contextmanager
def rpc_server(responder: Callable[[str], dict]):
    server = socketserver.ThreadingTCPServer(("127.0.0.1", 0), Handler)
    server.daemon_threads = True
    server.commands = []
    server.responder = responder
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        yield server
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)


def hello(command: str):
    if command == "HELLO":
        return {
            "ok": True,
            "service": "witd",
            "protocol": "WIT_RPC/1",
            "instance_id": "panthera_follower",
            "features": ["follow_mit_v2"],
        }
    return {"ok": True}


def test_handshake_and_exact_mit_follow_wire_format():
    with rpc_server(hello) as server:
        client = WitRpcClient(
            "127.0.0.1",
            server.server_address[1],
            expected_instance_id="panthera_follower",
        )
        client.connect()
        client.hold(0.2, mode="mit")
        client.follow_mit(
            [0, 1, 2, 3, 4, 5, 0.25],
            [0.1] * 7,
            [10] * 7,
            [1] * 7,
        )
        client.close()

        assert server.commands == [
            "HELLO",
            "HOLD 0.2 mit",
            "FOLLOW_MIT 0 1 2 3 4 5 0.25 "
            "0.10000000000000001 0.10000000000000001 0.10000000000000001 "
            "0.10000000000000001 0.10000000000000001 0.10000000000000001 "
            "0.10000000000000001 10 10 10 10 10 10 10 1 1 1 1 1 1 1",
        ]


def test_wrong_instance_is_rejected_and_socket_closed():
    with rpc_server(hello) as server:
        client = WitRpcClient(
            "127.0.0.1", server.server_address[1], expected_instance_id="panthera_leader"
        )
        with pytest.raises(WitRpcConnectionError, match="expected witd instance"):
            client.connect()
        assert not client.is_connected


def test_required_feature_rejects_an_old_runtime_before_control():
    def old_hello(command: str):
        response = hello(command)
        if command == "HELLO":
            response = dict(response)
            response["features"] = []
        return response

    with rpc_server(old_hello) as server:
        client = WitRpcClient("127.0.0.1", server.server_address[1])
        client.connect()
        with pytest.raises(WitRpcConnectionError, match="follow_mit_v2"):
            client.require_feature("follow_mit_v2")
        assert server.commands == ["HELLO"]
        client.close()


def test_server_rejection_is_not_misreported_as_transport_failure():
    def reject(command: str):
        if command == "HELLO":
            return hello(command)
        return {"ok": False, "error": "control lease is owned"}

    with rpc_server(reject) as server:
        client = WitRpcClient("127.0.0.1", server.server_address[1])
        client.connect()
        with pytest.raises(WitRpcRejectedError, match="control lease"):
            client.hold(0.2)
        assert client.is_connected
        client.close()


def test_nonfinite_or_nonpositive_motion_values_are_rejected_locally():
    client = WitRpcClient("127.0.0.1", 8765)
    with pytest.raises(ValueError, match="finite"):
        client.move_arm_posvel([0, 0, 0, 0, 0, float("nan")], [0.5] * 6)
    with pytest.raises(ValueError, match="positive"):
        client.move_posvel(7, 0.2, 0.0)
    with pytest.raises(ValueError, match="J1..J7"):
        client.move_posvel(8, 0.2, 0.5)
    with pytest.raises(ValueError, match="non-negative"):
        client.move_arm_mit([0] * 6, [-1] * 6, [1] * 6)
    with pytest.raises(ValueError, match="finite"):
        client.move_mit(7, float("nan"), 15, 0.2)
    with pytest.raises(ValueError, match="finite"):
        client.follow_mit([0] * 7, [0, 0, 0, 0, 0, 0, float("nan")], [1] * 7, [1] * 7)
