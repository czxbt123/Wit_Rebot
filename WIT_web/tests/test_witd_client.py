import json
import socketserver
import threading
import time

from backend.witd_client import WitdClientController


def _motor(
    motor_id=4,
    *,
    enabled=False,
    mode="",
    position=0.1,
    joint_name=None,
    motor_model=None,
):
    return {
        "motor_id": motor_id,
        "feedback_id": 16 + motor_id,
        "online": True,
        "enabled_hint": enabled,
        "control_mode": mode,
        "target_position": position,
        "position": position,
        "velocity": 0.0,
        "torque": 0.0,
        "status_code": 1 if enabled else 0,
        "position_min": -1.571,
        "position_max": 1.571,
        **({"joint_name": joint_name} if joint_name else {}),
        **({"motor_model": motor_model} if motor_model else {}),
    }


class _RpcHandler(socketserver.StreamRequestHandler):
    def handle(self):
        self.server.connection_count += 1
        while line := self.rfile.readline():
            command = line.decode().strip()
            self.server.commands.append(command)
            if command == "HELLO":
                response = {"ok": True, "service": "witd", "protocol": "WIT_RPC/1", "product": "WIT_REBOT_HT_V1", **self.server.capabilities}
            elif command == "SNAPSHOT" and self.server.transient_snapshot_failures > 0:
                self.server.transient_snapshot_failures -= 1
                response = {"ok": False, "error": "can timed out from timeout object"}
            elif command == "SNAPSHOT" and self.server.delayed_snapshot_failures > 0:
                self.server.delayed_snapshot_failures -= 1
                time.sleep(self.server.snapshot_delay_s)
                response = {"ok": True, "state": "ready", "fault": "", "motors": [_motor()]}
            elif command.startswith("EXIT home"):
                response = {"ok": True, "state": "ready", "completed": True, "accepted": True, "motors": [_motor()]}
            elif command == "ZERO_ALL":
                time.sleep(self.server.zero_delay_s)
                response = {"ok": True, "state": "ready", "fault": "", "motors": [_motor()]}
            elif command == "HARDWARE_INFO":
                response = {
                    "ok": True,
                    "sdk_version": "4.6.0",
                    "motors": [{"motor_id": 4, "version": "4.14.1"}],
                }
            elif command.startswith("ARM_PATH START"):
                response = {
                    "ok": True,
                    "path": {"active": True, "result": "running", "error": ""},
                }
            elif command == "ARM_PATH STATUS":
                response = {
                    "ok": True,
                    "path": {"active": False, "result": "done", "error": ""},
                }
            elif command == "ARM_PATH STOP":
                response = {
                    "ok": True,
                    "path": {"active": False, "result": "stopped", "error": ""},
                }
            elif command.startswith("PREPARE"):
                response = {"ok": True, "motor": _motor(mode="pos_vel")}
            elif command.startswith("MOVE"):
                response = {"ok": True, "motor": _motor(enabled=True, mode="pos_vel", position=0.2)}
            elif command.startswith("LIMIT") or command.startswith("COMMAND"):
                response = {"ok": True, "motor": _motor()}
            else:
                response = {"ok": True, "state": "ready", "fault": "", "motors": [_motor()]}
            try:
                self.wfile.write((json.dumps(response) + "\n").encode())
            except (BrokenPipeError, ConnectionResetError):
                return


def _server():
    server = socketserver.ThreadingTCPServer(("127.0.0.1", 0), _RpcHandler)
    server.commands = []
    server.capabilities = {"backend": "high_torque", "features": ["arm_path", "hardware_info", "zero_all"]}
    server.connection_count = 0
    server.transient_snapshot_failures = 0
    server.delayed_snapshot_failures = 0
    server.snapshot_delay_s = 0.0
    server.zero_delay_s = 0.0
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    return server, thread


def test_web_controller_is_a_local_witd_client_only():
    controller = WitdClientController()
    adapters = controller.adapters()
    assert adapters == [{
        "interface": "witd",
        "channel": "127.0.0.1:8765",
        "description": "本机 C++ witd（唯一硬件所有者）",
        "recommended": True,
    }]


def test_client_preserves_web_controller_surface_over_rpc():
    server, thread = _server()
    controller = WitdClientController()
    try:
        controller.connect("witd", f"127.0.0.1:{server.server_address[1]}")
        assert controller.connected
        assert controller.motors()[0]["joint"]["joint_name"] == "joint4"
        controller.prepare_mode(4, "pos_vel")
        result = controller.move(4, "pos_vel", {"position": 0.2, "velocity_limit": 0.1})
        assert result["motor"]["position"] == 0.2
        assert any(command.startswith("MOVE 4 pos_vel") for command in server.commands)
        before_firmware = controller.motors()
        firmware = controller.rpc("HARDWARE_INFO")
        assert firmware["motors"] == [{"motor_id": 4, "version": "4.14.1"}]
        assert controller.motors() == before_firmware
        controller.move_arm([0, 0.1, 0.2, 0.3, 0.4, 0.5], mode="pos_vel", velocity_limit=0.7)
        assert "MOVE_ARM_POSVEL 0 0.1 0.2 0.3 0.4 0.5 0.7 0.7 0.7 0.7 0.7 0.7" in server.commands
        before_path = len(server.commands)
        path_result = controller.move_arm_path(
            [[0, 0.1, 0.2, 0.3, 0.4, 0.5], [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]],
            mode="pos_vel", velocity_limit=0.3, interval_s=0.02,
        )
        assert path_result["point_count"] == 2
        assert path_result["command_count"] == 1
        assert path_result["stream_interval_s"] == 0.005
        assert path_result["executor"] == "witd_native"
        path_commands = server.commands[before_path:]
        assert path_commands[0].startswith(
            "ARM_PATH START 0.02 0.3 2 0,0.1,0.2,0.3,0.4,0.5 "
        )
        assert path_commands[-1] == "ARM_PATH STATUS"
        controller.move_arm(
            [0, 0.1, 0.2, 0.3, 0.4, 0.5], mode="mit", velocity_limit=0.7,
            kp=[1, 2, 3, 4, 5, 6], kd=[0.1, 0.2, 0.3, 0.4, 0.5, 0.6],
        )
        assert any(command.startswith("MOVE_ARM_MIT 0 0.1 0.2 0.3 0.4 0.5 1 2 3 4 5 6") for command in server.commands)
        controller.hold_arm(0.2, mode="mit")
        assert "HOLD 0.2 mit" in server.commands
        controller.release_arm()
        controller.set_all_motor_zeros()
        assert "ZERO_ALL" in server.commands
        response = controller.safe_exit("home", 0.15)
        assert response["ok"]
        assert "EXIT home 0.15" in server.commands
    finally:
        controller.disconnect()
        server.shutdown()
        server.server_close()
        thread.join(timeout=1)


def test_client_refuses_remote_runtime_endpoint():
    controller = WitdClientController()
    try:
        controller.connect("witd", "192.168.1.10:8765")
    except ValueError as exc:
        assert "本机" in str(exc)
    else:
        raise AssertionError("remote hardware-owner endpoint must be rejected")


def test_direct_runtime_polling_uses_100_hz_control_lease():
    controller = WitdClientController()
    assert controller.telemetry_hz == 100.0


def test_protective_hold_error_is_actionable_in_chinese():
    try:
        WitdClientController._checked_response({
            "ok": False,
            "error": "protective hold is active; use EXIT home or EXIT disable",
        })
    except RuntimeError as exc:
        assert "保护持位" in str(exc)
        assert "失能" in str(exc)
        assert "使能并保持" in str(exc)
    else:
        raise AssertionError("protective hold must remain a rejected command")


def test_polling_tolerates_a_transient_can_timeout():
    server, thread = _server()
    controller = WitdClientController()
    messages = []
    controller.add_listener(messages.append)
    try:
        controller.connect("witd", f"127.0.0.1:{server.server_address[1]}")
        server.transient_snapshot_failures = 1
        deadline = time.monotonic() + 1.0
        while server.transient_snapshot_failures and time.monotonic() < deadline:
            time.sleep(0.01)
        time.sleep(0.20)
        assert controller.connected
        assert not any(message.get("type") == "error" for message in messages)
    finally:
        controller.disconnect()
        server.shutdown()
        server.server_close()
        thread.join(timeout=1)


def test_polling_keeps_control_connection_across_socket_timeout():
    server, thread = _server()
    controller = WitdClientController()
    messages = []
    controller.add_listener(messages.append)
    try:
        controller.connect("witd", f"127.0.0.1:{server.server_address[1]}")
        controller._socket.settimeout(0.03)
        server.snapshot_delay_s = 0.10
        server.delayed_snapshot_failures = 1
        deadline = time.monotonic() + 2.0
        while server.delayed_snapshot_failures and time.monotonic() < deadline:
            time.sleep(0.01)
        time.sleep(0.30)
        assert server.connection_count == 1
        assert controller.connected
        assert not any(message.get("connected") is False for message in messages)
        assert not any(message.get("type") == "error" for message in messages)
    finally:
        controller.disconnect()
        server.shutdown()
        server.server_close()
        thread.join(timeout=1)


def test_late_snapshot_is_drained_before_a_different_command():
    server, thread = _server()
    controller = WitdClientController()
    try:
        controller.connect("witd", f"127.0.0.1:{server.server_address[1]}")
        controller._stop.set()
        controller._poller.join(timeout=1)
        controller._socket.settimeout(0.03)
        server.snapshot_delay_s = 0.10
        server.delayed_snapshot_failures = 1
        try:
            controller.rpc("SNAPSHOT")
        except TimeoutError:
            pass
        else:
            raise AssertionError("the delayed snapshot should exceed the short timeout")
        controller._socket.settimeout(0.50)
        response = controller.rpc("HARDWARE_INFO")
        assert response["ok"] is True
        assert server.connection_count == 1
        assert server.commands[-2:] == ["SNAPSHOT", "HARDWARE_INFO"]
    finally:
        controller.disconnect()
        server.shutdown()
        server.server_close()
        thread.join(timeout=1)


def test_zero_uses_a_maintenance_timeout_without_poisoning_the_reader():
    server, thread = _server()
    controller = WitdClientController()
    try:
        controller.connect("witd", f"127.0.0.1:{server.server_address[1]}")
        # Stop background polling so this test isolates the serialized RPC.
        controller._stop.set()
        controller._poller.join(timeout=1)
        controller._socket.settimeout(0.05)
        server.zero_delay_s = 0.10
        motors = controller.set_all_motor_zeros()
        assert motors
        assert controller._socket.gettimeout() == 0.05
    finally:
        controller.disconnect()
        server.shutdown()
        server.server_close()
        thread.join(timeout=1)


def test_runtime_product_metadata_overrides_default_dm_profile():
    controller = WitdClientController()
    motor = controller._normalise_motor(
        _motor(joint_name="panthera_joint4", motor_model="5047_36")
    )
    assert motor["joint"]["joint_name"] == "panthera_joint4"
    assert motor["joint"]["name"] == "panthera_joint4"
    assert motor["joint"]["model"] == "5047_36"


def test_client_validates_exit_policy_before_rpc():
    controller = WitdClientController()
    try:
        controller.safe_exit("unknown")
    except ValueError as exc:
        assert "home" in str(exc)
    else:
        raise AssertionError("unknown exit policy must be rejected")


def test_legacy_runtime_is_not_sent_unsupported_commands():
    import pytest
    server, thread = _server()
    controller = WitdClientController()
    try:
        endpoint = "127.0.0.1:%d" % server.server_address[1]
        for hello in (
            {"backend": "dm"}, {"backend": "high_torque", "read_only": True},
            {"backend": "mujoco", "motion_protocol": "wit_simulator_motor_bridge", "product": "DM_REBOT_V1"},
            {"backend": "high_torque", "product": None},
        ):
            server.capabilities = hello
            with pytest.raises(RuntimeError):
                controller.connect(channel=endpoint)
            assert not controller.connected
        server.capabilities = {"backend": "high_torque"}
        controller.connect(channel=endpoint)
        for method in ("ZERO_ALL", "ARM_PATH", "HARDWARE_INFO"):
            with pytest.raises(RuntimeError, match=method):
                controller.rpc(method)
            assert method not in server.commands
    finally:
        controller.disconnect()
        server.shutdown()
        server.server_close()
        thread.join(timeout=1)


def test_home_checks_completion_before_reporting_success(monkeypatch):
    import pytest
    client = WitdClientController()
    response = {"ok": True, "completed": True, "accepted": True, "state": "ready", "motors": []}

    def request(command, timeout):
        assert command == "EXIT home 0.2" and timeout > 10
        return response

    monkeypatch.setattr(client, "_rpc_with_timeout", request)
    for key, value in (("completed", False), ("accepted", False), ("state", "protective_hold")):
        original = response[key]
        response[key] = value
        with pytest.raises(RuntimeError, match="回零未通过"):
            client.safe_exit("home", 0.2)
        response[key] = original


def test_invalid_endpoint_never_defaults_to_real_arm():
    import pytest
    for invalid in ("", "can0", "127.0.0.1", "127.0.0.1:0", "localhost:65536"):
        with pytest.raises(ValueError):
            WitdClientController._endpoint(invalid)
