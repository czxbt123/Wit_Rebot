from backend.runtime_registry import RuntimeRegistry, configured_endpoints
from backend.witd_client import backend_display_name


class _FakeClient:
    def __init__(self):
        self.channel = ""
        self.connected = False
        self.backend = ""
        self.instance_id = ""
        self.motion_protocol = "dm_compatible"
        self.vendor_extension = ""
        self.vendor_parameter_access = False
        self.listeners = []

    def add_listener(self, callback):
        self.listeners.append(callback)

    def connect(self, interface, channel, bitrate):
        del interface, bitrate
        self.channel = channel
        self.connected = True
        self.instance_id = "panthera_ht"
        self.backend = "high_torque"

    def disconnect(self):
        self.connected = False

    def motors(self):
        return []


def test_endpoint_configuration_defaults_to_one_local_arm():
    assert configured_endpoints("") == [
        ("panthera_ht", "127.0.0.1:8765"),
    ]
    assert configured_endpoints("left=127.0.0.1:9001,right=127.0.0.1:9002") == [
        ("left", "127.0.0.1:9001"),
        ("right", "127.0.0.1:9002"),
    ]


def test_high_torque_backend_has_product_label():
    assert backend_display_name("high_torque") == "高擎 Panthera-HT"
    assert backend_display_name("custom_backend") == "custom_backend"


def test_registry_disconnects_previous_runtime_when_switching():
    registry = RuntimeRegistry(client_factory=_FakeClient)
    registry.connect(channel="127.0.0.1:8765")
    registry.connect(channel="127.0.0.1:8766")

    runtimes = {item["runtime_name"]: item for item in registry.runtimes()}
    assert not runtimes["panthera_ht"]["connected"]
    assert runtimes["runtime_2"]["connected"]
    assert registry.runtime_name == "runtime_2"
    assert registry.backend == "high_torque"

    registry.disconnect_all()
    assert not any(item["connected"] for item in registry.runtimes())
