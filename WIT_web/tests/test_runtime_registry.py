from backend.runtime_registry import RuntimeRegistry, configured_endpoints


class _FakeClient:
    def __init__(self):
        self.channel = ""
        self.connected = False
        self.backend = ""
        self.instance_id = ""
        self.motion_protocol = "dm_compatible"
        self.vendor_extension = ""
        self.private_object_access = False
        self.vendor_parameter_access = False
        self.listeners = []

    def add_listener(self, callback):
        self.listeners.append(callback)

    def connect(self, interface, channel, bitrate):
        del interface, bitrate
        self.channel = channel
        self.connected = True
        self.instance_id = "wit_arm" if channel.endswith("8765") else "dm_arm"
        self.backend = "wit" if channel.endswith("8765") else "dm"

    def disconnect(self):
        self.connected = False

    def motors(self):
        return []


def test_endpoint_configuration_defaults_to_one_local_arm():
    assert configured_endpoints("") == [
        ("wit_arm", "127.0.0.1:8765"),
    ]
    assert configured_endpoints("left=127.0.0.1:9001,right=127.0.0.1:9002") == [
        ("left", "127.0.0.1:9001"),
        ("right", "127.0.0.1:9002"),
    ]


def test_registry_disconnects_previous_runtime_when_switching():
    registry = RuntimeRegistry(client_factory=_FakeClient)
    registry.connect(channel="127.0.0.1:8765")
    registry.connect(channel="127.0.0.1:8766")

    runtimes = {item["runtime_name"]: item for item in registry.runtimes()}
    assert not runtimes["wit_arm"]["connected"]
    assert runtimes["runtime_2"]["connected"]
    assert registry.runtime_name == "runtime_2"
    assert registry.backend == "dm"

    registry.disconnect_all()
    assert not any(item["connected"] for item in registry.runtimes())
