from types import SimpleNamespace

import pytest

from backend.services.ros_description import (
    RUNTIME_PLUGIN,
    find_runtime_component,
    parse_robot_description,
)


JOINTS = [*(f"joint{i}" for i in range(1, 7)), "L_finger_joint"]


def description(model, component, plugin, host="127.0.0.1"):
    limits = "".join(f'<joint name="{name}"><limit lower="0" upper="1"/></joint>' for name in JOINTS)
    return f"""<robot name="{model}">{limits}
      <ros2_control name="{component}" type="system"><hardware>
        <plugin>{plugin}</plugin><param name="host">{host}</param><param name="port">8765</param>
      </hardware></ros2_control></robot>"""


@pytest.mark.parametrize(("model", "component"), [
    ("panthera_ht_ros_description", "PantheraRuntimeSystem"),
    ("wit_rebot_ht_description", "WitRebotHTRuntimeSystem"),
])
def test_runtime_uses_the_component_declared_by_the_ros_model(model, component):
    limits, name, endpoint = parse_robot_description(description(model, component, RUNTIME_PLUGIN), JOINTS)
    assert limits == {joint: (0, 1) for joint in JOINTS}
    assert name == component
    assert endpoint == "127.0.0.1:8765"
    runtime = SimpleNamespace(name=component, class_type=RUNTIME_PLUGIN)
    mock = SimpleNamespace(name=component, class_type="mock_components/GenericSystem")
    assert find_runtime_component([mock, runtime], name) is runtime
    assert find_runtime_component([mock], name) is None


def test_mock_retains_joint_limits_but_never_counts_as_runtime():
    xml = description("panthera_ht_ros_description", "FakeSystem", "mock_components/GenericSystem")
    limits, name, endpoint = parse_robot_description(xml, JOINTS)
    assert list(limits) == JOINTS
    assert (name, endpoint) == (None, None)
    assert find_runtime_component([SimpleNamespace(name="FakeSystem")], name) is None


def test_runtime_rejects_nonlocal_endpoint():
    xml = description("wit_rebot_ht_description", "WitRebotHTRuntimeSystem", RUNTIME_PLUGIN, "192.0.2.4")
    with pytest.raises(ValueError, match="本机 witd"):
        parse_robot_description(xml, JOINTS)


