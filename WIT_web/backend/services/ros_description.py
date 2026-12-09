"""Recognize the local Panthera runtime without accepting mock hardware."""

import math
from xml.etree import ElementTree


RUNTIME_PLUGIN = "wit_runtime_ros2_control/RuntimeSystem"
ROBOT_NAMES = {"panthera_ht_ros_description", "wit_rebot_ht_description"}


def parse_robot_description(xml, joint_names):
    robot = ElementTree.fromstring(xml)
    if robot.tag != "robot" or robot.get("name") not in ROBOT_NAMES:
        raise ValueError("运行中的 ROS 模型不是 Panthera-HT")

    limits = {}
    for name in joint_names:
        element = robot.find(f"./joint[@name='{name}']/limit")
        if element is None or element.get("lower") is None or element.get("upper") is None:
            raise ValueError(f"URDF 缺少 {name} 位置限位")
        lower, upper = float(element.get("lower")), float(element.get("upper"))
        if not (math.isfinite(lower) and math.isfinite(upper) and lower <= upper):
            raise ValueError(f"URDF 中 {name} 的位置限位无效")
        limits[name] = (lower, upper)

    components = [
        control for control in robot.findall("./ros2_control")
        if control.findtext("hardware/plugin", "").strip() == RUNTIME_PLUGIN
    ]
    if not components:
        return limits, None, None
    if len(components) != 1:
        raise ValueError("ROS 模型必须只声明一个 witd 真机组件")
    control = components[0]
    name = control.get("name", "").strip()
    host = control.findtext("hardware/param[@name='host']", "127.0.0.1").strip()
    port = control.findtext("hardware/param[@name='port']", "8765").strip()
    if not name or host not in {"127.0.0.1", "localhost"} or not port.isdecimal() or not 1 <= int(port) <= 65535:
        raise ValueError("ROS 真机组件缺少名称或有效的本机 witd 地址")
    return limits, name, f"{host}:{port}"


def find_runtime_component(components, name):
    if name is None:
        return None
    return next(
        (component for component in components
         if component.name == name and component.class_type == RUNTIME_PLUGIN),
        None,
    )
