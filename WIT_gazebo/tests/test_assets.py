from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


ROOT = Path(__file__).parents[1]
PACKAGE = ROOT / "ros2_ws/src/wit_gazebo"


def test_ros_package_and_world_are_well_formed():
    package = ET.parse(PACKAGE / "package.xml").getroot()
    assert package.findtext("name") == "wit_gazebo"
    world = ET.parse(PACKAGE / "worlds/empty.sdf").getroot()
    assert world.tag == "sdf"
    assert world.find(".//light[@name='sun']") is not None
    assert world.find(".//model[@name='ground_plane']") is not None
    assert world.find(".//model[@name='task_table']") is not None
    assert world.find(".//model[@name='wit_brand_wall']") is None
    assert world.find(".//model[@name='task_table']//visual[@name='table_logo']") is not None
    assert world.find(".//model[@name='banana']") is None
    assert world.find(".//visual[@name='map_zone_left']") is not None
    assert world.find(".//visual[@name='map_zone_middle']") is not None
    assert world.find(".//visual[@name='map_zone_right']") is not None
    assert all(
        not (uri.text or "").startswith("model://") for uri in world.findall(".//uri")
    )


def test_controller_names_and_interfaces():
    data = yaml.safe_load((PACKAGE / "config/controllers.yaml").read_text())
    params = data["/gazebo_backend/controller_manager"]["ros__parameters"]
    assert params["sim_motor_controller"]["type"].startswith("position_controllers/")
    assert data["/gazebo_backend/sim_motor_controller"]["ros__parameters"]["joints"] == [
        f"joint{i}" for i in range(1, 7)
    ]


def test_gazebo_backend_is_namespaced_away_from_moveit_topics():
    xacro = (PACKAGE / "urdf/wit_gazebo.urdf.xacro").read_text()
    launch = (PACKAGE / "launch/simulation.launch.py").read_text()
    bridge = (PACKAGE / "wit_gazebo/motor_bridge_node.py").read_text()
    assert "<namespace>/gazebo_backend</namespace>" in xacro
    assert 'namespace="gazebo_backend"' in launch
    assert '"/gazebo_backend/controller_manager"' in launch
    assert '"/gazebo_backend/joint_states"' in bridge
    assert "wait_and_exec" in launch


def test_gazebo_imports_the_canonical_panthera_ht_model():
    xacro = (PACKAGE / "urdf/wit_gazebo.urdf.xacro").read_text()
    launch = (PACKAGE / "launch/simulation.launch.py").read_text()
    assert "$(find wit_description_ros)/urdf/Wit_Rebot_HT.xacro" in xacro
    assert '"wit_rebot_ht"' in launch
    assert '"/gazebo_backend/robot_description"' in launch


def test_brand_elements_are_visual_only():
    world = ET.parse(PACKAGE / "worlds/empty.sdf").getroot()
    table = world.find(".//model[@name='task_table']")
    assert table is not None
    logo = table.find(".//visual[@name='table_logo']")
    assert logo is not None and logo.find("collision") is None


def test_vendor_source_and_license_are_kept():
    assert "de885c522dc74484e9084290345842fe1650963b" in (ROOT / "vendor/HighTorque/SOURCE.md").read_text()
    assert "MIT License" in (ROOT / "vendor/HighTorque/LICENSE").read_text()
