from __future__ import annotations

from importlib.machinery import SourceFileLoader
from pathlib import Path
from xml.etree import ElementTree as ET


REPOSITORY_ROOT = Path(__file__).resolve().parents[2]


def test_moveit_configuration_stays_in_ros2_not_camera_or_vision() -> None:
    moveit_config = REPOSITORY_ROOT / (
        "WIT_ros2/workspaces/panthera_ht_rebot_v1/src/panthera_moveit_config"
    )
    assert (moveit_config / "config/panthera_ht_ros_description.srdf").is_file()
    assert (moveit_config / "config/kinematics.yaml").is_file()

    vision_root = REPOSITORY_ROOT / "WIT_vision"
    forbidden = [
        path for path in vision_root.rglob("*")
        if path.name.endswith("_moveit_config") or path.suffix == ".srdf"
    ]
    assert not forbidden


def test_both_moveit_products_reuse_canonical_pinocchio_solver() -> None:
    configs = (
        REPOSITORY_ROOT / (
            "WIT_ros2/workspaces/panthera_ht_rebot_v1/src/"
            "panthera_moveit_config/config/kinematics.yaml"
        ),
        REPOSITORY_ROOT / (
            "WIT_ros2/workspaces/dm_rebot_v1/src/"
            "rebotarm_moveit_config/config/kinematics.yaml"
        ),
    )
    for config in configs:
        source = config.read_text(encoding="utf-8")
        assert (
            "wit_pinocchio_moveit_plugin/WitPinocchioKinematicsPlugin"
            in source
        )
        assert "KDLKinematicsPlugin" not in source

    dm_srdf = ET.parse(
        REPOSITORY_ROOT
        / "WIT_ros2/workspaces/dm_rebot_v1/src/"
        / "rebotarm_moveit_config/config/rebotarm.srdf"
    ).getroot()
    dm_chain = dm_srdf.find("./group[@name='arm']/chain")
    assert dm_chain is not None
    assert dm_chain.get("tip_link") == "tcp_link"


def test_moveit_launches_use_the_humble_shutdown_compatibility_wrapper() -> None:
    launches = (
        REPOSITORY_ROOT
        / "WIT_ros2/workspaces/panthera_ht_rebot_v1/src/"
        / "panthera_moveit_config/launch/demo.launch.py",
        REPOSITORY_ROOT
        / "WIT_ros2/workspaces/panthera_ht_rebot_v1/src/"
        / "panthera_moveit_config/launch/witd_moveit.launch.py",
        REPOSITORY_ROOT
        / "WIT_ros2/workspaces/dm_rebot_v1/src/"
        / "rebotarm_moveit_config/launch/demo.launch.py",
        REPOSITORY_ROOT
        / "WIT_ros2/workspaces/dm_rebot_v1/src/"
        / "rebotarm_moveit_config/launch/witd_moveit.launch.py",
    )
    for launch in launches:
        source = launch.read_text(encoding="utf-8")
        assert 'package="wit_moveit_humble_compat"' in source
        assert 'executable="move_group_humble_safe"' in source

    supervisor = (
        REPOSITORY_ROOT
        / "WIT_ros2/workspaces/common/src/wit_moveit_humble_compat/"
        / "scripts/move_group_humble_safe"
    ).read_text(encoding="utf-8")
    assert "start_new_session=True" in supervisor
    assert "os.killpg(child.pid, signal.SIGKILL)" in supervisor


def test_ros_gravity_entry_defaults_to_the_interactive_mode_menu() -> None:
    launch = (
        REPOSITORY_ROOT
        / "WIT_ros2/workspaces/common/src/wit_runtime_ros2_control/"
        / "launch/gravity.launch.py"
    ).read_text(encoding="utf-8")
    script = (
        REPOSITORY_ROOT / "WIT_ros2/scripts/panthera_ht.sh"
    ).read_text(encoding="utf-8")

    assert '"mode", default_value="menu"' in launch
    assert 'local gravity_mode="${2:-menu}"' in script


def test_interactive_ros_entries_bind_prompts_directly_to_the_terminal() -> None:
    launch_root = (
        REPOSITORY_ROOT
        / "WIT_ros2/workspaces/common/src/wit_runtime_ros2_control/launch"
    )
    for name in ("gravity.launch.py", "kinematics.launch.py"):
        source = (launch_root / name).read_text(encoding="utf-8")
        assert "terminal = os.ctermid()" in source
        assert "2>&1; exec" in source
        assert "emulate_tty=True" not in source


def test_high_torque_obj_assets_have_one_canonical_source() -> None:
    canonical = REPOSITORY_ROOT / "WIT_description/meshes/panthera_ht_rebot_v1"
    visual = {path.name for path in (canonical / "visual").glob("*.obj")}
    collision = {path.name for path in (canonical / "collision").glob("*.obj")}

    assert len(visual) == 18
    assert len(collision) == 10
    assert not (REPOSITORY_ROOT / "WIT_mujoco/models/panthera_ht_rebot_v1/meshes").exists()
    assert not (
        REPOSITORY_ROOT
        / "WIT_ros2/workspaces/panthera_ht_rebot_v1/src/panthera_ht_description"
    ).exists()

    source_stl = {path.name for path in (canonical / "source_stl").glob("*.STL")}
    assert source_stl == {
        "L_finger.STL",
        "R_finger.STL",
        "base_link.STL",
        "gripper_center.STL",
        "link1.STL",
        "link2.STL",
        "link3.STL",
        "link4.STL",
        "link5.STL",
        "link6.STL",
        "link6_ttb.STL",
    }

    scene = ET.parse(
        REPOSITORY_ROOT / "WIT_mujoco/models/panthera_ht_rebot_v1/scene.xml"
    ).getroot()
    referenced = {
        Path(mesh.get("file", "")).name for mesh in scene.findall(".//mesh[@file]")
    }
    assert referenced == visual | collision


def test_ros_description_references_common_canonical_mesh_package() -> None:
    description = REPOSITORY_ROOT / "WIT_description/urdf/ReBot_Arm_Panthera_HT.xacro"
    assert description.is_file()
    urdf_sources = description.read_text(encoding="utf-8")
    assert "package://panthera_ht_description/meshes/" not in urdf_sources
    assert "package://wit_description_ros/meshes/panthera_ht_rebot_v1/source_stl/" in urdf_sources

    moveit_config = REPOSITORY_ROOT / (
        "WIT_ros2/workspaces/panthera_ht_rebot_v1/src/panthera_moveit_config"
    )
    moveit_sources = "\n".join(
        path.read_text(encoding="utf-8")
        for path in (moveit_config / "config").glob("*.xacro")
    )
    assert "$(find panthera_ht_description)" not in moveit_sources
    assert "$(find wit_description_ros)/urdf/ReBot_Arm_Panthera_HT.xacro" in moveit_sources

    manifest = (moveit_config / "package.xml").read_text(encoding="utf-8")
    assert "<exec_depend>panthera_ht_description</exec_depend>" not in manifest
    assert "<exec_depend>wit_description_ros</exec_depend>" in manifest

    visual_compat = (
        REPOSITORY_ROOT
        / "WIT_ros2/workspaces/panthera_ht_rebot_v1/src/panthera_moveit_config/launch/panthera_visual_compat.py"
    ).read_text(encoding="utf-8")
    assert "package://panthera_ht_description/meshes/" not in visual_compat
    assert "package://wit_description_ros/meshes/panthera_ht_rebot_v1/visual/" in visual_compat


def test_panthera_physical_links_keep_collision_geometry_and_tcp_is_a_frame() -> None:
    """MoveIt owns planning, but its geometry must come from the canonical model."""
    description = REPOSITORY_ROOT / "WIT_description/urdf/ReBot_Arm_Panthera_HT.xacro"
    root = ET.parse(description).getroot()
    links = {link.get("name"): link for link in root.findall("link")}

    physical_links = {
        "base_link",
        "link1",
        "link2",
        "link3",
        "link4",
        "link5",
        "link6",
        "L_finger",
        "R_finger",
        "gripper_center",
    }
    for name in physical_links:
        link = links[name]
        collision_macros = [
            child for child in link
            if child.tag.rsplit("}", 1)[-1] == "panthera_collision"
        ]
        assert collision_macros, f"{name} lost its canonical collision geometry"

    # tool_link/tcp_link are coordinate frames, not duplicate physical bodies.
    assert not list(links["tool_link"])
    assert not list(links["tcp_link"])
    joints = {joint.get("name"): joint for joint in root.findall("joint")}
    assert joints["tool_joint"].get("type") == "fixed"
    assert joints["tcp_joint"].get("type") == "fixed"
    assert joints["tcp_joint"].find("child").get("link") == "tcp_link"

    for srdf_name in (
        "panthera_ht_ros_description.srdf",
        "panthera_ht_ros_description_gripper.srdf",
    ):
        srdf = ET.parse(
            REPOSITORY_ROOT
            / "WIT_ros2/workspaces/panthera_ht_rebot_v1/src/"
            / "panthera_moveit_config/config"
            / srdf_name
        ).getroot()
        chain = srdf.find("./group[@name='arm']/chain")
        assert chain is not None
        assert chain.get("base_link") == "base_link"
        assert chain.get("tip_link") == "tcp_link"


def test_panthera_gripper_has_one_ros2_control_dof_and_one_mimic_joint() -> None:
    description = REPOSITORY_ROOT / "WIT_description/urdf/ReBot_Arm_Panthera_HT.xacro"
    root = ET.parse(description).getroot()
    joints = {joint.get("name"): joint for joint in root.findall("joint")}
    mimic = joints["R_finger_joint"].find("mimic")
    assert mimic is not None
    assert mimic.get("joint") == "L_finger_joint"
    assert mimic.get("multiplier") == "-1"

    fake_control = REPOSITORY_ROOT / (
        "WIT_ros2/workspaces/panthera_ht_rebot_v1/src/"
        "panthera_moveit_config/config/panthera_ht_ros_description.ros2_control.xacro"
    )
    control_root = ET.parse(fake_control).getroot()
    controlled_joints = {
        joint.get("name") for joint in control_root.findall(".//joint")
    }
    assert "L_finger_joint" in controlled_joints
    assert "R_finger_joint" not in controlled_joints


def test_panthera_moveit_launches_keep_both_visual_parts_visible() -> None:
    launch_root = REPOSITORY_ROOT / (
        "WIT_ros2/workspaces/panthera_ht_rebot_v1/src/"
        "panthera_moveit_config/launch"
    )
    for launch_name in (
        "demo.launch.py",
        "witd_moveit.launch.py",
    ):
        launch_source = (launch_root / launch_name).read_text(encoding="utf-8")
        assert "make_panthera_visuals(description)" in launch_source

    compat = SourceFileLoader(
        "panthera_visual_compat_test",
        str(launch_root / "panthera_visual_compat.py"),
    ).load_module()
    source = """<robot name="test">
      <link name="base_link"><visual /></link>
      <link name="link1"><visual /></link>
      <link name="link2"><visual /></link>
      <link name="link3"><visual /></link>
      <link name="link4"><visual /></link>
      <link name="link5"><visual /></link>
      <link name="link6"><visual /></link>
      <link name="gripper_center"><visual /></link>
      <link name="L_finger"><visual /></link>
      <link name="R_finger"><visual /></link>
    </robot>"""

    result = ET.fromstring(compat.make_panthera_visuals(source))
    silver_children = {
        link.get("name")
        for link in result.findall("link")
        if link.get("name", "").endswith("__panthera_silver_visual")
    }
    assert "link2__panthera_silver_visual" in silver_children
    assert "link3__panthera_silver_visual" in silver_children
    assert "0.831373 0.847059 0.831373 1" in ET.tostring(
        result, encoding="unicode"
    )


def test_dm_rviz_compat_makes_relative_meshes_ros_resolvable() -> None:
    compat_path = REPOSITORY_ROOT / (
        "WIT_ros2/workspaces/dm_rebot_v1/src/rebotarm_bringup/launch/"
        "rviz_urdf_compat.py"
    )
    compat = SourceFileLoader("dm_rviz_urdf_compat", str(compat_path)).load_module()
    source = """<robot name="test">
      <link name="base">
        <visual><geometry><mesh filename="../meshes/visual/base.stl"/></geometry></visual>
        <collision><geometry><mesh filename="../meshes/collision/base.STL"/></geometry></collision>
      </link>
    </robot>"""

    result = compat.make_rviz_compatible(source)

    assert "../meshes/" not in result
    assert "package://wit_description_ros/meshes/visual/base.stl" in result
    assert "package://wit_description_ros/meshes/collision/base.STL" in result


def test_panthera_rviz_loads_drawing_marker_without_looping_trajectories() -> None:
    config = REPOSITORY_ROOT / (
        "WIT_ros2/workspaces/panthera_ht_rebot_v1/src/"
        "panthera_moveit_config/config/moveit.rviz"
    )
    source = config.read_text(encoding="utf-8")

    import yaml

    parsed = yaml.safe_load(source)

    assert "Class: rviz_default_plugins/Marker" in source
    assert "Value: /wit_drawing/shape" in source
    assert "\n      Topic:\n" in source
    assert "Marker Topic:" not in source
    assert "Loop Animation: false" in source
    marker_display = next(
        display
        for display in parsed["Visualization Manager"]["Displays"]
        if display["Class"] == "rviz_default_plugins/Marker"
    )
    assert marker_display["Topic"]["Depth"] == 10
    assert marker_display["Queue Size"] == 10


def test_panthera_shape_drawing_uses_thin_blue_trace_and_readable_front_axis() -> None:
    source_path = REPOSITORY_ROOT / (
        "WIT_ros2/workspaces/panthera_ht_rebot_v1/src/"
        "panthera_moveit_commander/examples/shape_drawing.cpp"
    )
    source = source_path.read_text(encoding="utf-8")

    assert '"marker_line_width", shape_name == "text" ? default_text_line_width : 0.002' in source
    assert "visualization_msgs::msg::Marker::LINE_STRIP" in source
    assert "0.05F, 0.35F, 1.0F" in source
    assert "Eigen::Vector3d(-radial.y(), radial.x(), 0.0)" in source
    assert "publishTouchedStroke" in source
