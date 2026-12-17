from __future__ import annotations

from importlib.machinery import SourceFileLoader
from pathlib import Path
from xml.etree import ElementTree as ET

import yaml


REPOSITORY_ROOT = Path(__file__).resolve().parents[2]


def test_moveit_configuration_stays_in_ros2_not_camera_or_vision() -> None:
    moveit_config = REPOSITORY_ROOT / (
        "WIT_ros2/workspaces/Wit_Rebot_HT/src/wit_rebot_ht_moveit_config"
    )
    assert (moveit_config / "config/Wit_Rebot_HT.srdf").is_file()
    assert (moveit_config / "config/kinematics.yaml").is_file()

    vision_root = REPOSITORY_ROOT / "WIT_vision"
    forbidden = [
        path for path in vision_root.rglob("*")
        if path.name.endswith("_moveit_config") or path.suffix == ".srdf"
    ]
    assert not forbidden


def test_both_moveit_products_use_official_kdl_for_full_pose_ik() -> None:
    configs = (
        REPOSITORY_ROOT / (
            "WIT_ros2/workspaces/Wit_Rebot_HT/src/"
            "wit_rebot_ht_moveit_config/config/kinematics.yaml"
        ),
        REPOSITORY_ROOT / (
            "WIT_ros2/workspaces/Wit_Rebot_DM/src/"
            "rebotarm_moveit_config/config/kinematics.yaml"
        ),
    )
    for config in configs:
        arm = yaml.safe_load(config.read_text(encoding="utf-8"))["arm"]
        assert arm["kinematics_solver"] == "kdl_kinematics_plugin/KDLKinematicsPlugin"
        assert arm["position_only_ik"] is False
        assert arm["kinematics_solver_timeout"] > 0
        assert not {"max_iterations", "tolerance", "damping", "step_size"}.intersection(arm)
        manifest = ET.parse(config.parents[1] / "package.xml")
        deps = {node.text for node in manifest.findall("exec_depend")}
        assert "moveit_kinematics" in deps
        assert "wit_pinocchio_moveit_plugin" not in deps
        srdfs = list(config.parent.glob("*.srdf"))
        assert srdfs
        for srdf in srdfs:
            chain = ET.parse(srdf).find("./group[@name='arm']/chain")
            assert chain is not None, srdf
            assert chain.get("base_link") == "base_link"
            assert chain.get("tip_link") == "tcp_link"


def test_moveit_launches_use_the_humble_shutdown_compatibility_wrapper() -> None:
    launches = (
        REPOSITORY_ROOT
        / "WIT_ros2/workspaces/Wit_Rebot_HT/src/"
        / "wit_rebot_ht_moveit_config/launch/demo.launch.py",
        REPOSITORY_ROOT
        / "WIT_ros2/workspaces/Wit_Rebot_HT/src/"
        / "wit_rebot_ht_moveit_config/launch/witd_moveit.launch.py",
        REPOSITORY_ROOT
        / "WIT_ros2/workspaces/Wit_Rebot_DM/src/"
        / "rebotarm_moveit_config/launch/demo.launch.py",
        REPOSITORY_ROOT
        / "WIT_ros2/workspaces/Wit_Rebot_DM/src/"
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


def test_all_physics_backends_use_witd_and_the_runtime_ros2_control_path() -> None:
    launch_root = (
        REPOSITORY_ROOT
        / "WIT_ros2/workspaces/Wit_Rebot_HT/src/"
        / "wit_rebot_ht_moveit_config/launch"
    )
    common = (launch_root / "simulator_moveit_common.py").read_text(encoding="utf-8")
    assert '"--simulator", endpoint' in common
    assert '"--shadow-simulator", endpoint' in common
    assert 'executable="simulator_state_publisher"' in common
    assert "witd_moveit.launch.py" in common
    for backend in ("mujoco", "isaac"):
        source = (launch_root / f"{backend}_moveit.launch.py").read_text(encoding="utf-8")
        assert f'backend="{backend}"' in source

    gazebo = (
        REPOSITORY_ROOT
        / "WIT_gazebo/ros2_ws/src/wit_gazebo/launch/simulation.launch.py"
    ).read_text(encoding="utf-8")
    assert '"--simulator"' in gazebo
    assert 'executable="simulator_state_publisher"' in gazebo


def test_ros_gravity_entry_defaults_to_the_interactive_mode_menu() -> None:
    launch = (
        REPOSITORY_ROOT
        / "WIT_ros2/workspaces/common/src/wit_runtime_ros2_control/"
        / "launch/gravity.launch.py"
    ).read_text(encoding="utf-8")
    script = (
        REPOSITORY_ROOT / "WIT_ros2/scripts/Wit_Rebot_HT.sh"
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


def test_wit_rebot_ht_sim_and_runtime_load_the_same_cad_meshes():
    directory = REPOSITORY_ROOT / "WIT_description/meshes/Wit_Rebot_HT/cad2"
    meshes = {path.name for path in directory.glob("*.stl")}
    runtime = ET.parse(REPOSITORY_ROOT / "WIT_description/urdf/Wit_Rebot_HT.urdf")
    scene = ET.parse(REPOSITORY_ROOT / "WIT_mujoco/models/Wit_Rebot_HT/Wit_Rebot_HT.xml")
    assert meshes
    assert {Path(mesh.get("filename")).name for mesh in runtime.findall(".//mesh")} == meshes
    assert {mesh.get("file") for mesh in scene.findall("asset/mesh")} == meshes


def test_wit_rebot_ht_ros_adapter_matches_runtime_arm_and_camera_payload() -> None:
    import yaml

    models = REPOSITORY_ROOT / "WIT_description/urdf"
    runtime = ET.parse(models / "Wit_Rebot_HT.urdf")
    ros = ET.parse(models / "Wit_Rebot_HT.xacro")
    xacro_args = {
        element.get("name"): element.get("default")
        for element in ros.getroot().findall("{http://www.ros.org/wiki/xacro}arg")
    }

    def default_attributes(element):
        attributes = dict(element.attrib)
        for key, value in attributes.items():
            if value.startswith("$(arg ") and value.endswith(")"):
                attributes[key] = xacro_args[value[6:-1]]
        return attributes

    for name in ("base_link", *(f"link{i}" for i in range(1, 7))):
        for prop in ("origin", "mass", "inertia"):
            path = f".//link[@name='{name}']/inertial/{prop}"
            assert runtime.find(path).attrib == ros.find(path).attrib
    for name in (*(f"joint{i}" for i in range(1, 7)), "camera_joint", "tcp_joint"):
        path = f".//joint[@name='{name}']"
        assert [(e.tag, e.attrib) for e in runtime.find(path)] == [
            (e.tag, default_attributes(e)) for e in ros.find(path)
        ]
    accessories = yaml.safe_load((models / "Wit_Rebot_HT_accessories.yaml").read_text())
    for payload in accessories["camera_profiles"].values():
        path = f".//link[@name='{payload['frame']}']/inertial"
        assert runtime.find(path) is None
        camera = ros.find(path)
        assert camera.find("mass").get("value") == "${camera.mass_kg}"
        assert camera.find("origin").get("xyz") == " ".join(
            "${camera.center_of_mass_m[%d]}" % i for i in range(3)
        )
        tensor = camera.find("inertia")
        for i, axis in enumerate("xyz"):
            for j in range(i, 3):
                key = "i" + axis + "xyz"[j]
                assert tensor.get(key) == "${camera_inertia[%d][%d]}" % (i, j)


def test_ros_description_references_common_canonical_mesh_package() -> None:
    description = REPOSITORY_ROOT / "WIT_description/urdf/Wit_Rebot_HT.xacro"
    assert description.is_file()
    urdf_sources = description.read_text(encoding="utf-8")
    assert "package://panthera_ht_description/meshes/" not in urdf_sources
    assert "package://wit_description_ros/meshes/Wit_Rebot_HT/cad2/" in urdf_sources

    moveit_config = REPOSITORY_ROOT / (
        "WIT_ros2/workspaces/Wit_Rebot_HT/src/wit_rebot_ht_moveit_config"
    )
    moveit_sources = "\n".join(
        path.read_text(encoding="utf-8")
        for path in (moveit_config / "config").glob("*.xacro")
    )
    assert "$(find panthera_ht_description)" not in moveit_sources
    assert "$(find wit_description_ros)/urdf/Wit_Rebot_HT.xacro" in moveit_sources

    manifest = (moveit_config / "package.xml").read_text(encoding="utf-8")
    assert "<exec_depend>panthera_ht_description</exec_depend>" not in manifest
    assert "<exec_depend>wit_description_ros</exec_depend>" in manifest

    visual_compat = (
        REPOSITORY_ROOT
        / "WIT_ros2/workspaces/Wit_Rebot_HT/src/wit_rebot_ht_moveit_config/launch/Wit_Rebot_HT_visual_compat.py"
    ).read_text(encoding="utf-8")
    assert "package://panthera_ht_description/meshes/" not in visual_compat


def test_wit_rebot_ht_physical_links_keep_collision_geometry_and_tcp_is_a_frame() -> None:
    """MoveIt owns planning, but its geometry must come from the canonical model."""
    description = REPOSITORY_ROOT / "WIT_description/urdf/Wit_Rebot_HT.xacro"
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
        assert link.findall(".//collision/geometry/mesh"), name

    # tcp_link is a coordinate frame, not a duplicate physical body.
    assert not list(links["tcp_link"])
    joints = {joint.get("name"): joint for joint in root.findall("joint")}
    assert joints["tcp_joint"].get("type") == "fixed"
    assert joints["tcp_joint"].find("parent").get("link") == "link6"
    assert joints["tcp_joint"].find("child").get("link") == "tcp_link"

    for srdf_name in (
        "Wit_Rebot_HT.srdf",
        "Wit_Rebot_HT_gripper.srdf",
    ):
        srdf = ET.parse(
            REPOSITORY_ROOT
            / "WIT_ros2/workspaces/Wit_Rebot_HT/src/"
            / "wit_rebot_ht_moveit_config/config"
            / srdf_name
        ).getroot()
        chain = srdf.find("./group[@name='arm']/chain")
        assert chain is not None
        assert chain.get("base_link") == "base_link"
        assert chain.get("tip_link") == "tcp_link"


def test_wit_rebot_ht_gripper_has_one_ros2_control_dof_and_one_mimic_joint() -> None:
    description = REPOSITORY_ROOT / "WIT_description/urdf/Wit_Rebot_HT.xacro"
    root = ET.parse(description).getroot()
    joints = {joint.get("name"): joint for joint in root.findall("joint")}
    mimic = joints["R_finger_joint"].find("mimic")
    assert mimic is not None
    assert mimic.get("joint") == "L_finger_joint"
    assert mimic.get("multiplier") == "-1"

    fake_control = REPOSITORY_ROOT / (
        "WIT_ros2/workspaces/Wit_Rebot_HT/src/"
        "wit_rebot_ht_moveit_config/config/Wit_Rebot_HT_mock.ros2_control.xacro"
    )
    control_root = ET.parse(fake_control).getroot()
    controlled_joints = {
        joint.get("name") for joint in control_root.findall(".//joint")
    }
    assert "L_finger_joint" in controlled_joints
    assert "R_finger_joint" not in controlled_joints


def test_wit_rebot_ht_moveit_launches_keep_both_visual_parts_visible() -> None:
    launch_root = REPOSITORY_ROOT / (
        "WIT_ros2/workspaces/Wit_Rebot_HT/src/"
        "wit_rebot_ht_moveit_config/launch"
    )
    for launch_name in (
        "demo.launch.py",
        "witd_moveit.launch.py",
    ):
        launch_source = (launch_root / launch_name).read_text(encoding="utf-8")
        assert "make_wit_rebot_ht_visuals(description)" in launch_source

    compat = SourceFileLoader(
        "wit_rebot_ht_visual_compat_test",
        str(launch_root / "Wit_Rebot_HT_visual_compat.py"),
    ).load_module()
    prefix = "package://wit_description_ros/meshes/Wit_Rebot_HT/cad2/"
    source = f"""<robot name="test">
      <material name="wit_rebot_ht_silver"><color rgba="0.796078432 0.823529412 0.937254902 1"/></material>
      <link name="link3">
        <visual><geometry><mesh filename="{prefix}link3_cover.STL"/></geometry></visual>
        <visual>
          <origin xyz="0 0 0.001" rpy="0 0 0"/>
          <geometry><mesh filename="{prefix}link3_body.STL"/></geometry>
          <material name="wit_rebot_ht_silver"/>
        </visual>
      </link>
      <link name="camera_link">
        <visual><geometry><mesh filename="{prefix}camera_mount.STL"/></geometry></visual>
        <visual><geometry><mesh filename="{prefix}camera_body.STL"/></geometry></visual>
      </link>
    </robot>"""

    result = ET.fromstring(compat.make_wit_rebot_ht_visuals(source))
    silver = result.find("./link[@name='link3__wit_rebot_ht_silver_visual']/visual")
    assert silver.find("geometry/mesh").get("filename") == prefix + "link3_body.STL"
    assert silver.find("origin").get("xyz") == "0 0 0.001"
    assert silver.find("material/color").get("rgba") == "0.796078432 0.823529412 0.937254902 1"
    camera = result.find("./link[@name='camera_link__wit_rebot_ht_1_visual']/visual/geometry/mesh")
    assert camera.get("filename") == prefix + "camera_body.STL"



def test_dm_rviz_compat_makes_relative_meshes_ros_resolvable() -> None:
    compat_path = REPOSITORY_ROOT / (
        "WIT_ros2/workspaces/Wit_Rebot_DM/src/rebotarm_bringup/launch/"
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


def test_wit_rebot_ht_rviz_loads_drawing_marker_without_looping_trajectories() -> None:
    config = REPOSITORY_ROOT / (
        "WIT_ros2/workspaces/Wit_Rebot_HT/src/"
        "wit_rebot_ht_moveit_config/config/moveit.rviz"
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


def test_drawing_previews_all_segments_and_rejects_incomplete_or_stale_paths() -> None:
    source = (REPOSITORY_ROOT / (
        "WIT_commissioning/demos/Wit_Rebot_HT/src/shape_drawing.cpp"
    )).read_text(encoding="utf-8")
    heart = source.split("bool runDrawing(", 1)[1].split("int run(", 1)[0]
    planning, playing = heart.split("display->publish(preview);")
    assert "fraction >= 1.0" in planning
    assert 'joint_move("回零"' in planning
    assert "preview.trajectory.push_back(plan.trajectory_)" in planning
    assert "arm.execute(" not in planning and "playStroke(" not in planning
    assert "arm.plan(" not in playing and "computeCartesianPath(" not in playing
    cancel = playing.index("return false;", playing.index('answer == "q"'))
    confirm = playing.index("answer.empty()")
    guard = playing.index("arrival.observe(")
    assert "feedback.nextState(arrival.stamp(), deadline)" in playing
    assert "DrawingArrival arrival(previous_completed, end || entering," in playing
    assert "DrawingGripper::verify(finger, require_closed ? DrawingGripper::closed : initial_finger)" in playing
    assert playing.index("if (!ok)") < playing.index("previous_completed = true;")
    assert cancel < confirm < guard < playing.index("arm.execute(segment.plan)")
    assert guard < playing.index("playStroke(arm, segment.plan")
    enable = playing.index("runtime.activate()")
    assert "runtime.checkBeforePlanning()" in planning
    assert confirm < playing.index("if (runtime.previewOnly()) {return false;}") < enable
    assert playing.index("check_pose(segments.front(), false)") < enable
    assert 'gripper.setNamedTarget("close")' in source
    assert "gripper->execute" not in planning and "planDrawingClose(" not in playing
    assert planning.index("preview.trajectory.push_back(close_plan.trajectory_)") < planning.index(
        "cursor->setVariablePosition(DrawingGripper::joint, DrawingGripper::closed)"
    ) < planning.index('joint_move("进场"')
    close = playing.index("gripper->execute(close_plan)")
    assert enable < playing.index("check_pose(segments.front(), false)", enable) < close
    assert close < playing.index("require_closed = true;") < playing.index("check_pose(segment, false)") < playing.index("arm.execute(segment.plan)")
    assert playing.index("check_pose(segments.back(), true)") < playing.index("runtime.finish()")
    assert "runtime.onFailure()" in playing
    assert 'line(label + "移笔", {above}, limits.stroke_speed)' in planning
    assert 'drawingTimeScale(' in planning
    assert 'double_parameter("tcp_offset_x", 0.0)' in source
    assert 'end_effector_link != "tcp_link"' in source
    assert "i < strokes.size()" in planning
    assert "segments.back().stroke_index = i" in planning
    assert "make_trace(*segment.stroke_index)" in playing
    assert "returnHome(" not in source


def test_wit_rebot_ht_shape_drawing_uses_thin_blue_trace_and_readable_front_axis() -> None:
    source_path = REPOSITORY_ROOT / (
        "WIT_commissioning/demos/Wit_Rebot_HT/src/shape_drawing.cpp"
    )
    source = source_path.read_text(encoding="utf-8")

    assert '"marker_line_width", shape_name == "text" ? default_text_line_width : 0.002' in source
    assert "visualization_msgs::msg::Marker::LINE_STRIP" in source
    assert "0.05F, 0.35F, 1.0F" in source
    canvas = (REPOSITORY_ROOT / "WIT_tasks/drawing/canvas.hpp").read_text(encoding="utf-8")
    feedback = source_path.with_name("drawing_feedback.hpp").read_text(encoding="utf-8")
    assert "Eigen::Vector3d(-radial.y(), radial.x(), 0.0)" in canvas
    assert "frame.toolOrientation()" in source
    assert "metrics.add(sample.point, sample.seconds)" in source
    assert 'marker_.ns = "wit_drawing_feedback"' in feedback
    assert "error > threshold_" in feedback
    assert "publishTouchedStroke" not in source
