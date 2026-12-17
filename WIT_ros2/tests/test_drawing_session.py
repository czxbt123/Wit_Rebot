"""Check ros2_control backend binding using Humble message structs, no live graph."""

from pathlib import Path
import shutil
import subprocess

import pytest


ROOT = Path(__file__).resolve().parents[2]
HEADERS = ROOT / "WIT_commissioning/demos/Wit_Rebot_HT/src"
ROS = Path("/opt/ros/humble/include")


def test_drawing_session_binding(tmp_path):
    cxx = shutil.which("c++")
    if not cxx or not (ROS / "controller_manager_msgs").is_dir() or not (ROS / "rclcpp").is_dir():
        pytest.skip("Requires Humble control message and rclcpp headers")
    program = tmp_path / "binding"
    includes = ["-I" + str(ROS)] + [
        "-I" + str(directory) for directory in sorted(ROS.iterdir()) if directory.is_dir()
    ]
    subprocess.run(
        [cxx, "-std=c++20", "-I" + str(HEADERS), *includes, "-x", "c++", "-", "-o", str(program)],
        check=True, text=True, input=r"""
#include "drawing_runtime.hpp"
#include "drawing_arrival.hpp"
#include <cassert>
#include <limits>

using namespace wit_rebot_ht_shape_drawing;
using namespace controller_manager_msgs::srv;

template<class F> void refused(F fn) {
  try {fn();} catch (const std::runtime_error &) {return;}
  throw std::logic_error("unsafe drawing backend accepted");
}

int main() {
  using G = DrawingGripper;
  const std::vector<std::string> finger{"j1", G::joint};
  G::verify(G::position(finger, {0, 0.04}), 0.04);
  G::verify(G::position(finger, {1.5, -0.0001}), G::closed);
  refused([&]{G::position({"j1"}, {0});});
  refused([&]{G::position({G::joint, G::joint}, {0, 0});});
  refused([&]{G::position(finger, {0});});
  refused([&]{G::position(finger, {0, std::numeric_limits<double>::quiet_NaN()});});
  refused([&]{G::verify(0.04, 0.02);});  // Changed after preview.
  refused([&]{G::verify(0.0011, G::closed);});  // Obstructed or reopened.

  using R = DrawingArrival::Result;
  const std::vector<std::string> joints{"j1","j2","j3","j4","j5","j6"};
  const std::vector<std::string> feedback{"j4","j1","j2","j3","j5","j6","gripper"};
  const std::vector<double> target(6, 0.0);
  auto sample = [&](DrawingArrival & check, double q, int stamp) {
    return check.observe(joints, target, feedback, {q,0,0,0,0,0,0}, stamp);
  };
  DrawingArrival initial(false, false, 0);
  assert(sample(initial, -0.011, 1) == R::reject);
  assert(initial.detail().find("j4") != std::string::npos);
  DrawingArrival moving(true, false, 10);
  assert(sample(moving, 0, 9) == R::wait);
  assert(sample(moving, 0.025, 11) == R::wait);
  assert(sample(moving, 0.009, 12) == R::wait);
  assert(sample(moving, 0.010, 13) == R::wait);
  assert(sample(moving, 0.010, 13) == R::wait); // Duplicate stamps do not count.
  assert(sample(moving, 0.011, 14) == R::wait); // Interruption resets the streak.
  assert(sample(moving, 0.010, 15) == R::wait);
  assert(sample(moving, 0.005, 16) == R::wait);
  assert(sample(moving, 0.004, 17) == R::ready);
  DrawingArrival large(true, false, 0);
  assert(sample(large, -0.0251, 1) == R::reject);
  DrawingArrival invalid(true, false, 0);
  refused([&]{sample(invalid, std::numeric_limits<double>::quiet_NaN(), 1);});
  refused([&]{invalid.observe(joints, target, {"j1"}, {0}, 2);});
  DrawingArrival home(true, true, 0);
  assert(sample(home, 0, 1) == R::wait);
  assert(sample(home, 0, 2) == R::wait);
  assert(sample(home, 0, 3) == R::ready);
  DrawingArrival entry(false, true, 1);
  assert(sample(entry, 0, 1) == R::wait);
  assert(sample(entry, 0, 2) == R::wait);
  assert(sample(entry, 0, 2) == R::wait);
  assert(sample(entry, 0, 3) == R::wait);
  assert(sample(entry, 0, 4) == R::ready);
  DrawingArrival nominal(true, false, 0);
  assert(sample(nominal, -0.010, 1) == R::ready);
  static_assert(DrawingArrival::timeout == std::chrono::seconds(1));

  const std::vector<std::string> pair{"arm_controller", "gripper_controller"};
  for (bool enable : {false, true}) {
    const auto request = drawingControllerSwitch(enable);
    assert((enable ? request->activate_controllers : request->deactivate_controllers) == pair);
    assert((enable ? request->deactivate_controllers : request->activate_controllers).empty());
    assert(request->strictness == request->STRICT && !request->activate_asap);
    assert(request->timeout.sec > 0);
  }
  ListHardwareComponents::Response hardware;
  auto & component = hardware.component.emplace_back();
  ListControllers::Response controllers;
  controllers.controller.resize(2);
  auto & arm = controllers.controller[0];
  auto & gripper = controllers.controller[1];
  arm.name = pair[0];
  gripper.name = pair[1];
  arm.type = gripper.type = "joint_trajectory_controller/JointTrajectoryController";
  component.class_type = "wit_runtime_ros2_control/RuntimeSystem";
  component.name = "WitRebotHTRuntimeSystem";
  arm.state = gripper.state = component.state.label = "inactive";
  DrawingSession real, simulation, mock;
  auto sim_check = [&] {simulation.verify("simulation", false, hardware, controllers);};
  auto real_check = [&] {real.verify("real", false, hardware, controllers);};
  refused([&]{real.verify("preview", false, hardware, controllers);});
  refused(sim_check);
  component.state.label = "active";
  refused(real_check);
  component.state.label = "unconfigured";
  refused(real_check);
  component.state.label = "inactive";
  for (auto & controller : controllers.controller) {
    const auto saved = controller;
    controller.name = "unknown";
    refused(real_check);
    assert(drawingControllerStatus(controllers).find(saved.name + "=缺失") != std::string::npos);
    controller = saved;
    controller.type = "wrong_controller_type";
    refused(real_check);
    controller = saved;
    controller.state = "active";
    refused(real_check);
    controller = saved;
    auto duplicate = controllers;
    duplicate.controller.push_back(saved);
    duplicate.controller.back().state = "active";
    refused([&]{real.verify("real", false, hardware, duplicate);});
  }
  assert(!real.ownsLifecycle());
  real_check();
  assert(real.ownsLifecycle());
  arm.state = component.state.label = "active";
  refused([&]{real.verify("real", true, hardware, controllers);});
  gripper.state = "active";
  real.verify("real", true, hardware, controllers);
  gripper.state = "inactive";
  refused(real_check);
  arm.state = component.state.label = "inactive";
  real_check();
  component.name = "WitRebotHTShadowSystem";
  refused(sim_check);
  refused(real_check);
  component.name = "WitRebotHTSimulationSystem";
  refused(real_check);
  arm.state = gripper.state = component.state.label = "active";
  refused(sim_check);
  arm.state = component.state.label = "inactive";
  refused(sim_check);
  gripper.state = "inactive";
  sim_check();
  assert(simulation.ownsLifecycle() && simulation.name() == component.name);
  arm.state = component.state.label = "active";
  refused([&]{simulation.verify("simulation", true, hardware, controllers);});
  gripper.state = "active";
  simulation.verify("simulation", true, hardware, controllers);
  arm.state = gripper.state = component.state.label = "inactive";
  sim_check();
  component.name = "FakeSystem";
  refused(sim_check);
  component.class_type = "mock_components/GenericSystem";
  auto mock_check = [&] {mock.verify("simulation", false, hardware, controllers);};
  refused(mock_check);
  arm.state = component.state.label = "active";
  refused(mock_check);
  gripper.state = "active";
  mock_check();
  assert(!mock.ownsLifecycle());
  refused(sim_check);
  refused(real_check);
  component.name = "WitRebotHTSimulationSystem";
  component.class_type = "wit_runtime_ros2_control/RuntimeSystem";
  arm.state = gripper.state = component.state.label = "inactive";
  refused(mock_check);
  arm.state = "active";
  refused(sim_check);
  arm.state = "inactive";
  hardware.component.emplace_back();
  refused(sim_check);
}
""",
    )
    subprocess.run([str(program)], check=True)
