#pragma once

namespace panthera_examples
{

enum class Example
{
  state_monitor,
  move_home,
  joint_position_velocity,
  synchronized_joint_arrival,
  forward_kinematics,
  inverse_kinematics,
  cartesian_position_velocity,
  gravity_friction_impedance_observer,
  quintic_zero_velocity_interpolation,
  joint_sine_trajectory,
  record_joint_trajectory,
  replay_joint_trajectory,
};

int run(int argc, char ** argv, Example example);

}  // namespace panthera_examples
