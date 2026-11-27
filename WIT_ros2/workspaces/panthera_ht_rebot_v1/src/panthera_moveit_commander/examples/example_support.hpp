#pragma once

namespace panthera_examples
{

enum class Example
{
  move_home,
  joint_position_velocity,
  synchronized_joint_arrival,
  inverse_kinematics,
  cartesian_position_velocity,
  quintic_zero_velocity_interpolation,
  joint_sine_trajectory,
};

int run(int argc, char ** argv, Example example);

}  // namespace panthera_examples
