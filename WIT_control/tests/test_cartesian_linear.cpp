#include "wit/control/transition/cartesian_linear.hpp"

#include <cassert>
#include <cmath>

int main()
{
  wit::control::CartesianPose start;
  start.rotation = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
  wit::control::CartesianPose target = start;
  target.translation = {0.2, -0.1, 0.3};
  target.rotation = {0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0};

  const wit::control::CartesianLinearTransition transition(start, target, 2.0);
  const auto first = transition.sample(0.0);
  const auto middle = transition.sample(1.0);
  const auto last = transition.sample(2.0);
  assert(first.pose.translation == start.translation);
  assert(last.complete);
  assert(std::abs(middle.pose.translation[0] - 0.1) < 1.0e-12);
  assert(std::abs(middle.pose.translation[1] + 0.05) < 1.0e-12);
  assert(std::abs(middle.pose.translation[2] - 0.15) < 1.0e-12);
  for (std::size_t index = 0; index < 9; ++index)
  {
    assert(std::abs(last.pose.rotation[index] - target.rotation[index]) < 1.0e-12);
  }
  assert(std::abs(transition.translationDistance() - std::sqrt(0.14)) < 1.0e-12);
  assert(std::abs(transition.rotationDistance() - 1.5707963267948966) < 1.0e-12);
  return 0;
}
