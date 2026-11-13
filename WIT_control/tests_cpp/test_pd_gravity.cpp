#include "wit/control/gravity/pd_gravity_controller.hpp"
#include "wit/control/gravity/gravity_feedforward.hpp"
#include "wit/control/gravity/gravity_closed_loop.hpp"
#include "wit/control/interfaces/gravity_model.hpp"
#include "wit/control/transition/minimum_jerk.hpp"

#include <cassert>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <vector>

namespace {

class ConstantGravity final : public wit::control::IGravityModel {
 public:
  std::size_t degreesOfFreedom() const noexcept override { return 8; }
  std::vector<double> gravity(const std::vector<double>& position) override {
    assert(position.size() == 8);
    return {0.0, -10.0, -8.0, -2.0, 0.0, 0.0, 0.0, 0.0};
  }
};

}  // namespace

int main() {
  using namespace wit::control;
  PdGravityController controller(PdGravityConfig{
      {2.0, 2.0}, {1.0, 1.0}, {9.0, 3.0}, {0.0, -0.05}, 0.8});

  const auto torque = controller.compute(
      {0.0, 0.1}, {0.0, 0.2}, {0.0, 0.1}, {0.0, 0.0}, {12.0, -2.0});
  assert(std::abs(torque[0] - 9.0) < 1e-12);  // clamped
  assert(std::abs(torque[1] - (-1.85)) < 1e-12);

  controller.setGravityScale(0.75);
  assert(std::abs(controller.config().gravity_scale - 0.75) < 1e-12);

  GravityFeedforwardController feedforward(
      {6.0, 9.0, 9.0, 3.0, 3.0, 3.0}, 3);
  const auto tff = feedforward.compute(
      {0.0, -1.4, -7.4, -2.0, -0.1, 0.1},
      {0.02, 0.9, 0.9, 0.8, 0.5, 0.8}, -0.02, -0.01);
  assert(std::abs(tff[0]) < 1e-12);
  assert(std::abs(tff[1] - (-1.26)) < 1e-12);
  assert(std::abs(tff[2] - (-6.66)) < 1e-12);
  assert(std::abs(tff[3] - (-1.63)) < 1e-12);

  GravityClosedLoopConfig closed_config;
  closed_config.kp = std::vector<double>(6, 2.0);
  closed_config.kd = std::vector<double>(6, 1.0);
  closed_config.target_scales = {0.02, 0.90, 0.90, 0.80, 0.50, 0.80};
  closed_config.torque_limits = {6.0, 9.0, 9.0, 3.0, 3.0, 3.0};
  GravityClosedLoopController closed(
      closed_config, std::make_unique<ConstantGravity>());
  const std::vector<double> closed_position(6, 0.0);
  const std::vector<double> closed_velocity(6, 0.0);
  closed.reset(closed_position);
  GravityClosedLoopOutput closed_output;
  for (int cycle = 1; cycle <= 500; ++cycle) {
    closed_output = closed.update(
        closed_position, closed_velocity, 0.005, cycle * 0.005);
  }
  assert(std::abs(closed_output.applied_scales[1] - 0.90) < 1e-12);
  assert(std::abs(closed_output.torque_ff[1] + 9.0) < 1e-12);
  assert(closed_output.j4_hold_active);
  assert(closed_output.kp[3] > 2.0);
  assert(closed_output.kd[3] > 1.0);

  const auto transition_duration = MinimumJerkTransition::requiredDuration(
      {0.0, -0.4}, {1.0, 0.0}, {0.5, 0.2}, 1.0);
  assert(std::abs(transition_duration - 3.75) < 1e-12);
  MinimumJerkTransition transition(
      {0.0, -0.4}, {1.0, 0.0}, transition_duration);
  const auto transition_start = transition.sample(0.0);
  assert(transition_start.position == std::vector<double>({0.0, -0.4}));
  assert(transition_start.velocity == std::vector<double>({0.0, 0.0}));
  const auto transition_end = transition.sample(transition_duration);
  assert(transition_end.complete);
  assert(std::abs(transition_end.position[0] - 1.0) < 1e-12);
  assert(std::abs(transition_end.position[1]) < 1e-12);
  assert(std::abs(transition_end.velocity[0]) < 1e-12);
  assert(std::abs(transition_end.velocity[1]) < 1e-12);

  return 0;
}
