#include "../timing.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

using namespace wit_rebot_ht_shape_drawing;
using Path = std::vector<Eigen::Vector3d>;

namespace
{
void expectNear(double value, double expected)
{
  if (!std::isfinite(value) || std::abs(value - expected) > 1e-9) {
    throw std::runtime_error("unexpected drawing timing or measurement");
  }
}

void expectInvalid(auto operation)
{
  try {
    operation();
  } catch (const std::invalid_argument &) {
    return;
  }
  throw std::runtime_error("invalid drawing input was accepted");
}
}  // namespace

int main()
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  const Path line{{0, 0, 0}, {0.03, 0.04, 0}};
  const Path dense{{0, 0, 0}, {0.006, 0.008, 0}, {0.03, 0.04, 0}};
  expectNear(drawingTimeScale(line, {0, 1}, 0.10, 0.2), 1.0);
  expectNear(drawingTimeScale(line, {0, 1}, 0.025, 0.2), 2.0);
  expectNear(drawingTimeScale(dense, {0, 0.2, 1}, 0.025, 0.2), 2.0);
  expectNear(drawingTimeScale(dense, {0, 0.1, 1}, 0.025, 0.2), 4.0);
  expectNear(drawingTimeScale(dense, {0, 0.1, 1}, 0.20, 0.2, 0.3), 3.0);

  // A quarter-turn in the YZ plane and a reversal. No dependence on XY projection.
  const Path corner{{0, 0, 0}, {0, 0.01, 0}, {0, 0.01, 0.01}};
  expectNear(drawingTimeScale(corner, {0, 0.1, 0.2}, 0.2, 0.5), std::sqrt(2 * std::sqrt(2.0)));
  const Path reversal{{0, 0, 0}, {0, 0.01, 0}, {0, 0, 0}};
  expectNear(drawingTimeScale(reversal, {0, 0.1, 0.2}, 0.2, 0.5), 2.0);
  const Path dwell{{0, 0, 0}, {0, 0.01, 0}, {0, 0.01, 0}, {0, 0, 0}};
  expectNear(drawingTimeScale(dwell, {0, 0.1, 0.4, 0.5}, 0.2, 0.5), 1.0);
  for (const double angle : {0.1, 0.2, 0.4}) {
    // R = 50 mm, v = 100 mm/s => normal acceleration of 0.2 m/s².
    const double x = 0.05 * std::cos(angle);
    const double y = 0.05 * std::sin(angle);
    const Path arc{{x, -y, 0}, {0.05, 0, 0}, {x, y, 0}};
    const double dt = (arc[1] - arc[0]).norm() / 0.1;
    expectNear(drawingTimeScale(arc, {0, dt, 2 * dt}, 0.2, 0.05), 2.0);
  }
  expectInvalid([&]() {drawingTimeScale(line, {0}, 0.2, 1);});
  expectInvalid([&]() {drawingTimeScale(line, {1, 1}, 0.2, 1);});
  expectInvalid([&]() {drawingTimeScale(line, {2, 1}, 0.2, 1);});
  expectInvalid([&]() {drawingTimeScale(line, {-1, 0}, 0.2, 1);});
  expectInvalid([&]() {drawingTimeScale(line, {0, nan}, 0.2, 1);});
  expectInvalid([&]() {drawingTimeScale(line, {0, 1}, 0.0, 1);});
  expectInvalid([&]() {drawingTimeScale(line, {0, 1}, 0.2, inf);});
  expectInvalid([&]() {drawingTimeScale(line, {0, 1}, 0.2, 1, -1);});
  const Path invalid{{0, 0, 0}, {0, inf, 1}};
  expectInvalid([&]() {drawingTimeScale(invalid, {0, 1}, 0.2, 1);});
  expectInvalid([&]() {DrawingMetrics bad(invalid);});

  DrawingMetrics first(dwell);
  expectNear(first.add({0, 0.005, 0.003}, 0.0), 0.003);
  expectNear(first.add({0, 0.014, 0.000}, 0.5), 0.004);
  expectInvalid([&]() {first.add({0, 0, 0}, 0.5);});
  expectInvalid([&]() {first.add({nan, 0, 0}, 1.0);});
  expectNear(first.samples(), 2);
  expectNear(first.rms_m(), std::sqrt(0.000025 / 2));
  expectNear(first.max_m(), 0.004);
  expectNear(first.mean_speed_m_s(), std::hypot(0.009, 0.003) / 0.5);

  DrawingMetrics second(line);
  expectNear(second.add(line.front(), 5.0), 0.0);
  expectNear(second.add(line.back(), 6.0), 0.0);
  expectNear(second.add(line.back(), 6.5), 0.0);
  DrawingSummary all;
  all.merge(first);
  all.merge(second);
  expectNear(all.samples(), 5);
  expectNear(all.duration_s(), 2.0);
  expectNear(all.rms_m(), std::sqrt(0.000025 / 5));
  expectNear(all.max_m(), 0.004);
  expectNear(all.mean_speed_m_s(), (0.05 + std::hypot(0.009, 0.003)) / 2);
}
