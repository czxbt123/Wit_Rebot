#pragma once

#include "wit/runtime/runtime.hpp"

#include <cstdint>
#include <functional>
#include <vector>

namespace wit::runtime
{

// Safe-home speed policy. Normal tuning is done in
// WIT_commissioning/config/Wit_Rebot_commissioning.yaml; these constants are the C++
// fallback and validation range for direct CLI/RPC callers.
inline constexpr double kDefaultSafeHomeVelocityLimitRadS = 0.5;
inline constexpr double kMinimumSafeHomeVelocityLimitRadS = 0.05;
inline constexpr double kMaximumSafeHomeVelocityLimitRadS = 1.0;

struct ReturnHomeOptions
{
  std::vector<std::uint8_t> motor_ids;
  // Normal exit currently sends every selected arm axis to 0 rad.
  std::vector<double> home_positions;
  // Per-axis speed ceiling; trajectory duration is extended automatically.
  std::vector<double> velocity_limits_rad_s;
  // Command refresh rate, normally copied from the deployment profile.
  double update_rate_hz{200.0};
  // Minimum duration before per-axis speed ceilings extend the trajectory.
  double minimum_duration_s{2.0};
  // Hold at home before checking the final position error.
  double settle_duration_s{0.5};
  // Maximum accepted final error for every selected axis.
  double acceptance_rad{0.05};
  // Normal exit disables after homing; false keeps position hold active.
  bool disable_after{true};
};

struct ReturnHomeResult
{
  bool completed{false};
  bool aborted{false};
  bool accepted{false};
  double duration_s{};
  double maximum_error_rad{};
};

// Shared normal-exit executor for CLI, Web and ROS adapters. Fault handling
// remains inside RuntimeCore and never invokes this automatic motion path.
class ControlledExitExecutor final
{
 public:
  using AbortRequested = std::function<bool()>;
  using Progress = std::function<void()>;

  explicit ControlledExitExecutor(RuntimeCore& runtime);
  ReturnHomeResult returnHome(const ReturnHomeOptions& options, AbortRequested abort_requested = {}, Progress progress = {});

 private:
  RuntimeCore& runtime_;
};

}  // namespace wit::runtime
