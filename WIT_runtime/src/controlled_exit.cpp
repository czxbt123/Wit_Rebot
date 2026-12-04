#include "wit/runtime/controlled_exit.hpp"

#include "wit/control/transition/minimum_jerk.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <thread>

namespace wit::runtime
{

ControlledExitExecutor::ControlledExitExecutor(RuntimeCore& runtime)
    : runtime_(runtime)
{
}

ReturnHomeResult ControlledExitExecutor::returnHome(const ReturnHomeOptions& options, AbortRequested abort_requested, Progress progress)
{
  // Validate the axis layout before any command can reach hardware.
  if (options.motor_ids.empty() || options.motor_ids.size() != options.home_positions.size() || options.motor_ids.size() != options.velocity_limits_rad_s.size())
  {
    throw std::invalid_argument("return-home axis layout is invalid");
  }

  // Validate timing and acceptance parameters before starting the transition.
  if (!std::isfinite(options.update_rate_hz)     || options.update_rate_hz <= 0.0 ||
      !std::isfinite(options.minimum_duration_s) || options.minimum_duration_s <= 0.0 ||
      !std::isfinite(options.settle_duration_s)  || options.settle_duration_s < 0.0 ||
      !std::isfinite(options.acceptance_rad)     || options.acceptance_rad < 0.0)
  {
    throw std::invalid_argument("return-home timing or acceptance is invalid");
  }

  // Automatic return is allowed only for motors already owned and enabled.
  auto active = runtime_.activeMotorIds();
  for (const auto motor_id : options.motor_ids)
  {
    if (std::find(active.begin(), active.end(), motor_id) == active.end())
    {
      throw std::logic_error("return-home motor is not active");
    }
  }

  const bool from_protective_hold = runtime_.state() == RuntimeState::protective_hold;
  // Capture one coherent starting position for the minimum-jerk trajectory.
  const auto feedback = runtime_.feedbackSnapshot();
  std::vector<double> start;
  start.reserve(options.motor_ids.size());
  for (const auto motor_id : options.motor_ids)
  {
    const auto found = feedback.find(motor_id);
    if (found == feedback.end())
    {
      throw std::runtime_error("return-home feedback is incomplete");
    }
    start.push_back(found->second.motion.position);
  }

  // The slowest axis determines the shared trajectory duration.
  ReturnHomeResult result;
  result.duration_s = wit::control::MinimumJerkTransition::requiredDuration(
      start, options.home_positions, options.velocity_limits_rad_s,
      options.minimum_duration_s);
  const wit::control::MinimumJerkTransition transition(
      start, options.home_positions, result.duration_s);

  try
  {
    runtime_.beginControlledTransition();
    const auto period =
        std::chrono::duration<double>(1.0 / options.update_rate_hz);
    const auto started = std::chrono::steady_clock::now();
    auto next_cycle = started;

    // Stream the minimum-jerk position targets at the configured rate.
    while (true)
    {
      if (abort_requested && abort_requested())
      {
        result.aborted = true;
        runtime_.deactivateAll();
        return result;
      }
      if (runtime_.state() == RuntimeState::fault)
      {
        throw std::runtime_error(
            "return-home runtime fault: " + runtime_.fault());
      }
      const auto now = std::chrono::steady_clock::now();
      const auto sample = transition.sample(
          std::chrono::duration<double>(now - started).count());
      for (std::size_t index = 0; index < options.motor_ids.size(); ++index)
      {
        runtime_.sendPositionVelocity(
            options.motor_ids[index], sample.position[index],
            options.velocity_limits_rad_s[index]);
      }
      runtime_.heartbeat(now);
      if (progress)
      {
        progress();
      }
      if (sample.complete)
      {
        break;
      }
      next_cycle += std::chrono::duration_cast<
          std::chrono::steady_clock::duration>(period);
      std::this_thread::sleep_until(next_cycle);
    }

    // Hold the exact home target briefly before evaluating final feedback.
    const auto settle_deadline = std::chrono::steady_clock::now() +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(options.settle_duration_s));
    while (std::chrono::steady_clock::now() < settle_deadline)
    {
      if (abort_requested && abort_requested())
      {
        result.aborted = true;
        runtime_.deactivateAll();
        return result;
      }
      if (runtime_.state() == RuntimeState::fault)
      {
        throw std::runtime_error(
            "return-home settle fault: " + runtime_.fault());
      }
      for (std::size_t index = 0; index < options.motor_ids.size(); ++index)
      {
        runtime_.sendPositionVelocity(
            options.motor_ids[index], options.home_positions[index],
            options.velocity_limits_rad_s[index]);
      }
      runtime_.heartbeat();
      if (progress)
      {
        progress();
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    // Report acceptance separately from completion for commissioning analysis.
    const auto final_feedback = runtime_.feedbackSnapshot();
    for (std::size_t index = 0; index < options.motor_ids.size(); ++index)
    {
      const auto found = final_feedback.find(options.motor_ids[index]);
      if (found == final_feedback.end())
      {
        throw std::runtime_error("return-home final feedback is incomplete");
      }
      result.maximum_error_rad = std::max(
          result.maximum_error_rad,
          std::abs(found->second.motion.position -
                   options.home_positions[index]));
    }
    result.completed = true;
    result.accepted = result.maximum_error_rad <= options.acceptance_rad;
    if (options.disable_after && (!from_protective_hold || result.accepted))
    {
      runtime_.deactivateAll();
    }
    else if (from_protective_hold)
    {
      // If recovery stopped short of home, keep supporting the arm locally.
      if (!runtime_.tryProtectiveHold())
      {
        throw std::runtime_error("cannot hold after the return-home transition");
      }
    }
    else
    {
      runtime_.completeControlledTransition();
    }
    return result;
  }
  catch (...)
  {
    // A failed recovery can fall back to local hold only with healthy feedback.
    if (runtime_.state() != RuntimeState::fault)
    {
      try
      {
        if (!from_protective_hold || !runtime_.tryProtectiveHold())
        {
          runtime_.deactivateAll();
        }
      }
      catch (...)
      {
      }
    }
    throw;
  }
}

}  // namespace wit::runtime
