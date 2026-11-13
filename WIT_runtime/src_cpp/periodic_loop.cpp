#include "wit/runtime/periodic_loop.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace wit::runtime {
namespace {

double microseconds(PeriodicLoop::Clock::duration value) {
  return std::chrono::duration<double, std::micro>(value).count();
}

}  // namespace

PeriodicLoop::PeriodicLoop(double rate_hz, Callback callback)
    : rate_hz_(rate_hz), callback_(std::move(callback)) {
  if (!std::isfinite(rate_hz_) || rate_hz_ <= 0.0) {
    throw std::invalid_argument("periodic-loop rate must be positive");
  }
  if (!callback_) {
    throw std::invalid_argument("periodic-loop callback is required");
  }
  const auto period_ns = static_cast<std::int64_t>(
      std::llround(1.0e9 / rate_hz_));
  if (period_ns <= 0) {
    throw std::invalid_argument("periodic-loop rate is too high");
  }
  period_ = std::chrono::nanoseconds(period_ns);
  metrics_.target_rate_hz = rate_hz_;
}

PeriodicLoop::~PeriodicLoop() { stop(); }

void PeriodicLoop::start() {
  if (worker_.joinable() || running_.load()) {
    throw std::logic_error("periodic loop is already running");
  }
  {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    metrics_ = PeriodicLoopMetrics{};
    metrics_.target_rate_hz = rate_hz_;
    metrics_.running = true;
  }
  stop_requested_.store(false);
  running_.store(true);
  try {
    worker_ = std::thread(&PeriodicLoop::run, this);
  } catch (...) {
    running_.store(false);
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    metrics_.running = false;
    throw;
  }
}

void PeriodicLoop::stop() noexcept {
  stop_requested_.store(true);
  if (worker_.joinable()) {
    worker_.join();
  }
  running_.store(false);
  std::lock_guard<std::mutex> lock(metrics_mutex_);
  metrics_.running = false;
}

bool PeriodicLoop::running() const noexcept { return running_.load(); }

PeriodicLoopMetrics PeriodicLoop::metrics() const {
  std::lock_guard<std::mutex> lock(metrics_mutex_);
  return metrics_;
}

void PeriodicLoop::run() noexcept {
  auto scheduled_start = Clock::now();
  auto first_start = scheduled_start;
  auto previous_start = scheduled_start;
  double accumulated_period_us = 0.0;
  bool have_previous = false;

  while (!stop_requested_.load()) {
    const auto actual_start = Clock::now();
    const auto lateness = actual_start > scheduled_start
                              ? actual_start - scheduled_start
                              : Clock::duration::zero();
    bool callback_failed = false;
    try {
      callback_(actual_start);
    } catch (...) {
      callback_failed = true;
      stop_requested_.store(true);
    }
    const auto finished = Clock::now();
    const auto execution = finished - actual_start;

    {
      std::lock_guard<std::mutex> lock(metrics_mutex_);
      ++metrics_.cycles;
      if (callback_failed) {
        ++metrics_.callback_failures;
      }
      metrics_.max_start_lateness_us = std::max(
          metrics_.max_start_lateness_us, microseconds(lateness));
      metrics_.max_execution_us = std::max(
          metrics_.max_execution_us, microseconds(execution));
      if (have_previous) {
        const double period_us = microseconds(actual_start - previous_start);
        accumulated_period_us += period_us;
        metrics_.mean_period_us =
            accumulated_period_us / static_cast<double>(metrics_.cycles - 1);
        metrics_.max_period_us = std::max(metrics_.max_period_us, period_us);
        const double elapsed_s =
            std::chrono::duration<double>(actual_start - first_start).count();
        if (elapsed_s > 0.0) {
          metrics_.measured_rate_hz =
              static_cast<double>(metrics_.cycles - 1) / elapsed_s;
        }
      }
    }
    previous_start = actual_start;
    have_previous = true;

    auto next_start = scheduled_start + period_;
    if (finished > next_start) {
      const auto overdue = finished - next_start;
      const auto skipped =
          static_cast<std::uint64_t>(overdue / period_) + 1U;
      {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        metrics_.deadline_misses += skipped;
      }
      next_start += period_ * skipped;
    }
    scheduled_start = next_start;
    if (!stop_requested_.load()) {
      std::this_thread::sleep_until(scheduled_start);
    }
  }

  running_.store(false);
  std::lock_guard<std::mutex> lock(metrics_mutex_);
  metrics_.running = false;
}

}  // namespace wit::runtime
