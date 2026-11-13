#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <mutex>
#include <thread>

namespace wit::runtime {

struct PeriodicLoopMetrics {
  double target_rate_hz{};
  std::uint64_t cycles{};
  std::uint64_t deadline_misses{};
  std::uint64_t callback_failures{};
  double measured_rate_hz{};
  double mean_period_us{};
  double max_period_us{};
  double max_start_lateness_us{};
  double max_execution_us{};
  bool running{};
};

// A monotonic fixed-rate worker. The callback is invoked once per scheduled
// control cycle; missed periods are skipped instead of accumulating debt.
class PeriodicLoop final {
 public:
  using Clock = std::chrono::steady_clock;
  using Callback = std::function<void(Clock::time_point)>;

  PeriodicLoop(double rate_hz, Callback callback);
  ~PeriodicLoop();

  PeriodicLoop(const PeriodicLoop&) = delete;
  PeriodicLoop& operator=(const PeriodicLoop&) = delete;

  void start();
  void stop() noexcept;
  bool running() const noexcept;
  PeriodicLoopMetrics metrics() const;

 private:
  void run() noexcept;

  double rate_hz_;
  Clock::duration period_;
  Callback callback_;
  std::atomic<bool> stop_requested_{false};
  std::atomic<bool> running_{false};
  std::thread worker_;
  mutable std::mutex metrics_mutex_;
  PeriodicLoopMetrics metrics_;
};

}  // namespace wit::runtime
