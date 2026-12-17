#include "wit/core/backend/shadow_motor_backend.hpp"

#include <filesystem>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <utility>

namespace wit::core {

ShadowMotorBackend::ShadowMotorBackend(
    std::unique_ptr<IMotorBackend> primary,
    std::unique_ptr<IMotorBackend> shadow,
    std::string comparison_csv_path)
    : primary_(std::move(primary)),
      shadow_(std::move(shadow)),
      started_at_(std::chrono::steady_clock::now())
{
  if (!primary_ || !shadow_)
    throw std::invalid_argument("shadow backend requires primary and simulator backends");
  if (!primary_->isOpen())
    throw std::runtime_error("primary motor backend is not open");
  if (!shadow_->isOpen())
    throw std::runtime_error("simulator shadow backend is not open");
  if (!comparison_csv_path.empty())
  {
    const std::filesystem::path path(comparison_csv_path);
    if (path.has_parent_path())
      std::filesystem::create_directories(path.parent_path());
    comparison_log_.open(path, std::ios::out | std::ios::trunc);
    if (!comparison_log_)
      throw std::runtime_error(
          "could not open simulator comparison CSV: " + path.string());
    comparison_log_
        << "elapsed_s,motor_id,real_position_rad,sim_position_rad,"
           "position_error_rad,real_velocity_rad_s,sim_velocity_rad_s,"
           "real_torque_nm,sim_torque_nm,real_status,sim_status\n";
  }
}

ShadowMotorBackend::~ShadowMotorBackend() { close(); }

bool ShadowMotorBackend::isOpen() const noexcept
{
  return primary_ != nullptr && primary_->isOpen();
}

MotorBackendCapabilities ShadowMotorBackend::capabilities() const
{
  auto result = primary_->capabilities();
  result.vendor_extension += "+simulator_shadow";
  return result;
}

std::optional<HardwareVersionInfo> ShadowMotorBackend::hardwareVersionInfo() const
{
  return primary_->hardwareVersionInfo();
}

template <typename Operation>
void ShadowMotorBackend::shadowCall(
    const char* operation, Operation&& callback) noexcept
{
  if (!shadow_healthy_ || !shadow_) return;
  try { callback(); }
  catch (const std::exception& error) { disableShadow(operation, error.what()); }
  catch (...) { disableShadow(operation, "unknown simulator error"); }
}

void ShadowMotorBackend::disableShadow(
    const char* operation, const std::string& message) noexcept
{
  if (!shadow_healthy_) return;
  shadow_healthy_ = false;
  std::cerr << "Simulator shadow disabled during " << operation << ": "
            << message << ". Real hardware control remains active.\n";
  if (shadow_) shadow_->close();
}

void ShadowMotorBackend::configureMotor(
    std::uint8_t motor_id,
    std::uint16_t feedback_id,
    const MotionLimits& limits)
{
  primary_->configureMotor(motor_id, feedback_id, limits);
  shadowCall("configureMotor", [&] {
    shadow_->configureMotor(motor_id, feedback_id, limits);
  });
}

void ShadowMotorBackend::enable(std::uint8_t motor_id)
{
  primary_->enable(motor_id);
  shadowCall("enable", [&] { shadow_->enable(motor_id); });
}

void ShadowMotorBackend::disable(std::uint8_t motor_id)
{
  primary_->disable(motor_id);
  shadowCall("disable", [&] { shadow_->disable(motor_id); });
}

void ShadowMotorBackend::clearError(std::uint8_t motor_id)
{
  primary_->clearError(motor_id);
  shadowCall("clearError", [&] { shadow_->clearError(motor_id); });
}

void ShadowMotorBackend::setZero(std::uint8_t motor_id)
{
  primary_->setZero(motor_id);
}

void ShadowMotorBackend::setAllZeros(const std::vector<std::uint8_t>& motor_ids)
{
  // Preserve the primary backend's broadcast semantics. The simulator has
  // no physical encoder reference and must not receive a maintenance write.
  primary_->setAllZeros(motor_ids);
}

void ShadowMotorBackend::storeParameters(std::uint8_t motor_id)
{
  primary_->storeParameters(motor_id);
}

void ShadowMotorBackend::sendMit(
    std::uint8_t motor_id,
    const JointCommand& command,
    const MotionLimits& limits)
{
  primary_->sendMit(motor_id, command, limits);
  shadowCall("sendMit", [&] { shadow_->sendMit(motor_id, command, limits); });
}

void ShadowMotorBackend::sendPositionVelocity(
    std::uint8_t motor_id, const JointCommand& command)
{
  primary_->sendPositionVelocity(motor_id, command);
  shadowCall("sendPositionVelocity", [&] {
    shadow_->sendPositionVelocity(motor_id, command);
  });
}

void ShadowMotorBackend::sendVelocity(
    std::uint8_t motor_id, const JointCommand& command)
{
  primary_->sendVelocity(motor_id, command);
  shadowCall("sendVelocity", [&] { shadow_->sendVelocity(motor_id, command); });
}

void ShadowMotorBackend::flushCommands()
{
  primary_->flushCommands();
  shadowCall("flushCommands", [&] { shadow_->flushCommands(); });
}

void ShadowMotorBackend::requestFeedback()
{
  primary_->requestFeedback();
  shadowCall("requestFeedback", [&] { shadow_->requestFeedback(); });
}

void ShadowMotorBackend::drainShadowFeedback() noexcept
{
  shadowCall("receiveFeedback", [&] {
    while (const auto sample =
               shadow_->receiveFeedback(std::chrono::milliseconds(0)))
      shadow_feedback_.insert_or_assign(sample->motor_id, *sample);
  });
}

void ShadowMotorBackend::logComparison(const MotionFeedback& primary)
{
  if (!comparison_log_) return;
  const auto shadow = shadow_feedback_.find(primary.motor_id);
  if (shadow == shadow_feedback_.end()) return;
  const auto elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - started_at_).count();
  const auto& simulated = shadow->second;
  comparison_log_ << std::setprecision(12)
      << elapsed << ',' << static_cast<int>(primary.motor_id) << ','
      << primary.position << ',' << simulated.position << ','
      << simulated.position - primary.position << ','
      << primary.velocity << ',' << simulated.velocity << ','
      << primary.torque << ',' << simulated.torque << ','
      << static_cast<int>(primary.status_code) << ','
      << static_cast<int>(simulated.status_code) << '\n';
}

std::optional<MotionFeedback> ShadowMotorBackend::receiveFeedback(
    std::chrono::milliseconds timeout)
{
  const auto primary = primary_->receiveFeedback(timeout);
  drainShadowFeedback();
  if (primary.has_value()) logComparison(*primary);
  return primary;
}

void ShadowMotorBackend::close() noexcept
{
  // Runtime shutdown and object destruction may both call close(). Mark the
  // diagnostic side inactive before closing so a repeated shutdown cannot
  // report a harmless "bridge is closed" as a new shadow failure.
  shadow_healthy_ = false;
  if (primary_) primary_->close();
  if (shadow_) shadow_->close();
  if (comparison_log_) comparison_log_.close();
}

}  // namespace wit::core
