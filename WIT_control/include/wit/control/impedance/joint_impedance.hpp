#pragma once

#include <cstddef>
#include <vector>

namespace wit::control {

// Selects where Kp*(qd-q)+Kd*(vd-v) is evaluated. Both modes use the same
// model feed-forward and desired state; only the execution boundary changes.
enum class JointPdExecution
{
  // Send qd, vd, Kp and Kd to a motor drive that implements five-parameter
  // impedance/MIT control. torque_ff contains model and auxiliary terms only.
  drive_side,
  // Evaluate PD on the host and send the complete result as torque_ff with
  // zero drive gains. This matches Panthera's host-side impedance example.
  host_side,
};

struct JointImpedanceConfig
{
  JointPdExecution pd_execution{JointPdExecution::drive_side};
  std::vector<double> kp;
  std::vector<double> kd;
  std::vector<double> torque_limits_nm;
};

struct JointImpedanceInput
{
  std::vector<double> position;
  std::vector<double> velocity;
  std::vector<double> target_position;
  std::vector<double> target_velocity;
  // Usually gravity(q), or full model feed-forward chosen by the caller.
  std::vector<double> model_feedforward_nm;
  // Friction, identified bias or another explicitly configured term.
  std::vector<double> auxiliary_feedforward_nm;
};

struct JointImpedanceOutput
{
  std::vector<double> target_position;
  std::vector<double> target_velocity;
  std::vector<double> kp;
  std::vector<double> kd;
  std::vector<double> torque_ff_nm;
  std::vector<double> pd_torque_nm;
  // Host estimate of gravity + auxiliary + PD after the configured limit.
  // In drive_side mode the motor still performs the final saturation.
  std::vector<double> estimated_total_torque_nm;
};

class JointImpedanceController final
{
 public:
  explicit JointImpedanceController(JointImpedanceConfig config);

  const JointImpedanceConfig& config() const noexcept;
  std::size_t size() const noexcept;
  JointImpedanceOutput compute(const JointImpedanceInput& input) const;

 private:
  JointImpedanceConfig config_;
};

}  // namespace wit::control
