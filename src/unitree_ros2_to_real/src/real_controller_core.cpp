/**
 * @file real_controller_core.cpp
 * @brief Real controller core component implementation and executable support.
 */
#include "real_controller_core.hpp"
#include "policy_tensor_io.hpp"
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <stdexcept>

namespace sim2real {
namespace {
/**
 * @brief Copy exactly twelve finite one-dimensional tensor values into a leg-value array.
 * @param[in] t T exposing `dim`, `numel`.
 * @return Current `a` value.
 * @throws std::runtime_error when its explicit validation or runtime guard fails.
 */
Legs Array(const torch::Tensor& t) {
  if (t.dim()!=1 || t.numel()!=12 || !torch::isfinite(t).all().item<bool>())
    throw std::runtime_error("Expected twelve finite leg values");
  Legs a{}; for(int i=0;i<12;++i) a[i]=t[i].item<float>(); return a;
}
/**
 * @brief Load a named finite strictly positive scalar from YAML.
 * @param[in] root Graph node used as root in the connectivity or route calculation.
 * @param[in] name Name text used by this operation.
 * @return Current `v` value.
 * @throws std::runtime_error when its explicit validation or runtime guard fails.
 */
float Positive(const YAML::Node& root, const char* name) {
  float v=root[name].as<float>();
  if(!std::isfinite(v) || v<=0) throw std::runtime_error(std::string("Invalid ")+name);
  return v;
}
}
/**
 * @brief Reorder policy-joint values into the configured motor order.
 * @param[in] p P value in the representation given by `const Legs& p`.
 * @return Current `m` value.
 */
Legs PolicyToMotor(const Legs& p) { Legs m{}; for(int i=0;i<12;++i) m[i]=p[motor_to_policy[i]]; return m; }
/**
 * @brief Reorder motor-joint measurements into the policy observation order.
 * @param[in] m M value in the representation given by `const Legs& m`.
 * @return Current `p` value.
 */
Legs MotorToPolicy(const Legs& m) { Legs p{}; for(int i=0;i<12;++i) p[motor_to_policy[i]]=m[i]; return p; }
/**
 * @brief Load and validate the configured model or data before making it available for use.
 * @param[in] config Configuration defining this instance limits, timing and transport behavior.
 * @param[in] policy Policy text used by this operation.
 * @throws std::runtime_error when its explicit validation or runtime guard fails.
 * @throws std::runtime_error when its explicit validation or runtime guard fails.
 * @throws std::runtime_error when its explicit validation or runtime guard fails.
 */
void RealControllerCore::Load(const std::string& config, const std::string& policy) {
  loaded_=false; mode_=Mode::DISARMED; safety_.Disarm();
  if(config.empty() || policy.empty() || !std::filesystem::is_regular_file(config) ||
     !std::filesystem::is_regular_file(policy)) throw std::runtime_error("Explicit existing config_path and model_path required");
  const auto yaml=YAML::LoadFile(config);
  if(yaml["go2_rars01"]["observation_layout"].as<std::string>()!="go2_rars01_unified_v1")
    throw std::runtime_error("Real controller requires unified configuration");
  const auto d=yaml["real_deployment"];
  if(d["enable_actuator_output"].as<bool>()) throw std::runtime_error("R2 read-only profile forbids actuator output");
  if(d["control_period_ms"].as<int>()!=20) throw std::runtime_error("Policy requires 20 ms");
  duration_=Positive(d,"stand_duration_sec"); hold_duration_=Positive(d,"hold_transition_sec");
  for(const auto* name:{"cmd_vel_timeout_sec","low_state_timeout_sec","arm_state_timeout_sec"}) Positive(d,name);
  if(!d["safety"]["startup_disarmed"].as<bool>() || d["safety"]["actuator_output_default"].as<bool>() ||
     !d["sport_mode"]["require_release_verified"].as<bool>() ||
     d["remote"]["takeover_chord"].as<std::vector<std::string>>() != std::vector<std::string>{"L1","L2","A"} ||
     d["remote"]["emergency_chord"].size()!=0 ||
     !d["rars01"]["zero_calibration_operator_verified"].as<bool>() ||
     d["rars01"]["zero_calibration_source"].as<std::string>()!="sdk_gui_operator_saved" ||
     d["rars01"]["per_joint_freshness_proven"].as<bool>())
    throw std::runtime_error("R2 deployment invariants violated");
  Positive(d["remote"],"takeover_hold_s"); Positive(d["remote"],"stale_timeout_s");
  Positive(d["lowstate"],"stale_timeout_s");
  Positive(d["rars01"],"feedback_timeout_s"); Positive(d["rars01"],"target_timeout_s");
  safety_.SetSportTimeout(Positive(d["sport_mode"],"observation_timeout_s"));
  if(d["low_state_timeout_sec"].as<double>()!=d["lowstate"]["stale_timeout_s"].as<double>() ||
     d["arm_state_timeout_sec"].as<double>()!=d["rars01"]["feedback_timeout_s"].as<double>())
    throw std::runtime_error("Flat R1 and nested R2 feedback timeouts disagree");
  agent_.ReadYaml("go2_rars01",config);
  if(!agent_.Load_Model(policy)) throw std::runtime_error("TorchScript model loading failed");
  loaded_=true;
}
/**
 * @brief Replace the configured measured legs.
 * @param[in] q Joint or motor position values in radians, in the order and coordinates declared by
 *   the interface.
 * @param[in] dq Joint or motor angular velocities in rad/s in the declared motor order.
 * @throws std::runtime_error when its explicit validation or runtime guard fails.
 */
void RealControllerCore::SetMeasuredLegs(const Legs& q, const Legs& dq) {
  auto p=MotorToPolicy(q); auto v=MotorToPolicy(dq);
  for(int i=0;i<12;++i) if(!std::isfinite(p[i]) || !std::isfinite(v[i])) throw std::runtime_error("Nonfinite leg feedback");
  CopyPolicyInput(agent_.obs.dof_pos,p);
  CopyPolicyInput(agent_.obs.dof_vel,v);
}
/**
 * @brief Request mode.
 * @param[in] next Next value checked against `Mode`.
 * @param[in] r R exposing `All`.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
bool RealControllerCore::RequestMode(Mode next, const Readiness& r) {
  if(next==Mode::DISARMED) { safety_.Disarm(); if(mode_!=Mode::FAULT) mode_=next; return mode_==next; }
  if(next==Mode::FAULT) { mode_=next; safety_.Fault(); return true; }
  if(mode_==Mode::FAULT || !loaded_ || !r.All()) return false;
  if(next==Mode::RL && mode_!=Mode::HOLD) return false;
  if(next==Mode::RL) agent_.ResetPolicyState(); // measurements applied before transition
  if(next==Mode::STAND || next==Mode::HOLD_TRANSITION) transition_start_=Array(agent_.obs.dof_pos);
  mode_=next; return true;
}
/**
 * @brief Convert policy-order targets, selected gains and torque limits into hardware motor order.
 * @param[in] q Joint or motor position values in radians, in the order and coordinates declared by
 *   the interface.
 * @param[in] rl Whether rl is selected for this operation.
 * @return The `Targets` result computed from the accepted input values.
 */
Targets RealControllerCore::MapTargets(const Legs& q, bool rl) const {
  return {PolicyToMotor(q), PolicyToMotor(Array(rl?agent_.params.rl_kp:agent_.params.fixed_kp)),
          PolicyToMotor(Array(rl?agent_.params.rl_kd:agent_.params.fixed_kd)),
          PolicyToMotor(Array(agent_.params.torque_limits))};
}
/**
 * @brief Advance the current control state using the supplied time and accepted input evidence.
 * @param[in] elapsed Elapsed value in the representation given by `float elapsed`.
 * @return The available value, or an empty optional when the required result is not available.
 * @throws std::runtime_error when its explicit validation or runtime guard fails.
 */
std::optional<Targets> RealControllerCore::Tick(float elapsed) {
  if(mode_==Mode::DISARMED || mode_==Mode::FAULT || !loaded_) return std::nullopt;
  if(!std::isfinite(elapsed) || elapsed<0) throw std::runtime_error("Invalid transition time");
  torch::InferenceMode inference;
  if(mode_==Mode::RL) return MapTargets(Array(agent_.Act()),true);
  auto q=Array(agent_.params.default_dof_pos);
  if(mode_==Mode::STAND || mode_==Mode::HOLD_TRANSITION) {
    const float rate=std::clamp(elapsed/(mode_==Mode::STAND?duration_:hold_duration_),0.0F,1.0F);
    for(int i=0;i<12;++i) q[i]=transition_start_[i]*(1-rate)+q[i]*rate;
    if(rate==1) mode_=Mode::HOLD;
  }
  return MapTargets(q,false);
}
}  // namespace sim2real

namespace sim2real {
/**
 * @brief Replace the configured arm from bridge.
 * @param bridge Bridge exposing `Poll`.
 * @param[in] now Current control time; use the same monotonic clock domain as the retained
 *   timestamps.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
bool RealControllerCore::SetArmFromBridge(RarsBridge& bridge, SafetyTime now) {
 const auto& state=bridge.Poll(now);
 if(!state.feedback_ready || !state.target_ready || !state.target) return false;
 agent_.obs.arm_pos=torch::tensor(std::vector<float>(state.q.begin(),state.q.end()));
 agent_.obs.arm_vel=torch::tensor(std::vector<float>(state.dq.begin(),state.dq.end()));
 agent_.obs.arm_target=torch::tensor(std::vector<float>(state.target->q.begin(),state.target->q.end()));
 return true;
}
} // namespace sim2real

namespace sim2real {
/**
 * @brief Generate and transmit leg targets only after transport and safety admission.
 * @param transport Transport exposing `Ready`, `Send`.
 * @param[in] readiness Readiness value in the representation given by `const SafetyReadiness&
 *   readiness`.
 * @param[in] now Current control time; use the same monotonic clock domain as the retained
 *   timestamps.
 * @param[in] elapsed_sec Elapsed sec value in the representation given by `float elapsed_sec`.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
bool RealControllerCore::SendTargets(ActuatorTransport& transport, const SafetyReadiness& readiness,
                                    SafetyTime now, float elapsed_sec) {
 if(!loaded_ || mode_==Mode::DISARMED || mode_==Mode::FAULT ||
    !transport.Ready() || !safety_.AllowsOutput(readiness,now)) return false;
 const auto targets=Tick(elapsed_sec);
 return targets && transport.Send(MakeLowCmd(targets->q,targets->kp,targets->kd),safety_,readiness,now);
}
} // namespace sim2real
