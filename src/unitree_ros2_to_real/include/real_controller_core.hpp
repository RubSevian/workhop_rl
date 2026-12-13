/**
 * @file real_controller_core.hpp
 * @brief Real controller core interfaces, state and value helpers.
 */
#pragma once
#include "rl_agent.h"
#include "safety_io.hpp"
#include "rars_bridge.hpp"
#include <array>
#include <optional>

namespace sim2real {
using Legs = std::array<float, 12>;
inline constexpr std::array<int, 12> motor_to_policy{3,4,5,0,1,2,9,10,11,6,7,8};
/**
 * @brief Reorder policy-joint values into the configured motor order.
 * @param[in] policy Policy value in the representation given by `const Legs& policy`.
 * @return Current `m` value.
 */
Legs PolicyToMotor(const Legs& policy);
/**
 * @brief Reorder motor-joint measurements into the policy observation order.
 * @param[in] motor Motor value in the representation given by `const Legs& motor`.
 * @return Current `p` value.
 */
Legs MotorToPolicy(const Legs& motor);
/**
 * @brief Mode states and diagnostic values.
 */
enum class Mode { DISARMED, STAND, HOLD, RL, HOLD_TRANSITION, FAULT };
/**
 * @brief Readiness state and value representation used by this component.
 */
struct Readiness {
  bool model_loaded = false;
  bool low_state_fresh = false;
  bool arm_state_fresh = false;
  bool ownership_verified = false;
  /**
   * @brief Read all from the current stored state.
   * @return The result of `model_loaded && low_state_fresh && arm_state_fresh &&
   *   ownership_verified`.
   */
  bool All() const { return model_loaded && low_state_fresh && arm_state_fresh && ownership_verified; }
};
// Gate is independent of computation. R1 has no actuator transport.
/**
 * @brief Output gate state and value representation used by this component.
 */
class OutputGate {
 public:
  /**
   * @brief Require this output gate to be armed, fault-free and fully ready.
   * @param[in] r R exposing `All`.
   * @return The result of `armed_ && !fault_ && r.All()`.
   */
  bool Allows(const Readiness& r) const { return armed_ && !fault_ && r.All(); }
  /**
   * @brief Arm the local output gate only when readiness is complete and no fault is latched.
   * @param[in] r R exposing `All`.
   * @return Current `armed_` value.
   */
  bool Arm(const Readiness& r) { armed_ = !fault_ && r.All(); return armed_; }
  /**
   * @brief Clear local actuator-output admission until readiness is explicitly armed again.
   */
  void Disarm() { armed_ = false; }
  /**
   * @brief Latch the supplied failure and revoke the affected control authority.
   */
  void Fault() { fault_ = true; Disarm(); }
 private:
  bool armed_ = false;
  bool fault_ = false;
};
/**
 * @brief Targets state and value representation used by this component.
 */
struct Targets { Legs q{}, kp{}, kd{}, torque_limits{}; };
// Transport-free controller: no ROS/DDS, SDK, serial, LowCmd or CRC.
/**
 * @brief Policy observation/target core with mechanical limits and explicit output gating.
 */
class RealControllerCore {
 public:
  /**
   * @brief Load and validate the configured model or data before making it available for use.
   * @param[in] config Configuration defining this instance limits, timing and transport behavior.
   * @param[in] policy Policy text used by this operation.
   */
  void Load(const std::string& config, const std::string& policy);
  /**
   * @brief Request mode.
   * @param[in] mode Mode value checked against `Mode`.
   * @param[in] readiness Readiness exposing `All`.
   * @return True when the documented check or admission condition holds; false otherwise.
   */
  bool RequestMode(Mode mode, const Readiness& readiness);
  /**
   * @brief Advance the current control state using the supplied time and accepted input evidence.
   * @param[in] elapsed_sec Elapsed sec value in the representation given by `float elapsed_sec`.
   * @return The available value, or an empty optional when the required result is not available.
   */
  std::optional<Targets> Tick(float elapsed_sec);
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
  bool SendTargets(ActuatorTransport& transport, const SafetyReadiness& readiness,
                   SafetyTime now, float elapsed_sec);
  /**
   * @brief Read mode from the current stored state.
   * @return Current `mode_` value.
   */
  Mode mode() const { return mode_; }
  /**
   * @brief Read loaded from the current stored state.
   * @return Current `loaded_` value.
   */
  bool loaded() const { return loaded_; }
  /**
   * @brief Read safety from the current stored state.
   * @return Current `safety_` value.
   */
  SafetyFsm& safety() { return safety_; }
  /**
   * @brief Read agent from the current stored state.
   * @return Current `agent_` value.
   */
  Agent& agent() { return agent_; }
  /**
   * @brief Replace the configured arm from bridge.
   * @param bridge Bridge exposing `Poll`.
   * @param[in] now Current control time; use the same monotonic clock domain as the retained
   *   timestamps.
   * @return True when the documented check or admission condition holds; false otherwise.
   */
  bool SetArmFromBridge(RarsBridge& bridge, SafetyTime now);
  /**
   * @brief Replace the configured measured legs.
   * @param[in] q Joint or motor position values in radians, in the order and coordinates declared
   *   by the interface.
   * @param[in] dq Joint or motor angular velocities in rad/s in the declared motor order.
   */
  void SetMeasuredLegs(const Legs& q, const Legs& dq);
 private:
  /**
   * @brief Convert policy-order targets, selected gains and torque limits into hardware motor
   *   order.
   * @param[in] q Joint or motor position values in radians, in the order and coordinates declared
   *   by the interface.
   * @param[in] rl Whether rl is selected for this operation.
   * @return The `Targets` result computed from the accepted input values.
   */
  Targets MapTargets(const Legs& q, bool rl) const;
  SafetyFsm safety_;
  Agent agent_;
  Mode mode_ = Mode::DISARMED;
  bool loaded_ = false;
  Legs transition_start_{};
  float duration_ = 8.0F;
  float hold_duration_ = 1.0F;
};
}  // namespace sim2real
