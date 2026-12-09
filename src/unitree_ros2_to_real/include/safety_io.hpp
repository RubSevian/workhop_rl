/**
 * @file safety_io.hpp
 * @brief Safety io interfaces, state and value helpers.
 */
#pragma once
#include <array>
#include "sport_mode_status.hpp"
#include <chrono>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <string>
#include <vector>
#include <type_traits>
#include <unitree_go/msg/low_cmd.hpp>
#include <unitree_go/msg/low_state.hpp>

namespace sim2real {
using SafetyClock = std::chrono::steady_clock;
using SafetyTime = SafetyClock::time_point;
inline constexpr std::array<int,12> io_motor_to_policy{3,4,5,0,1,2,9,10,11,6,7,8};
inline constexpr std::array<const char*,12> policy_joint_names{
 "FL_hip","FL_thigh","FL_calf","FR_hip","FR_thigh","FR_calf",
 "RL_hip","RL_thigh","RL_calf","RR_hip","RR_thigh","RR_calf"};
inline constexpr uint16_t takeover_button_mask=(1U<<1)|(1U<<5)|(1U<<8); // L1+L2+A
/**
 * @brief Remote status state and value representation used by this component.
 */
struct RemoteStatus {
 float lx=0,rx=0,ly=0;
 bool remote_valid=false, takeover_hold_active=false, takeover_request_latched=false;
 double remote_age_ms=-1;
 uint16_t button_mask=0;
 std::string decoded_buttons;
};
/**
 * @brief Age-checked operator remote input with hold-to-run and stop interpretation.
 */
class RemoteSafety {
 public:
 /**
  * @brief Construct RemoteSafety from the supplied dependencies and initial configuration.
  * @param[in] hold_s Time value in seconds used for hold.
  * @param[in] stale_s Time value in seconds used for stale.
  */
 RemoteSafety(double hold_s=0.75, double stale_s=0.25);
 /**
  * @brief Validate and retain a newly received input while preserving ordering information.
  * @param[in] raw Raw value in the representation given by `std::span<const uint8_t> raw`.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return Current `valid_` value.
  */
 bool Receive(std::span<const uint8_t> raw, SafetyTime now);
 // Returns one edge only; a stale stream resets the hold but not the fired latch.
 /**
  * @brief Re-evaluate remote age and consume a fresh qualified held takeover chord once.
  *
  * @details Returns one edge only; a stale stream resets the hold but not the fired latch.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 bool Poll(SafetyTime now);
 /**
  * @brief Read status from the current stored state.
  * @return Current `status_` value.
  */
 const RemoteStatus& status() const { return status_; }
 private:
 double hold_s_, stale_s_;
 RemoteStatus status_;
 bool seen_=false, valid_=false, chord_=false, holding_=false, fired_=false;
 SafetyTime stamp_{}, hold_start_{};
};
/**
 * @brief Safety state states and diagnostic values.
 */
enum class SafetyState { DISARMED, TAKEOVER_REQUESTED, PRECHECK,
 SPORT_RELEASE_REQUIRED, SPORT_RELEASE_VERIFIED, HOLD_READY, RL_READY, FAULT_LATCHED };
/**
 * @brief Return the diagnostic label for the low-level safety state.
 * @param[in] state State snapshot consumed or populated by this operation; ownership is determined
 *   by the parameter qualifiers.
 * @return The formatted or selected text value defined by this operation.
 */
const char* StateName(SafetyState state);
/**
 * @brief Readiness facts required before physical control output can be admitted.
 */
struct SafetyReadiness {
 bool model_loaded=false, config_valid=false, lowstate_fresh=false, motor_state_valid=false;
 bool remote_fresh=false, arm_feedback_ready=false, arm_target_ready=false;
 bool transport_ready=false, explicit_output_enable=false, no_fault=true;
 /**
  * @brief Collect the currently unsatisfied readiness or authority conditions.
  * @return Current `out` value.
  */
 std::vector<std::string> Blockers() const;
};
/**
 * @brief Guarded physical-output state machine driven by readiness and stock-controller evidence.
 */
class SafetyFsm {
 public:
 /**
  * @brief Construct SafetyFsm from the supplied dependencies and initial configuration.
  * @param[in] sport_timeout_s Time value in seconds used for sport timeout.
  */
 explicit SafetyFsm(double sport_timeout_s=0.5);
 /**
  * @brief Replace the configured sport timeout.
  * @param[in] timeout_s Maximum permitted wait or age in seconds.
  */
 void SetSportTimeout(double timeout_s);
 /**
  * @brief Record takeover intent from DISARMED when no fault is latched.
  */
 void TakeoverRequest();
 /**
  * @brief Observe sport mode.
  * @param[in] mode Mode value in the representation given by `SportMode mode`.
  * @param[in] received Received value in the representation given by `SafetyTime received`.
  */
 void ObserveSportMode(SportMode mode, SafetyTime received);
 /**
  * @brief Latch the supplied failure and revoke the affected control authority.
  */
 void Fault();
 /**
  * @brief Return to DISARMED only when no fault is latched.
  */
 void Disarm();
 /**
  * @brief Update this episode from the supplied measurements and return its current decision.
  * @param[in] ready Ready exposing `no_fault`, `Blockers`, `explicit_output_enable`.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  */
 void Update(const SafetyReadiness& ready, SafetyTime now);
 /**
  * @brief Request RL operation only after all profile and freshness gates pass.
  * @param[in] ready Ready value in the representation given by `const SafetyReadiness& ready`.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 bool RequestRl(const SafetyReadiness& ready, SafetyTime now);
 /**
  * @brief Require a ready output phase, complete readiness and fresh verified Sport-release
  *   evidence.
  * @param[in] ready Ready exposing `Blockers`.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The result of
  *   `!fault_&&(state_==SafetyState::HOLD_READY||state_==SafetyState::RL_READY)&&r.Blockers().empty()&&Released(now)`.
  */
 bool AllowsOutput(const SafetyReadiness& ready, SafetyTime now) const;
 /**
  * @brief Collect the currently unsatisfied readiness or authority conditions.
  * @param[in] ready Ready exposing `Blockers`.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return Current `out` value.
  */
 std::vector<std::string> Blockers(const SafetyReadiness& ready, SafetyTime now) const;
 /**
  * @brief Read state from the current stored state.
  * @return Current `state_` value.
  */
 SafetyState state() const { return state_; }
 private:
 /**
  * @brief Require actually observed Sport RELEASED evidence within its original receipt-age limit.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The result of
  *   `sport_seen_&&sport_==SportMode::RELEASED&&FreshAge(now,sport_stamp_,sport_timeout_s_)`.
  */
 bool Released(SafetyTime now) const;
 double sport_timeout_s_;
 SafetyState state_=SafetyState::DISARMED;
 SportMode sport_=SportMode::UNKNOWN;
 bool sport_seen_=false, fault_=false;
 SafetyTime sport_stamp_{};
};
/**
 * @brief Low state rejection states and diagnostic values.
 */
enum class LowStateRejection : uint8_t {
 NONE, ARRAY_SIZE, NONFINITE_MOTOR, NONFINITE_QUATERNION, ZERO_QUATERNION, NONFINITE_GYRO
};
/**
 * @brief Convert a low-state validation rejection to its stable diagnostic string.
 * @param[in] reason Diagnostic reason identifying why the operation is rejected, stopped or
 *   invalidated.
 * @return The formatted or selected text value defined by this operation.
 */
const char* LowStateRejectionName(LowStateRejection reason);
/**
 * @brief Low state snapshot state and value representation used by this component.
 */
struct LowStateSnapshot {
 std::array<float,12> motor_q{}, motor_dq{}, policy_q{}, policy_dq{};
 std::array<float,4> quaternion_xyzw{};
 std::array<float,3> gyro{};
 bool valid=false;
 SafetyTime received{};
 LowStateRejection rejection=LowStateRejection::NONE;
};
static_assert(std::is_trivially_copyable_v<LowStateSnapshot>);
/**
 * @brief Validated low-state evidence with original receipt age and rejection diagnostics.
 */
class LowStateReader {
 public:
 /**
  * @brief Construct LowStateReader from the supplied dependencies and initial configuration.
  * @param[in] timeout_s Maximum permitted wait or age in seconds.
  */
 explicit LowStateReader(double timeout_s=0.5);
 /**
  * @brief Validate and retain a newly received input while preserving ordering information.
  * @param[in] msg Incoming middleware message or wire payload; fields are interpreted by this
  *   callback.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 bool Receive(const unitree_go::msg::LowState& msg, SafetyTime now);
 /**
  * @brief Check that the accepted measurement remains within its configured age limit.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The result of `snapshot_.valid&&FreshAge(now,snapshot_.received,timeout_s_)`.
  */
 bool Fresh(SafetyTime now) const;
 /**
  * @brief Report milliseconds since the original accepted low-state receipt, or -1 without a valid
  *   snapshot.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The result of
  *   `snapshot_.valid?std::chrono::duration<double,std::milli>(now-snapshot_.received).count():-1`.
  */
 double AgeMs(SafetyTime now) const;
 /**
  * @brief Copy the latest synchronized shadow-input evidence and report mutex acquisition time.
  * @return Current `snapshot_` value.
  */
 const LowStateSnapshot& snapshot() const { return snapshot_; }
 // Adopt an already validated receiver snapshot without changing its age.
 /**
  * @brief Adopt an already validated receiver snapshot without changing its age.
  * @param[in] snapshot Snapshot value in the representation given by `const LowStateSnapshot&
  *   snapshot`.
  */
 void AssignSnapshot(const LowStateSnapshot& snapshot) { snapshot_=snapshot; }
 /**
  * @brief Format low-state age, freshness, validation and retained motor/IMU evidence for
  *   inspection.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The result of `o.str()`.
  */
 std::string Diagnostic(SafetyTime now) const;
 private:
 double timeout_s_;
 LowStateSnapshot snapshot_;
};
// CRC input is the SDK's 812-byte little-endian native Go2 layout, NOT DDS CDR.
// Explicit offsets and zero padding avoid reading indeterminate C++ padding.
using LowCmdBytes = std::array<uint8_t,812>;
/**
 * @brief Serialize the native LowCmd packet layout used by CRC generation and transmission.
 * @param[in] cmd Cmd exposing `head`, `level_flag`, `frame_reserve`, `sn`, `version`.
 * @return Current `b` value.
 */
LowCmdBytes SerializeLowCmd(const unitree_go::msg::LowCmd& cmd);
/**
 * @brief Compute the protocol CRC over the native Go2 command payload.
 * @param[in] bytes Bytes value in the representation given by `std::span<const uint8_t> bytes`.
 * @return Current `crc` value.
 */
uint32_t Go2Crc(std::span<const uint8_t> bytes);
/**
 * @brief Build a leg command packet from the selected target, gains and current output policy.
 * @param[in] motor_q Motor q elements in the ordering required by the declared container type.
 * @param[in] motor_kp Motor kp elements in the ordering required by the declared container type.
 * @param[in] motor_kd Motor kd elements in the ordering required by the declared container type.
 * @return Current `cmd` value.
 */
unitree_go::msg::LowCmd MakeLowCmd(const std::array<float,12>& motor_q,
 const std::array<float,12>& motor_kp, const std::array<float,12>& motor_kd);
// Canonical passive packet: same layout/CRC and existing stop sentinels.
/**
 * @brief Canonical passive packet: same layout/CRC and existing stop sentinels.
 * @return Current `cmd` value.
 */
unitree_go::msg::LowCmd MakePassiveLowCmd();
/**
 * @brief Guarded actuator-packet send boundary with an explicit transport-readiness check.
 */
class ActuatorTransport {
 public:
 virtual ~ActuatorTransport()=default;
 /**
  * @brief Send the supplied command through this interface after its caller-side authority checks.
  * @param[in] cmd Cmd exposing `motor_cmd`.
  * @param[in] fsm Fsm exposing `AllowsOutput`.
  * @param[in] ready Ready value in the representation given by `const SafetyReadiness& ready`.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 bool Send(const unitree_go::msg::LowCmd& cmd, const SafetyFsm& fsm,
           const SafetyReadiness& ready, SafetyTime now);
 /**
  * @brief Evaluate the prerequisites required by this interface before accepting work.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 virtual bool Ready() const=0;
 protected:
 /**
  * @brief Dispatch an already admitted LowCmd packet through this concrete transport
  *   implementation.
  * @param[in] cmd Cmd value in the representation given by `const unitree_go::msg::LowCmd& cmd`.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 virtual bool Transmit(const unitree_go::msg::LowCmd& cmd)=0;
};
/**
 * @brief Mock actuator transport state and value representation used by this component.
 */
class MockActuatorTransport final : public ActuatorTransport {
 public:
 /**
  * @brief Evaluate the prerequisites required by this interface before accepting work.
  * @return The constant `true` required by this implementation.
  */
 bool Ready() const override { return true; }
 std::vector<unitree_go::msg::LowCmd> sent;
 protected:
 /**
  * @brief Dispatch an already admitted LowCmd packet through this concrete transport
  *   implementation.
  * @param[in] cmd Cmd value in the representation given by `const unitree_go::msg::LowCmd& cmd`.
  * @return The constant `true` required by this implementation.
  */
 bool Transmit(const unitree_go::msg::LowCmd& cmd) override { sent.push_back(cmd); return true; }
};
// The future ROS publisher is injected by the deployment owner. No publisher
// or DDS channel is constructed by this class or by the read-only executable.
/**
 * @brief ROS publisher adapter for admitted native LowCmd packets.
 */
class UnitreeLowCmdTransport final : public ActuatorTransport {
 public:
 using Sink=std::function<bool(const unitree_go::msg::LowCmd&)>;
 /**
  * @brief Construct UnitreeLowCmdTransport from the supplied dependencies and initial
  *   configuration.
  * @param[in] sink Packet sink callable moved into the LowCmd transport. Initializes `sink_`.
  */
 explicit UnitreeLowCmdTransport(Sink sink) : sink_(std::move(sink)) {}
 /**
  * @brief Evaluate the prerequisites required by this interface before accepting work.
  * @return The result of `static_cast<bool>(sink_)`.
  */
 bool Ready() const override { return static_cast<bool>(sink_); }
 protected:
 /**
  * @brief Dispatch an already admitted LowCmd packet through this concrete transport
  *   implementation.
  * @param[in] cmd Cmd value in the representation given by `const unitree_go::msg::LowCmd& cmd`.
  * @return The result of `sink_(cmd)`.
  */
 bool Transmit(const unitree_go::msg::LowCmd& cmd) override { return sink_(cmd); }
 private:
 Sink sink_;
};
} // namespace sim2real
