/**
 * @file rars_auto_home.hpp
 * @brief Rars auto home interfaces, state and value helpers.
 */
#pragma once
#include "rars_arm.hpp"
#include <chrono>
#include <optional>
#include <string>
#include <limits>
#include <functional>
#include <vector>
namespace sim2real {
using ArmClock = std::chrono::steady_clock;
using ArmTime = ArmClock::time_point;
/**
 * @brief Configuration of arm HOME targets, command cadence and evidence-age limits.
 */
struct AutoHomeConfig {
 bool enabled=false,emergency_disable_validated=false,emergency_disable_enabled=false;
 double startup_delay_s=10, command_rate_hz=100;
 double feedback_timeout_s=.25, target_timeout_s=.25, home_tolerance_rad=.15;
 double connect_retry_s=1, enable_feedback_grace_s=1;
 rars_arm::RarsArm::MotorValues home_target{};
};
// Deliberately has no zero/calibration mutation API.
/**
 * @brief Arm transport boundary without zero-setting or calibration mutation methods.
 */
class AutoHomeTransport {
 public:
 virtual ~AutoHomeTransport()=default;
 /**
  * @brief Open the configured arm transport and start its feedback receiver without enabling
  *   motors.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 virtual bool Connect()=0;
 /**
  * @brief Request motor enable through the owning arm transport.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 virtual bool Enable()=0;
 /**
  * @brief Read disable from the current stored state.
  * @return The constant `false` required by this implementation.
  */
 virtual bool Disable(){return false;}
 /**
  * @brief Send the supplied command through this interface after its caller-side authority checks.
  * @param[in] target Target value or geometry evaluated by this operation; frame and ordering
  *   follow the declared type.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 virtual bool Send(const rars_arm::RarsArm::MotorValues& target)=0;
 /// Same steady-clock boundary used by the SDK feedback watchdog.
 virtual std::optional<ArmTime> ControlStreamStartedAt() const=0;
 /**
  * @brief Send arm targets with the explicitly supplied control gains through the transport
  *   boundary.
  * @param[in] q Joint or motor position values in radians, in the order and coordinates declared by
  *   the interface.
  * @return The result of `Send(q)`.
  */
 virtual bool SendConfigured(const rars_arm::RarsArm::MotorValues& q,
  const rars_arm::RarsArm::MotorValues&,const rars_arm::RarsArm::MotorValues&,
  const rars_arm::RarsArm::MotorValues&){return Send(q);}
 // Refresh communication even without a new frame and sample the clock after reading.
 /**
  * @brief Refresh communication even without a new frame and sample the clock after reading.
  * @param[out] feedback Joint measurements and the sequence/receipt time of the same accepted
  *   serial frame.
  * @param[out] communication Communication/watchdog evidence returned by the transport, with its
  *   original feedback age.
  * @param[out] observed_at Output host-steady-clock time sampled after the transport read.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 virtual bool Read(rars_arm::JointFeedback& feedback, rars_arm::CommunicationStatus& communication,
                   ArmTime& observed_at)=0;
 /**
  * @brief Copy retained connection, feedback-age, watchdog and enable diagnostics from the
  *   transport.
  * @return The `rars_arm::CommunicationStatus` result computed from the accepted input values.
  */
 virtual rars_arm::CommunicationStatus Status() const=0;
 /**
  * @brief Read the most recent transport-operation diagnostic.
  * @return The formatted or selected text value defined by this operation.
  */
 virtual std::string Error() const=0;
};
// Diagnostic records only; previous entries do not gate a new owner session.
/**
 * @brief Diagnostic journal interface for enable attempts and arm faults.
 */
class AutoHomeJournal {
 public:
 virtual ~AutoHomeJournal()=default;
 /**
  * @brief Record enable attempt.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 virtual bool RecordEnableAttempt()=0;
 /**
  * @brief Record fault.
  * @param[in] reason Diagnostic reason identifying why the operation is rejected, stopped or
  *   invalidated.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 virtual bool RecordFault(const std::string& reason)=0;
};
/**
 * @brief File-backed arm diagnostics tagged with the current boot identity.
 */
class FileAutoHomeJournal final:public AutoHomeJournal {
 public:
 /**
  * @brief Construct FileAutoHomeJournal from the supplied dependencies and initial configuration.
  * @param[in] path Path geometry or filesystem path handled by this operation, as identified by its
  *   declared type.
  * @param[in] boot_id Boot identity retained with the file-backed AUTO HOME journal. Initializes
  *   `boot_id_`.
  */
 FileAutoHomeJournal(std::string path,std::string boot_id);
 /**
  * @brief Read record enable attempt from the current stored state.
  * @return The result of `Save("ENABLE_ATTEMPT\n"+boot_id_+"\n")`.
  */
 bool RecordEnableAttempt() override;
 /**
  * @brief Record fault.
  * @param[in] reason Diagnostic reason identifying why the operation is rejected, stopped or
  *   invalidated.
  * @return The result of `Save("FAULT\n"+boot_id_+"\n"+reason+"\n")`.
  */
 bool RecordFault(const std::string& reason) override;
 private:
 /**
  * @brief Atomically replace the arm journal with file/directory fsync and clean up failed
  *   temporary writes.
  * @param[in] value Value text used by this operation.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 bool Save(const std::string& value);
 std::string path_,boot_id_;
};
/**
 * @brief Auto home state states and diagnostic values.
 */
enum class AutoHomeState { READ_ONLY, WAIT_DEVICE, WAIT_COMMUNICATION, STARTUP_DELAY, HOLD_HOME, FAULT_LATCHED, PLANNED_DISABLED, PLANNED_DISABLE_FAILED };
/**
 * @brief Return a stable arm HOME/disable state label, or UNKNOWN for an unrecognized value.
 * @param[in] state State snapshot consumed or populated by this operation; ownership is determined
 *   by the parameter qualifiers.
 * @return The formatted or selected text value defined by this operation.
 */
const char* AutoHomeStateName(AutoHomeState state);
/**
 * @brief Measured arm state, original feedback timestamps and current HOME/disable readiness.
 */
struct AutoHomeStatus {
 /**
  * @brief Construct AutoHomeStatus from the supplied dependencies and initial configuration.
  */
 AutoHomeStatus(){joints.position.fill(std::numeric_limits<float>::quiet_NaN());joints.velocity.fill(std::numeric_limits<float>::quiet_NaN());home_error.fill(std::numeric_limits<float>::quiet_NaN());}
 AutoHomeState state=AutoHomeState::READ_ONLY;
 rars_arm::JointState joints;
 rars_arm::CommunicationStatus communication;
 rars_arm::RarsArm::MotorValues home_error{};
 bool feedback_ready=false,motors_enabled=false,target_fresh=false,arm_home_ready=false,enable_attempted=false;
 double feedback_age_s=-1,target_age_s=-1;
 uint64_t successful_sends=0;double last_send_gap_ms=0,max_send_gap_ms=0;
 std::optional<ArmTime> first_accepted_stamp;
 std::optional<ArmTime> feedback_stamp,accepted_stamp;
 uint64_t feedback_sequence=0;
 std::string last_error;
};
/**
 * @brief Measured arm-startup/HOME and coordinated-disable state machine over one transport owner.
 */
class AutoHomeController {
 public:
 /**
  * @brief Construct AutoHomeController from the supplied dependencies and initial configuration.
  * @param[in] config AUTO HOME configuration moved into the controller. Initializes `config_`.
  * @param transport Transport interface retained by reference for arm operations. Initializes
  *   `transport_`.
  * @param journal Journal interface retained by reference for AUTO HOME evidence. Initializes
  *   `journal_`.
  */
 AutoHomeController(AutoHomeConfig config,AutoHomeTransport& transport,AutoHomeJournal& journal);
 // command_timer_tick is true only for the external configured-rate timer.
 // Other callers retain the internal rate limiter. Never replay missed slots.
 /**
  * @brief command_timer_tick is true only for the external configured-rate timer.
  *
  * @details command_timer_tick is true only for the external configured-rate timer. Other callers
  *   retain the internal rate limiter. Never replay missed slots.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @param[in] connect_allowed Whether this caller currently permits opening or retrying the device
  *   connection.
  * @param[in] command_timer_tick True only for a tick from the configured command-rate timer;
  *   missed slots are not replayed.
  */
 void Tick(ArmTime now,bool connect_allowed=true,bool command_timer_tick=false);
 /**
  * @brief Read status from the current stored state.
  * @return Current `status_` value.
  */
 const AutoHomeStatus& status() const {return status_;}
 /**
  * @brief Read config from the current stored state.
  * @return Current `config_` value.
  */
 const AutoHomeConfig& config() const {return config_;}
 /**
  * @brief Latch the supplied failure and revoke the affected control authority.
  * @param[in] reason Diagnostic reason identifying why the operation is rejected, stopped or
  *   invalidated.
  */
 void Fault(const std::string& reason);
 /**
  * @brief Request measured HOME through the existing arm owner without resetting calibration.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 bool ReturnHome(ArmTime now);
 /**
  * @brief Attempt the configured, validated emergency-disable path at most once.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 bool EmergencyDisable();
 /**
  * @brief Attempt planned motor disable only with explicit stop authorization.
  * @param[in] stop_authorized Explicit authorization from the coordinated stop path to attempt
  *   motor disable.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 bool PlannedDisable(bool stop_authorized, ArmTime now=ArmClock::now());
 /**
  * @brief Check fresh motor feedback for physical confirmation of planned disable.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 bool planned_disable_physically_confirmed() const;
 /**
  * @brief Read planned disable attempted from the current stored state.
  * @return Current `planned_disable_attempted_` value.
  */
 bool planned_disable_attempted() const {return planned_disable_attempted_;}
 /**
  * @brief Read planned disable accepted from the current stored state.
  * @return Current `planned_disable_accepted_` value.
  */
 bool planned_disable_accepted() const {return planned_disable_accepted_;}
 // The existing owner remains the only sender. A mission provider may change
 // targets only after full, fresh feedback; it never enables/re-enables motors.
 /**
  * @brief Command state and value representation used by this component.
  */
 struct Command {rars_arm::RarsArm::MotorValues q{},kp{},kd{},torque{};};
 // nullopt leaves the original startup HOME sender and SDK gains in control.
 using Provider=std::function<std::optional<Command>(ArmTime,const AutoHomeStatus&)>;
 /**
  * @brief Install the mission target provider while retaining this owner as the only sender.
  * @param[in] provider Provider value in the representation given by `Provider provider`.
  */
 void SetMissionProvider(Provider provider){provider_=std::move(provider);}
 /**
  * @brief Read accepted target from the current stored state.
  * @return Current `accepted_target_` value.
  */
 const rars_arm::RarsArm::MotorValues& accepted_target()const{return accepted_target_;}
 private:
 /**
  * @brief Update cached input evidence without granting authority from an old receipt.
  * @param now Current control time; use the same monotonic clock domain as the retained timestamps.
  */
 void Observe(ArmTime& now);
 /**
  * @brief Clear feedback readiness and its retained measurement evidence.
  */
 void ClearFeedback();
 /**
  * @brief Check the accepted arm feedback for identity, motor-state and communication validity.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 bool UsableFeedback() const;
 AutoHomeConfig config_;AutoHomeTransport& transport_;AutoHomeJournal& journal_;
 AutoHomeStatus status_;
 std::optional<ArmTime> countdown_,enable_started_at_,next_send_;
 ArmTime next_connect_{};
 bool have_usable_feedback_=false,emergency_disable_attempted_=false,emergency_disable_accepted_=false;
 bool planned_disable_attempted_=false,planned_disable_accepted_=false;
 std::optional<ArmTime> planned_disable_at_;
 Provider provider_;
 rars_arm::RarsArm::MotorValues accepted_target_{};
};
} // namespace sim2real
