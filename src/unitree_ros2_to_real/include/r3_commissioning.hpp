/**
 * @file r3_commissioning.hpp
 * @brief R3 commissioning interfaces, state and value helpers.
 */
#pragma once
#include <cmath>
#include <stdexcept>
#include "safety_io.hpp"
#include "system_state.hpp"
#include "system_readiness.hpp"
#include <yaml-cpp/yaml.h>
namespace sim2real {
/**
 * @brief R3 state states and diagnostic values.
 */
enum class R3State { STOCK,DISARMED,TAKEOVER_REQUESTED,PRECHECK,SPORT_RELEASE_REQUIRED,
 SPORT_RELEASE_VERIFIED,LOW_LEVEL_ARMED,HOLD_CURRENT,STAND_TRANSITION,HOLDING,
 RL_ZERO,RL_ACTIVE,CONTROLLED_ABORT,LIE_DOWN_TRANSITION,OUTPUT_STOPPING,RETURN_TO_STOCK,
 FAULT_LATCHED,EMERGENCY_DAMP };
/**
 * @brief Return the diagnostic label for a commissioning state, or UNKNOWN for an unrecognized
 *   value.
 * @param[in] state State snapshot consumed or populated by this operation; ownership is determined
 *   by the parameter qualifiers.
 * @return The formatted or selected text value defined by this operation.
 */
const char* R3StateName(R3State state);
/**
 * @brief R3 profile state and value representation used by this component.
 */
struct R3Profile {
 std::array<float,12> stand{},kp{},kd{},rl_kp{},rl_kd{};
 std::optional<std::array<float,12>> lie_down;
 std::optional<std::array<float,12>> emergency_kd;
 bool require_arm_home_ready=true;
 bool sport_startup_only=false;
 bool policy_timing_reviewed=false;
 bool gate0_verified=false, mapping_verified=false, emergency_validated=false;
 bool remote_chords_verified=false, robot_supported=false, lie_down_validated=false;
 bool controlled_stop_lie_down_trial=false,failed_arm_pd_stop_enabled=false;
 std::string emergency_evidence;
 double capture_hold_s=.02,stand_s=8,hold_s=1,lie_down_s=8,sport_timeout_s=.5,command_timeout_s=.25;
 double lowstate_timeout_s=.5,remote_timeout_s=.25,arm_timeout_s=.25;
 // Production values come from commissioning YAML, frozen for one process.
 double policy_observation_timeout_s=.04;
 double policy_result_timeout_s=.04,policy_inference_timeout_s=.04;
 double zero_policy_handoff_timeout_s=.04,pd_handoff_lowstate_timeout_s=.04;
 double mission_timeout_s=.5,graph_timeout_s=.5,trace_io_period_s=.02;
 double passive_timeout_s=.10,policy_deadline_ms=20;
 size_t passive_packet_limit=10;
 int policy_period_ms=20,port_period_ms=10,status_period_ms=100;
 int sdk_query_period_ms=100,sdk_query_timeout_ms=2000,sdk_release_timeout_ms=8000;
 double lowcmd_discovery_timeout_s=20,lowcmd_clear_duration_s=.5;
 std::optional<std::array<double,3>> remote_stick_bounds;
 std::optional<std::array<double,3>> navigation_bounds;
 /**
  * @brief Read required navigation velocity limits, rejecting a missing profile section.
  * @return The result of `*navigation_bounds`.
  * @throws std::invalid_argument when its explicit validation or runtime guard fails.
  */
 std::array<double,3> NavigationBounds() const {if(!navigation_bounds)throw std::invalid_argument("Missing motion_limits.full_navigation_mission");return *navigation_bounds;}
 /**
  * @brief Read required remote-control velocity limits, rejecting a missing profile section.
  * @return The result of `*remote_stick_bounds`.
  * @throws std::invalid_argument when its explicit validation or runtime guard fails.
  */
 std::array<double,3> RemoteBounds() const {if(!remote_stick_bounds)throw std::invalid_argument("Missing motion_limits.remote_rl");return *remote_stick_bounds;}
 double remote_deadband=0.;
 double q_capture_tolerance=.01;
 double arm_home_timeout_s=10,arm_home_settle_s=.2,lie_down_timeout_s=12,lie_down_tolerance=.15,lie_down_settle_s=.2;
 int deadline_burst_limit=3;
};
/**
 * @brief Load r3 profile.
 * @param[in] yaml Graph node used as yaml in the connectivity or route calculation.
 * @return Current `p` value.
 */
R3Profile LoadR3Profile(const YAML::Node& yaml);
/**
 * @brief Map valid remote sticks through deadband and configured forward/lateral/yaw bounds.
 * @param[in] remote Remote exposing `remote_valid`, `ly`, `rx`, `lx`.
 * @param[in] profile Profile exposing `remote_deadband`, `RemoteBounds`.
 * @return The result of
 *   `std::isfinite(v)&&std::abs(v)>p.remote_deadband?std::clamp(v,-1.,1.)*limit:0.`.
 */
std::array<double,3> RemoteStickCommand(const RemoteStatus& remote,const R3Profile& profile);
/**
 * @brief R3 inputs state and value representation used by this component.
 */
struct R3Inputs {
 SafetyReadiness ready;
 std::array<float,12> measured_q{};
 SportMode sport=SportMode::UNKNOWN;
 SafetyTime sport_stamp{},lowstate_stamp{},remote_stamp{},arm_stamp{},target_stamp{};
 bool arm_static_hold=false,arm_home_ready=false;
 bool arm_control_ready=false,navigation_ready=false,perception_ready=false,arm_emergency_validated=false;
 bool own_output_healthy=false;
 bool arm_fault_confirmed=false;
};
/**
 * @brief R3 reply state and value representation used by this component.
 */
struct R3Reply { bool success=false;std::string message; };
/**
 * @brief Low cmd wait result states and diagnostic values.
 */
enum class LowCmdWaitResult { WAITING, CLEAR, TIMEOUT };
// Bounded graph settling after verified Sport release; never creates output.
/**
 * @brief Low cmd discovery wait state and value representation used by this component.
 */
class LowCmdDiscoveryWait {
 public:
 /**
  * @brief Construct LowCmdDiscoveryWait from the supplied dependencies and initial configuration.
  * @param[in] timeout_s Maximum permitted wait or age in seconds.
  * @param[in] clear_s Time value in seconds used for clear.
  */
 LowCmdDiscoveryWait(double timeout_s,double clear_s);
 /**
  * @brief Update this episode from the supplied measurements and return its current decision.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @param[in] sport_released Whether sport released is selected for this operation.
  * @param[in] publisher_count Publisher count value in the representation given by `size_t
  *   publisher_count`.
  * @return The `LowCmdWaitResult` result computed from the accepted input values.
  */
 LowCmdWaitResult Update(SafetyTime now,bool sport_released,size_t publisher_count);
 /**
  * @brief Clear the current episode state so previous observations cannot complete a new episode.
  */
 void Reset();
 /**
  * @brief Read active from the current stored state.
  * @return Current `active_` value.
  */
 bool active() const {return active_;}
 /**
  * @brief Report elapsed steady-clock seconds since the retained operation timestamp.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The result of `active_?std::chrono::duration<double>(now-started_).count():0`.
  */
 double AgeSeconds(SafetyTime now) const;
 private:
 double timeout_s_,clear_s_;bool active_=false,clear_started_=false;
 SafetyTime started_{},clear_stamp_{};
};
/**
 * @brief R3 sequence action states and diagnostic values.
 */
enum class R3SequenceAction { NONE, RELEASE_SPORT, ENABLE_OUTPUT, STAND, RL };
/**
 * @brief Policy ticket state and value representation used by this component.
 */
struct PolicyTicket {
 uint64_t id=0,generation=0;
 SafetyTime started{},observation_stamp{},arm_stamp{},target_stamp{};
};
/**
 * @brief Host control-state and output-authority supervisor for the selected Go2 operation profile.
 */
class R3Supervisor {
 public:
 /**
  * @brief Construct R3Supervisor from the supplied dependencies and initial configuration.
  * @param[in] profile Profile value in the representation given by `R3Profile profile`.
  * @param[in] operation Selected operation profile used to derive the retained capabilities.
  *   Initializes `operation_`, `capabilities_`.
  */
 explicit R3Supervisor(R3Profile profile,OperationProfile operation=OperationProfile::REMOTE_RL);
 /**
  * @brief Apply one system event through the central phase and emergency-admission rules.
  * @param[in] event Pending control or transition event handled by this dispatch operation.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @param[in] phase Phase value in the representation given by `SystemPhase phase`.
  * @return The `R3Reply` result computed from the accepted input values.
  */
 R3Reply Dispatch(SystemEvent event,SafetyTime now,SystemPhase phase=SystemPhase::DISARMED);
 /**
  * @brief Consume simultaneous operator events in emergency, critical-fault, abort and takeover
  *   priority order.
  * @param[in] events Events value in the representation given by `std::span<const SystemEvent>
  *   events`.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The result of `Dispatch(wanted,now)`.
  */
 R3Reply DispatchEvents(std::span<const SystemEvent> events,SafetyTime now);
 /**
  * @brief Read system state from the current stored state.
  * @return Current `system_state_` value.
  */
 SystemState system_state() const {return system_state_;}
 /**
  * @brief Read phase from the current stored state.
  * @return Current `phase_` value.
  */
 SystemPhase phase() const {return phase_;}
 /**
  * @brief Read operation profile from the current stored state.
  * @return Current `operation_` value.
  */
 OperationProfile operation_profile() const {return operation_;}
 /**
  * @brief Read capabilities from the current stored state.
  * @return Current `capabilities_` value.
  */
 const OperationCapabilities& capabilities() const {return capabilities_;}
 /**
  * @brief Read stop blocker from the current stored state.
  * @return Current `stop_blocker_` value.
  */
 const std::string& stop_blocker() const {return stop_blocker_;}
 /**
  * @brief Read orchestration generation from the current stored state.
  * @return Current `orchestration_generation_` value.
  */
 uint64_t orchestration_generation() const {return orchestration_generation_;}
 /**
  * @brief Move out pending orchestration requests and clear them so they are dispatched once.
  * @return The `SystemPortRequests` result computed from the accepted input values.
  */
 SystemPortRequests ConsumePortRequests();
 /**
  * @brief Record HOME-request admission during controlled stop and initiate the configured fallback
  *   on rejection.
  * @param[in] accepted Whether accepted is selected for this operation.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  */
 void ArmHomeRequestAccepted(bool accepted,SafetyTime now);
 /**
  * @brief Retain the arm emergency-result diagnostic for subsequent supervision and reporting.
  * @param[in] accepted Unused by this implementation; retained by the declared interface.
  * @param[in] detail Detail text used by this operation.
  */
 void ArmEmergencyResult(bool accepted,const std::string& detail);
 /**
  * @brief Admit the current planned-disable result or retain PD hold with the appropriate failure
  *   blocker.
  * @param[in] accepted Whether accepted is selected for this operation.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  */
 void ArmPlannedDisableResult(bool accepted,SafetyTime now);
 /**
  * @brief Read failed arm stop from the current stored state.
  * @return Current `failed_arm_stop_` value.
  */
 bool failed_arm_stop() const {return failed_arm_stop_;}
 /**
  * @brief Read pd hold confirmed from the current stored state.
  * @return Current `pd_hold_confirmed_` value.
  */
 bool pd_hold_confirmed() const {return pd_hold_confirmed_;}
 /**
  * @brief Update cached input evidence without granting authority from an old receipt.
  * @param[in] in In exposing `sport_stamp`, `sport`.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  */
 void Observe(const R3Inputs& in,SafetyTime now);
 /**
  * @brief Record a fresh operator takeover intent without enabling actuator output.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The `R3Reply` result computed from the accepted input values.
  */
 R3Reply Takeover(SafetyTime now);
 /**
  * @brief Start remote sequence.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The `R3Reply` result computed from the accepted input values.
  */
 R3Reply StartRemoteSequence(SafetyTime now);
 /**
  * @brief Choose the next admitted takeover step while preserving readiness, release and settling
  *   gates.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The `R3SequenceAction` result computed from the accepted input values.
  */
 R3SequenceAction RemoteSequenceNext(SafetyTime now);
 /**
  * @brief Clear automated takeover progress and pending release/hold/readiness-wait state.
  */
 void CancelRemoteSequence();
 /**
  * @brief Read remote sequence active from the current stored state.
  * @return Current `remote_sequence_` value.
  */
 bool remote_sequence_active() const {return remote_sequence_;}
 /**
  * @brief Read preoutput readiness waiting from the current stored state.
  * @return Current `preoutput_readiness_waiting_` value.
  */
 bool preoutput_readiness_waiting() const {return preoutput_readiness_waiting_;}
 /**
  * @brief Report seconds spent waiting for recoverable pre-output readiness, or zero outside that
  *   wait.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The result of
  *   `preoutput_readiness_waiting_?std::chrono::duration<double>(now-preoutput_readiness_since_).count():0.`.
  */
 double preoutput_readiness_wait_age_s(SafetyTime now) const {return preoutput_readiness_waiting_?std::chrono::duration<double>(now-preoutput_readiness_since_).count():0.;}
 static constexpr double preoutput_readiness_timeout_s=2.;
 /**
  * @brief Collect profile, physical-readiness and original Sport-evidence blockers for automated
  *   takeover.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return Current `b` value.
  */
 std::vector<std::string> RemoteSequenceBlockers(SafetyTime now) const;
 /**
  * @brief Enable output.
  * @param[in] enable Whether enable is selected for this operation.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The `R3Reply` result computed from the accepted input values.
  */
 R3Reply EnableOutput(bool enable,SafetyTime now);
 /**
  * @brief Request the guarded fixed-position hold transition.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The `R3Reply` result computed from the accepted input values.
  */
 R3Reply RequestHold(SafetyTime now);
 /**
  * @brief Request the guarded stand transition using the current measured legs.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The `R3Reply` result computed from the accepted input values.
  */
 R3Reply RequestStand(SafetyTime now);
 /**
  * @brief Request RL operation only after all profile and freshness gates pass.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The `R3Reply` result computed from the accepted input values.
  */
 R3Reply RequestRl(SafetyTime now);
 /**
  * @brief Request the approved controlled lie-down sequence.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The `R3Reply` result computed from the accepted input values.
  */
 R3Reply RequestLieDown(SafetyTime now);
 /**
  * @brief Start the coordinated stop path while retaining the required arm-stop sequencing.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The `R3Reply` result computed from the accepted input values.
  */
 R3Reply ControlledAbort(SafetyTime now);
 /**
  * @brief Latch an emergency event and revoke normal operation authority.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The `R3Reply` result computed from the accepted input values.
  */
 R3Reply Emergency(SafetyTime now);
 /**
  * @brief Submit a remote-sourced velocity command through the common command-admission gates.
  * @param[in] command Command elements in the ordering required by the declared container type.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The result of `VelocityCommand(cmd,now,false)`.
  */
 R3Reply RemoteTestCommand(const std::array<double,3>& command,SafetyTime now);
 /**
  * @brief Submit a navigation velocity command, substituting zero while navigation readiness is
  *   unavailable.
  * @param[in] command Command elements in the ordering required by the declared container type.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The `R3Reply` result computed from the accepted input values.
  */
 R3Reply NavigationCommand(const std::array<double,3>& command,SafetyTime now);
 /**
  * @brief Request the guarded handoff back to the stock controller.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The `R3Reply` result computed from the accepted input values.
  */
 R3Reply RequestReturnToStock(SafetyTime now);
 /**
  * @brief Accept measured evidence of the stock-controller handoff.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  */
 void ConfirmStockObserved(SafetyTime now);
 /**
  * @brief Record explicit confirmation that the command output path has stopped.
  */
 void ConfirmOutputStopped();
 /**
  * @brief Latch the supplied failure and revoke the affected control authority.
  * @param[in] reason Diagnostic reason identifying why the operation is rejected, stopped or
  *   invalidated.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  */
 void Fault(const std::string& reason,SafetyTime now);
 /**
  * @brief Handle an expired movement command without reusing its previous permission.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The `R3Reply` result computed from the accepted input values.
  */
 R3Reply CommandTimeout(SafetyTime now);
 /**
  * @brief Renew the operator hold-to-run evidence at the supplied control time.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  */
 void RenewDeadman(SafetyTime now);
 /**
  * @brief Capture the current observation and generation for one policy evaluation.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The available value, or an empty optional when the required result is not available.
  */
 std::optional<PolicyTicket> BeginPolicy(SafetyTime now);
 /**
  * @brief Admit a policy result only for the current observation and authority generation.
  * @param[in] ticket Ticket exposing `started`, `observation_stamp`, `arm_stamp`, `target_stamp`.
  * @param[in] motor_q Motor q elements in the ordering required by the declared container type.
  * @param[in] elapsed_ms Time value in milliseconds used for elapsed.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 bool PolicyResult(const PolicyTicket& ticket,const std::array<float,12>& motor_q,double elapsed_ms,SafetyTime now);
 /**
  * @brief Reject failed inference work and enter the policy failure path.
  * @param[in] ticket Ticket value in the representation given by `const PolicyTicket& ticket`.
  * @param[in] reason Diagnostic reason identifying why the operation is rejected, stopped or
  *   invalidated.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 bool PolicyFailed(const PolicyTicket& ticket,const std::string& reason,SafetyTime now);
 /**
  * @brief Read policy inflight from the current stored state.
  * @return The result of `pending_policy_.has_value()`.
  */
 bool policy_inflight() const {return pending_policy_.has_value();}
 /**
  * @brief Read sport startup checked from the current stored state.
  * @return Current `sport_startup_checked_` value.
  */
 bool sport_startup_checked() const {return sport_startup_checked_;}
 /**
  * @brief Read sport release verified from the current stored state.
  * @return Current `sport_release_verified_` value.
  */
 bool sport_release_verified() const {return sport_release_verified_;}
 /**
  * @brief Check the retained Sport-release evidence under the selected startup or continuous-check
  *   policy.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The result of `Released(now)`.
  */
 bool SportReleased(SafetyTime now) const {return Released(now);}
 /**
  * @brief Read zero policy handoff pending from the current stored state.
  * @return The result of `zero_policy_handoff_started_.has_value()`.
  */
 bool zero_policy_handoff_pending() const {return zero_policy_handoff_started_.has_value();}
 /**
  * @brief Read rejected policy results from the current stored state.
  * @return Current `rejected_policy_results_` value.
  */
 size_t rejected_policy_results() const {return rejected_policy_results_;}
 /**
  * @brief Report seconds since the accepted policy result, retaining the captured value after a
  *   fault.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The `double` result computed from the accepted input values.
  */
 double PolicyAgeSeconds(SafetyTime now) const;
 /**
  * @brief Report seconds since pending inference began, retaining the captured value after a fault.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The `double` result computed from the accepted input values.
  */
 double PolicyInferenceAgeSeconds(SafetyTime now) const;
 /**
  * @brief Report age of the observation that produced the accepted policy result, including fault
  *   capture.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The `double` result computed from the accepted input values.
  */
 double PolicyObservationAgeSeconds(SafetyTime now) const;
 /**
  * @brief Advance the current control state using the supplied time and accepted input evidence.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The available value, or an empty optional when the required result is not available.
  */
 std::optional<unitree_go::msg::LowCmd> Tick(SafetyTime now);
 /**
  * @brief Decide whether this packet is permitted by the current supervisor state.
  * @param[in] cmd Cmd exposing `motor_cmd`.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 bool AllowsPacket(const unitree_go::msg::LowCmd& cmd,SafetyTime now) const;
 /**
  * @brief Map detailed stop/lie-down phases to the compatibility commissioning state.
  * @return The `R3State` result computed from the accepted input values.
  */
 R3State state() const;
 /**
  * @brief Read output enabled from the current stored state.
  * @return Current `output_enabled_` value.
  */
 bool output_enabled() const {return output_enabled_;}
 /**
  * @brief Read output stopped from the current stored state.
  * @return Current `output_stopped_` value.
  */
 bool output_stopped() const {return output_stopped_;}
 /**
  * @brief Record a successfully published command and advance bounded shutdown accounting.
  * @param[in] packet Packet exposing `motor_cmd`.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  */
 void NotifyPacketPublished(const unitree_go::msg::LowCmd& packet,SafetyTime now);
 /**
  * @brief Read passive packets sent from the current stored state.
  * @return Current `passive_packets_sent_` value.
  */
 size_t passive_packets_sent() const {return passive_packets_sent_;}
 /**
  * @brief Read passive sequence complete from the current stored state.
  * @return Current `passive_sequence_complete_` value.
  */
 bool passive_sequence_complete() const {return passive_sequence_complete_;}
 /**
  * @brief Read last commanded leg mode from the current stored state.
  * @return Current `last_commanded_leg_mode_` value.
  */
 int last_commanded_leg_mode() const {return last_commanded_leg_mode_;}
 /**
  * @brief Read fault latched from the current stored state.
  * @return Current `fault_` value.
  */
 bool fault_latched() const {return fault_;}
 /**
  * @brief Stop home deadline ns.
  * @return The `int64_t` result computed from the accepted input values.
  */
 int64_t stop_home_deadline_ns() const {
  return stop_started_==SafetyTime{}?0:std::chrono::duration_cast<std::chrono::nanoseconds>(stop_started_.time_since_epoch()).count()+int64_t(profile_.arm_home_timeout_s*1e9);
 }
 /**
  * @brief Read navigation active from the current stored state.
  * @return Current `navigation_active_` value.
  */
 bool navigation_active() const {return navigation_active_;}
 /**
  * @brief Read needs policy from the current stored state.
  * @return The result of `state()==R3State::RL_ZERO||state()==R3State::RL_ACTIVE`.
  */
 bool NeedsPolicy() const {return state()==R3State::RL_ZERO||state()==R3State::RL_ACTIVE;}
 /**
  * @brief Read consume policy reset from the current stored state.
  * @return The result of `std::exchange(reset_policy_,false)`.
  */
 bool ConsumePolicyReset();
 /**
  * @brief Read consume arm hold request from the current stored state.
  * @return The result of `std::exchange(arm_hold_request_,false)`.
  */
 bool ConsumeArmHoldRequest();
 /**
  * @brief Read command from the current stored state.
  * @return Current `command_` value.
  */
 const std::array<double,3>& command() const {return command_;}
 /**
  * @brief Require the configured lie-down target to equal the explicitly approved motor pose.
  * @return The result of `profile_.lie_down&&*profile_.lie_down==approved`.
  */
 bool LieDownTargetApproved() const {
  constexpr std::array<float,12> approved{.01F,1.30F,-2.70F,-.01F,1.30F,-2.70F,-.30F,1.30F,-2.70F,.30F,1.30F,-2.70F};
  return profile_.lie_down&&*profile_.lie_down==approved;
 }
 /**
  * @brief Read fixed target from the current stored state.
  * @return Current `target_` value.
  */
 const std::array<float,12>& fixed_target() const {return target_;}
 /**
  * @brief Read profile from the current stored state.
  * @return Current `profile_` value.
  */
 const R3Profile& profile() const {return profile_;}
 /**
  * @brief Collect the currently unsatisfied readiness or authority conditions.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @param[in] physical Whether physical is selected for this operation.
  * @return Current `b` value.
  */
 std::vector<std::string> Blockers(SafetyTime now,bool physical=true) const;
 /**
  * @brief Read last fault from the current stored state.
  * @return Current `last_fault_` value.
  */
 const std::string& last_fault() const {return last_fault_;}
 /**
  * @brief Read fault blockers from the current stored state.
  * @return Current `fault_blockers_` value.
  */
 const std::vector<std::string>& fault_blockers() const {return fault_blockers_;}
 /**
  * @brief Read fault phase from the current stored state.
  * @return Current `fault_phase_` value.
  */
 SystemPhase fault_phase() const {return fault_phase_;}
 /**
  * @brief Read fault inputs from the current stored state.
  * @return Current `fault_inputs_` value.
  */
 const R3Inputs& fault_inputs() const {return fault_inputs_;}
 /**
  * @brief Read fault time from the current stored state.
  * @return Current `fault_time_` value.
  */
 SafetyTime fault_time() const {return fault_time_;}
 /**
  * @brief Collect degraded future-task readiness warnings while physical output remains admitted.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return Current `result` value.
  */
 std::vector<std::string> PhaseWarnings(SafetyTime now) const;
 /**
  * @brief Read pd lift active from the current stored state.
  * @return The result of
  *   `output_enabled_&&(phase_==SystemPhase::STAND_TRANSITION||phase_==SystemPhase::HOLDING)&&system_state_==SystemState::TAKEOVER`.
  */
 bool PdLiftActive() const {return output_enabled_&&(phase_==SystemPhase::STAND_TRANSITION||phase_==SystemPhase::HOLDING)&&system_state_==SystemState::TAKEOVER;}
 /**
  * @brief Read deadline misses from the current stored state.
  * @return Current `deadline_misses_` value.
  */
 size_t deadline_misses() const {return deadline_misses_;}
 private:
 /**
  * @brief Admit finite bounded velocity only for the allowed source and active policy phase.
  * @param[in] command Command elements in the ordering required by the declared container type.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @param[in] navigation Whether navigation is selected for this operation.
  * @return The `R3Reply` result computed from the accepted input values.
  */
 R3Reply VelocityCommand(const std::array<double,3>& command,SafetyTime now,bool navigation);
 /**
  * @brief Check latched startup Sport release or fresh continuous-release evidence as configured.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 bool Released(SafetyTime now) const;
 /**
  * @brief Check that the accepted measurement remains within its configured age limit.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @param[in] stamp Stamp value in the representation given by `SafetyTime stamp`.
  * @param[in] timeout Configured timeout in the duration type or units of this interface.
  * @return The result of `age>=0&&age<=limit`.
  */
 bool Fresh(SafetyTime now,SafetyTime stamp,double timeout) const;
 /**
  * @brief Return readiness admission or a rejected reply containing every current blocker.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The result of `Fail(s.str())`.
  */
 R3Reply Require(SafetyTime now) const;
 /**
  * @brief Build a rejected commissioning reply carrying the supplied diagnostic.
  * @param[in] message Diagnostic text or incoming middleware message handled by this interface.
  * @return The `R3Reply` result computed from the accepted input values.
  */
 R3Reply Fail(const std::string& message) const;
 /**
  * @brief Invalidate policy work and capture measured leg pose as both transition start and held
  *   target.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  */
 void Capture(SafetyTime now);
 /**
  * @brief Clear retained velocity and navigation-command activity.
  */
 void Zero();
 /**
  * @brief Invalidate policy work and initiate task cancellation before the configured PD capture
  *   fallback.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @param[in] from_pd Whether from pd is selected for this operation.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 bool BeginFailedArmStop(SafetyTime now,bool from_pd=false);
 /**
  * @brief Stop handoff ready.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @param[in] capturing_pd Whether capturing pd is selected for this operation.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 bool StopHandoffReady(SafetyTime now,bool capturing_pd=true);
 /**
  * @brief Read arm independent pd from the current stored state.
  * @return The result of
  *   `output_enabled_&&system_state_==SystemState::CONTROLLED_STOP&&failed_arm_stop_&&pd_hold_confirmed_`.
  */
 bool ArmIndependentPd() const {return output_enabled_&&system_state_==SystemState::CONTROLLED_STOP&&failed_arm_stop_&&pd_hold_confirmed_;}
 /**
  * @brief Advance the policy generation so old inference results cannot regain authority.
  */
 void InvalidatePolicyWork();
 /**
  * @brief Require a ticket to match the pending work identity, generation and original observation
  *   timestamps.
  * @param[in] ticket Ticket exposing `id`, `generation`, `started`, `observation_stamp`,
  *   `arm_stamp`.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 bool CurrentPolicy(const PolicyTicket& ticket) const;
 /**
  * @brief Read is active from the current stored state.
  * @return Current `output_enabled_` value.
  */
 bool IsActive() const;
 /**
  * @brief Require fault-free fresh arm feedback, target and static hold, plus configured HOME
  *   readiness.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 bool ArmReadyForRl(SafetyTime now) const;
 R3Profile profile_;R3Inputs inputs_;
 const OperationProfile operation_;
 const OperationCapabilities capabilities_;
 SystemState system_state_=SystemState::INIT;
 SystemPhase phase_=SystemPhase::DISARMED;
 /**
  * @brief Change the supervisor phase and record its transition time.
  * @param[in] state State snapshot consumed or populated by this operation; ownership is determined
  *   by the parameter qualifiers.
  */
 void SetPhase(R3State state);
 SystemPortRequests ports_;
 uint64_t orchestration_generation_=0;
 bool arm_home_accepted_=false;
 bool failed_arm_stop_=false,failed_arm_from_pd_=false,pd_hold_confirmed_=false,planned_disable_accepted_=false;
 std::optional<SafetyTime> pd_packet_published_;
 SafetyTime planned_disable_started_{};
 SafetyTime stop_started_{},home_settle_started_{},lie_reached_stamp_{};
 bool home_settling_=false,lie_reached_=false;
 SafetyTime passive_started_{};
 size_t passive_packets_sent_=0;
 bool passive_packet_pending_=false,passive_sequence_complete_=false;
 int last_commanded_leg_mode_=-1;
 std::string stop_blocker_,arm_emergency_detail_;
 bool remote_sequence_=false,release_requested_=false,sequence_hold_started_=false;
 bool preoutput_readiness_waiting_=false;SafetyTime preoutput_readiness_since_{};
 SafetyTime sequence_hold_stamp_{};
 bool seen_=false,output_enabled_=false,output_stopped_=true,fault_=false,abort_sequence_=false;
 bool sport_startup_checked_=false,sport_release_verified_=false;
 bool navigation_active_=false,reset_policy_=false,arm_hold_request_=false,have_policy_=false;
 std::array<float,12> start_{},target_{},policy_q_{};
 std::array<double,3> command_{};
 SafetyTime transition_{},command_stamp_{},policy_stamp_{},policy_observation_stamp_{};
 bool have_command_=false;
 size_t deadline_misses_=0;int deadline_burst_=0;
 uint64_t policy_generation_=0,next_policy_id_=0;
 size_t rejected_policy_results_=0;
 double fault_policy_age_s_=-1,fault_inference_age_s_=-1,fault_observation_age_s_=-1;
 std::optional<PolicyTicket> pending_policy_;
 // Separate transition deadline; never refresh the timestamp of an old action.
 std::optional<SafetyTime> zero_policy_handoff_started_;
 std::string last_fault_;
 std::vector<std::string> fault_blockers_;
 SystemPhase fault_phase_=SystemPhase::DISARMED;
 R3Inputs fault_inputs_{};
 SafetyTime fault_time_{};
};
/**
 * @brief R3 remote event states and diagnostic values.
 */
enum class R3RemoteEvent { NONE,TAKEOVER,CONTROLLED_ABORT,EMERGENCY };
/**
 * @brief R3 remote commands state and value representation used by this component.
 */
class R3RemoteCommands {
 public:
 /**
  * @brief Construct R3RemoteCommands from the supplied dependencies and initial configuration.
  * @param[in] abort_chord Abort chord elements in the ordering required by the declared container
  *   type.
  * @param[in] emergency_chord Emergency chord elements in the ordering required by the declared
  *   container type.
  * @param[in] hold_s Required chord-hold duration retained by the remote-command tracker.
  *   Initializes `remote_`, `hold_s_`.
  * @param[in] stale_s Remote-input freshness timeout retained by the tracker. Initializes
  *   `remote_`, `stale_s_`.
  */
 R3RemoteCommands(std::vector<std::string> abort_chord,std::vector<std::string> emergency_chord,
                  double hold_s=.75,double stale_s=.25);
 /**
  * @brief Validate and retain a newly received input while preserving ordering information.
  * @param[in] raw Raw value in the representation given by `std::span<const uint8_t> raw`.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  */
 void Receive(std::span<const uint8_t> raw,SafetyTime now);
 // Call Poll after each received frame; the channel preserves accepted stops.
 /**
  * @brief Consume qualified remote edges once, giving emergency priority over abort and takeover.
  *
  * @details Call Poll after each received frame; the channel preserves accepted stops.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The `R3RemoteEvent` result computed from the accepted input values.
  */
 R3RemoteEvent Poll(SafetyTime now);
 /**
  * @brief Read status from the current stored state.
  * @return The result of `remote_.status()`.
  */
 const RemoteStatus& status() const {return remote_.status();}
 private:
 /**
  * @brief Edge state and value representation used by this component.
  */
 struct Edge { uint16_t mask=0;bool holding=false,fired=false;SafetyTime began{}; };
 /**
  * @brief Consume a held remote-button edge once its duration qualifies and its input remains
  *   valid.
  * @param[in,out] edge Edge exposing `holding`, `fired`, `began`.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 bool EdgeEvent(Edge& edge,SafetyTime now);
 RemoteSafety remote_;double hold_s_,stale_s_;bool seen_=false;SafetyTime received_{};
 Edge abort_,emergency_; // TAKEOVER uses SDK named-field decoder in RemoteSafety.
};
} // namespace sim2real
