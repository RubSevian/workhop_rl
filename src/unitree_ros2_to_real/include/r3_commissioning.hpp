#pragma once
#include "safety_io.hpp"
#include "system_state.hpp"
#include "system_readiness.hpp"
#include <yaml-cpp/yaml.h>
namespace sim2real {
enum class R3State { STOCK,DISARMED,TAKEOVER_REQUESTED,PRECHECK,SPORT_RELEASE_REQUIRED,
 SPORT_RELEASE_VERIFIED,LOW_LEVEL_ARMED,HOLD_CURRENT,STAND_TRANSITION,HOLDING,
 RL_ZERO,RL_ACTIVE,CONTROLLED_ABORT,LIE_DOWN_TRANSITION,OUTPUT_STOPPING,RETURN_TO_STOCK,
 FAULT_LATCHED,EMERGENCY_DAMP };
const char* R3StateName(R3State state);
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
 double vx_bound=.20,vy_bound=.10,wz_bound=.10,max_command_duration_s=1;
 std::optional<std::array<double,3>> remote_stick_bounds;
 std::optional<std::array<double,3>> navigation_bounds;
 std::array<double,3> NavigationBounds() const {return navigation_bounds.value_or(std::array<double,3>{vx_bound,vy_bound,wz_bound});}
 std::array<double,3> RemoteBounds() const {return remote_stick_bounds.value_or(std::array<double,3>{vx_bound,vy_bound,wz_bound});}
 double q_capture_tolerance=.01;
 double arm_home_timeout_s=10,arm_home_settle_s=.2,lie_down_timeout_s=12,lie_down_tolerance=.15,lie_down_settle_s=.2;
 int deadline_burst_limit=3;
};
R3Profile LoadR3Profile(const YAML::Node& yaml);
std::array<double,3> RemoteStickCommand(const RemoteStatus& remote,const R3Profile& profile);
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
struct R3Reply { bool success=false;std::string message; };
enum class LowCmdWaitResult { WAITING, CLEAR, TIMEOUT };
// Bounded graph settling after verified Sport release; never creates output.
class LowCmdDiscoveryWait {
 public:
 LowCmdDiscoveryWait(double timeout_s,double clear_s);
 LowCmdWaitResult Update(SafetyTime now,bool sport_released,size_t publisher_count);
 void Reset();
 bool active() const {return active_;}
 double AgeSeconds(SafetyTime now) const;
 private:
 double timeout_s_,clear_s_;bool active_=false,clear_started_=false;
 SafetyTime started_{},clear_stamp_{};
};
enum class R3SequenceAction { NONE, RELEASE_SPORT, ENABLE_OUTPUT, STAND, RL };
struct PolicyTicket {
 uint64_t id=0,generation=0;
 SafetyTime started{},observation_stamp{},arm_stamp{},target_stamp{};
};
class R3Supervisor {
 public:
 explicit R3Supervisor(R3Profile profile,OperationProfile operation=OperationProfile::REMOTE_TEST);
 R3Reply Dispatch(SystemEvent event,SafetyTime now,SystemPhase phase=SystemPhase::DISARMED);
 R3Reply DispatchEvents(std::span<const SystemEvent> events,SafetyTime now);
 SystemState system_state() const {return system_state_;}
 SystemPhase phase() const {return phase_;}
 OperationProfile operation_profile() const {return operation_;}
 const OperationCapabilities& capabilities() const {return capabilities_;}
 const std::string& stop_blocker() const {return stop_blocker_;}
 uint64_t orchestration_generation() const {return orchestration_generation_;}
 SystemPortRequests ConsumePortRequests();
 void ArmHomeRequestAccepted(bool accepted,SafetyTime now);
 void ArmEmergencyResult(bool accepted,const std::string& detail);
 void ArmPlannedDisableResult(bool accepted,SafetyTime now);
 bool failed_arm_stop() const {return failed_arm_stop_;}
 bool pd_hold_confirmed() const {return pd_hold_confirmed_;}
 void Observe(const R3Inputs& in,SafetyTime now);
 R3Reply Takeover(SafetyTime now);
 R3Reply StartRemoteSequence(SafetyTime now);
 R3SequenceAction RemoteSequenceNext(SafetyTime now);
 void CancelRemoteSequence();
 bool remote_sequence_active() const {return remote_sequence_;}
 bool preoutput_readiness_waiting() const {return preoutput_readiness_waiting_;}
 double preoutput_readiness_wait_age_s(SafetyTime now) const {return preoutput_readiness_waiting_?std::chrono::duration<double>(now-preoutput_readiness_since_).count():0.;}
 static constexpr double preoutput_readiness_timeout_s=2.;
 std::vector<std::string> RemoteSequenceBlockers(SafetyTime now) const;
 R3Reply EnableOutput(bool enable,SafetyTime now);
 R3Reply RequestHold(SafetyTime now);
 R3Reply RequestStand(SafetyTime now);
 R3Reply RequestRl(SafetyTime now);
 R3Reply RequestLieDown(SafetyTime now);
 R3Reply ControlledAbort(SafetyTime now);
 R3Reply Emergency(SafetyTime now);
 R3Reply ManualCommand(const std::array<double,3>& command,double duration_s,SafetyTime now);
 R3Reply RemoteTestCommand(const std::array<double,3>& command,SafetyTime now);
 R3Reply NavigationCommand(const std::array<double,3>& command,SafetyTime now);
 R3Reply RequestReturnToStock(SafetyTime now);
 void ConfirmStockObserved(SafetyTime now);
 void ConfirmOutputStopped();
 void Fault(const std::string& reason,SafetyTime now);
 void RenewDeadman(SafetyTime now);
 std::optional<PolicyTicket> BeginPolicy(SafetyTime now);
 bool PolicyResult(const PolicyTicket& ticket,const std::array<float,12>& motor_q,double elapsed_ms,SafetyTime now);
 bool PolicyFailed(const PolicyTicket& ticket,const std::string& reason,SafetyTime now);
 bool policy_inflight() const {return pending_policy_.has_value();}
 bool sport_startup_checked() const {return sport_startup_checked_;}
 bool sport_release_verified() const {return sport_release_verified_;}
 bool SportReleased(SafetyTime now) const {return Released(now);}
 bool zero_policy_handoff_pending() const {return zero_policy_handoff_started_.has_value();}
 size_t rejected_policy_results() const {return rejected_policy_results_;}
 double PolicyAgeSeconds(SafetyTime now) const;
 double PolicyInferenceAgeSeconds(SafetyTime now) const;
 double PolicyObservationAgeSeconds(SafetyTime now) const;
 std::optional<unitree_go::msg::LowCmd> Tick(SafetyTime now);
 bool AllowsPacket(const unitree_go::msg::LowCmd& cmd,SafetyTime now) const;
 R3State state() const;
 bool output_enabled() const {return output_enabled_;}
 bool output_stopped() const {return output_stopped_;}
 void NotifyPacketPublished(const unitree_go::msg::LowCmd& packet,SafetyTime now);
 size_t passive_packets_sent() const {return passive_packets_sent_;}
 bool passive_sequence_complete() const {return passive_sequence_complete_;}
 int last_commanded_leg_mode() const {return last_commanded_leg_mode_;}
 bool fault_latched() const {return fault_;}
 int64_t stop_home_deadline_ns() const {
  return stop_started_==SafetyTime{}?0:std::chrono::duration_cast<std::chrono::nanoseconds>(stop_started_.time_since_epoch()).count()+int64_t(profile_.arm_home_timeout_s*1e9);
 }
 bool navigation_active() const {return navigation_active_;}
 bool NeedsPolicy() const {return state()==R3State::RL_ZERO||state()==R3State::RL_ACTIVE;}
 bool ConsumePolicyReset();
 bool ConsumeArmHoldRequest();
 const std::array<double,3>& command() const {return command_;}
 bool LieDownTargetApproved() const {
  constexpr std::array<float,12> approved{.01F,1.30F,-2.70F,-.01F,1.30F,-2.70F,-.30F,1.30F,-2.70F,.30F,1.30F,-2.70F};
  return profile_.lie_down&&*profile_.lie_down==approved;
 }
 const std::array<float,12>& fixed_target() const {return target_;}
 const R3Profile& profile() const {return profile_;}
 std::vector<std::string> Blockers(SafetyTime now,bool physical=true) const;
 const std::string& last_fault() const {return last_fault_;}
 const std::vector<std::string>& fault_blockers() const {return fault_blockers_;}
 SystemPhase fault_phase() const {return fault_phase_;}
 const R3Inputs& fault_inputs() const {return fault_inputs_;}
 SafetyTime fault_time() const {return fault_time_;}
 std::vector<std::string> PhaseWarnings(SafetyTime now) const;
 bool PdLiftActive() const {return output_enabled_&&(phase_==SystemPhase::STAND_TRANSITION||phase_==SystemPhase::HOLDING)&&system_state_==SystemState::TAKEOVER;}
 size_t deadline_misses() const {return deadline_misses_;}
 private:
 R3Reply VelocityCommand(const std::array<double,3>& command,SafetyTime now,bool navigation);
 bool Released(SafetyTime now) const;
 bool Fresh(SafetyTime now,SafetyTime stamp,double timeout) const;
 R3Reply Require(SafetyTime now) const;
 R3Reply Fail(const std::string& message) const;
 void Capture(SafetyTime now);
 void Zero();
 bool BeginFailedArmStop(SafetyTime now,bool from_pd=false);
 bool StopHandoffReady(SafetyTime now,bool capturing_pd=true);
 bool ArmIndependentPd() const {return output_enabled_&&system_state_==SystemState::CONTROLLED_STOP&&failed_arm_stop_&&pd_hold_confirmed_;}
 void InvalidatePolicyWork();
 bool CurrentPolicy(const PolicyTicket& ticket) const;
 bool IsActive() const;
 bool ArmReadyForRl(SafetyTime now) const;
 R3Profile profile_;R3Inputs inputs_;
 const OperationProfile operation_;
 const OperationCapabilities capabilities_;
 SystemState system_state_=SystemState::INIT;
 SystemPhase phase_=SystemPhase::DISARMED;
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
 SafetyTime transition_{},command_stamp_{},command_end_{},policy_stamp_{},policy_observation_stamp_{};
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
enum class R3RemoteEvent { NONE,TAKEOVER,CONTROLLED_ABORT,EMERGENCY };
class R3RemoteCommands {
 public:
 R3RemoteCommands(std::vector<std::string> abort_chord,std::vector<std::string> emergency_chord,
                  double hold_s=.75,double stale_s=.25);
 void Receive(std::span<const uint8_t> raw,SafetyTime now);
 // Call Poll after each received frame; the channel preserves accepted stops.
 R3RemoteEvent Poll(SafetyTime now);
 const RemoteStatus& status() const {return remote_.status();}
 private:
 struct Edge { uint16_t mask=0;bool holding=false,fired=false;SafetyTime began{}; };
 bool EdgeEvent(Edge& edge,SafetyTime now);
 RemoteSafety remote_;double hold_s_,stale_s_;bool seen_=false;SafetyTime received_{};
 Edge abort_,emergency_; // TAKEOVER uses SDK named-field decoder in RemoteSafety.
};
} // namespace sim2real
