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
struct AutoHomeConfig {
 bool enabled=false,emergency_disable_validated=false,emergency_disable_enabled=false;
 double startup_delay_s=10, command_rate_hz=100;
 double feedback_timeout_s=.25, target_timeout_s=.25, home_tolerance_rad=.15;
 double connect_retry_s=1, enable_feedback_grace_s=1;
 rars_arm::RarsArm::MotorValues home_target{};
};
// Deliberately has no zero/calibration mutation API.
class AutoHomeTransport {
 public:
 virtual ~AutoHomeTransport()=default;
 virtual bool Connect()=0;
 virtual bool Enable()=0;
 virtual bool Disable(){return false;}
 virtual bool Send(const rars_arm::RarsArm::MotorValues& target)=0;
 virtual bool SendConfigured(const rars_arm::RarsArm::MotorValues& q,
  const rars_arm::RarsArm::MotorValues&,const rars_arm::RarsArm::MotorValues&,
  const rars_arm::RarsArm::MotorValues&){return Send(q);}
 // Refresh communication even without a new frame and sample the clock after reading.
 virtual bool Read(rars_arm::JointFeedback& feedback, rars_arm::CommunicationStatus& communication,
                   ArmTime& observed_at)=0;
 virtual rars_arm::CommunicationStatus Status() const=0;
 virtual std::string Error() const=0;
};
// Diagnostic records only; previous entries do not gate a new owner session.
class AutoHomeJournal {
 public:
 virtual ~AutoHomeJournal()=default;
 virtual bool RecordEnableAttempt()=0;
 virtual bool RecordFault(const std::string& reason)=0;
};
class FileAutoHomeJournal final:public AutoHomeJournal {
 public:
 FileAutoHomeJournal(std::string path,std::string boot_id);
 bool RecordEnableAttempt() override;
 bool RecordFault(const std::string& reason) override;
 private:
 bool Save(const std::string& value);
 std::string path_,boot_id_;
};
enum class AutoHomeState { READ_ONLY, WAIT_DEVICE, WAIT_COMMUNICATION, STARTUP_DELAY, HOLD_HOME, FAULT_LATCHED, PLANNED_DISABLED, PLANNED_DISABLE_FAILED };
const char* AutoHomeStateName(AutoHomeState state);
struct AutoHomeStatus {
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
class AutoHomeController {
 public:
 AutoHomeController(AutoHomeConfig config,AutoHomeTransport& transport,AutoHomeJournal& journal);
 // command_timer_tick is true only for the external configured-rate timer.
 // Other callers retain the internal rate limiter. Never replay missed slots.
 void Tick(ArmTime now,bool connect_allowed=true,bool command_timer_tick=false);
 const AutoHomeStatus& status() const {return status_;}
 const AutoHomeConfig& config() const {return config_;}
 void Fault(const std::string& reason);
 bool ReturnHome(ArmTime now);
 bool EmergencyDisable();
 bool PlannedDisable(bool stop_authorized, ArmTime now=ArmClock::now());
 bool planned_disable_physically_confirmed() const;
 bool planned_disable_attempted() const {return planned_disable_attempted_;}
 bool planned_disable_accepted() const {return planned_disable_accepted_;}
 // The existing owner remains the only sender. A mission provider may change
 // targets only after full, fresh feedback; it never enables/re-enables motors.
 struct Command {rars_arm::RarsArm::MotorValues q{},kp{},kd{},torque{};};
 // nullopt leaves the original startup HOME sender and SDK gains in control.
 using Provider=std::function<std::optional<Command>(ArmTime,const AutoHomeStatus&)>;
 void SetMissionProvider(Provider provider){provider_=std::move(provider);}
 const rars_arm::RarsArm::MotorValues& accepted_target()const{return accepted_target_;}
 private:
 void Observe(ArmTime& now);
 void ClearFeedback();
 bool UsableFeedback() const;
 AutoHomeConfig config_;AutoHomeTransport& transport_;AutoHomeJournal& journal_;
 AutoHomeStatus status_;
 std::optional<ArmTime> countdown_,enabled_at_,next_send_;
 ArmTime next_connect_{};
 bool have_usable_feedback_=false,emergency_disable_attempted_=false,emergency_disable_accepted_=false;
 bool planned_disable_attempted_=false,planned_disable_accepted_=false;
 std::optional<ArmTime> planned_disable_at_;
 Provider provider_;
 rars_arm::RarsArm::MotorValues accepted_target_{};
};
} // namespace sim2real
