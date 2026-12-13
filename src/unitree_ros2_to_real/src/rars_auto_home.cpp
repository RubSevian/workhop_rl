/**
 * @file rars_auto_home.cpp
 * @brief Rars auto home component implementation and executable support.
 */
#include "rars_auto_home.hpp"
#include <cmath>
#include <algorithm>
#include <stdexcept>
#include <filesystem>
#include <fstream>
#include <fcntl.h>
#include <unistd.h>
namespace sim2real {
namespace {
/**
 * @brief Compute signed elapsed seconds between two arm steady-clock instants.
 * @param[in] now Current control time; use the same monotonic clock domain as the retained
 *   timestamps.
 * @param[in] then Steady-clock instant; compare only with timestamps from the same clock domain.
 * @return The result of `std::chrono::duration<double>(now-then).count()`.
 */
double Seconds(ArmTime now,ArmTime then){return std::chrono::duration<double>(now-then).count();}
/**
 * @brief Convert floating-point seconds into the arm steady-clock duration type.
 * @param[in] s S value in the representation given by `double s`.
 * @return The result of
 *   `std::chrono::duration_cast<ArmClock::duration>(std::chrono::duration<double>(s))`.
 */
ArmClock::duration Duration(double s){return std::chrono::duration_cast<ArmClock::duration>(std::chrono::duration<double>(s));}
}
/**
 * @brief Construct FileAutoHomeJournal from the supplied dependencies and initial configuration.
 * @param[in] path Path geometry or filesystem path handled by this operation, as identified by its
 *   declared type.
 * @param[in] boot_id Boot identity retained with the file-backed AUTO HOME journal. Initializes
 *   `boot_id_`.
 * @throws std::invalid_argument when its explicit validation or runtime guard fails.
 * @throws std::runtime_error when its explicit validation or runtime guard fails.
 */
FileAutoHomeJournal::FileAutoHomeJournal(std::string path,std::string boot_id):path_(std::move(path)),boot_id_(std::move(boot_id)) {
 if(path_.empty()||boot_id_.empty())throw std::invalid_argument("Persistent journal path and boot ID required");
 if(std::filesystem::is_symlink(path_))throw std::runtime_error("Journal cannot be a symlink");

}
/**
 * @brief Atomically replace the arm journal with file/directory fsync and clean up failed temporary
 *   writes.
 * @param[in] value Value text used by this operation.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
bool FileAutoHomeJournal::Save(const std::string& value) {
 // Atomic replace + file and directory fsync. Journal is outside /run.
 const std::string temporary=path_+".tmp";
 int fd=open(temporary.c_str(),O_WRONLY|O_CREAT|O_TRUNC|O_CLOEXEC|O_NOFOLLOW,0600);
 if(fd<0)return false;
 size_t offset=0;bool ok=true;
 while(offset<value.size()){auto n=write(fd,value.data()+offset,value.size()-offset);if(n<=0){ok=false;break;}offset+=n;}
 if(ok)ok=fsync(fd)==0;close(fd);
 if(ok)ok=rename(temporary.c_str(),path_.c_str())==0;
 if(ok){const auto parent=std::filesystem::path(path_).parent_path();int directory=open(parent.c_str(),O_RDONLY|O_DIRECTORY|O_CLOEXEC);if(directory<0)ok=false;else {ok=fsync(directory)==0;close(directory);}}
 if(!ok)unlink(temporary.c_str());return ok;
}
/**
 * @brief Read record enable attempt from the current stored state.
 * @return The result of `Save("ENABLE_ATTEMPT\n"+boot_id_+"\n")`.
 */
bool FileAutoHomeJournal::RecordEnableAttempt(){return Save("ENABLE_ATTEMPT\n"+boot_id_+"\n");}
/**
 * @brief Record fault.
 * @param[in] reason Diagnostic reason identifying why the operation is rejected, stopped or
 *   invalidated.
 * @return The result of `Save("FAULT\n"+boot_id_+"\n"+reason+"\n")`.
 */
bool FileAutoHomeJournal::RecordFault(const std::string& reason){return Save("FAULT\n"+boot_id_+"\n"+reason+"\n");}
/**
 * @brief Return a stable arm HOME/disable state label, or UNKNOWN for an unrecognized value.
 * @param[in] s S value in the representation given by `AutoHomeState s`.
 * @return The formatted or selected text value defined by this operation.
 */
const char* AutoHomeStateName(AutoHomeState s){switch(s){
 case AutoHomeState::READ_ONLY:return "READ_ONLY";case AutoHomeState::WAIT_DEVICE:return "WAIT_DEVICE";
 case AutoHomeState::WAIT_COMMUNICATION:return "WAIT_COMMUNICATION";case AutoHomeState::STARTUP_DELAY:return "STARTUP_DELAY";
 case AutoHomeState::PLANNED_DISABLED:return "PLANNED_DISABLED";case AutoHomeState::PLANNED_DISABLE_FAILED:return "PLANNED_DISABLE_FAILED";
 case AutoHomeState::HOLD_HOME:return "HOLD_HOME";case AutoHomeState::FAULT_LATCHED:return "FAULT_LATCHED";}return "UNKNOWN";}
/**
 * @brief Construct AutoHomeController from the supplied dependencies and initial configuration.
 * @param[in] config AUTO HOME configuration moved into the controller. Initializes `config_`.
 * @param transport Transport interface retained by reference for arm operations. Initializes
 *   `transport_`.
 * @param journal Journal interface retained by reference for AUTO HOME evidence. Initializes
 *   `journal_`.
 * @throws std::invalid_argument when its explicit validation or runtime guard fails.
 * @throws std::invalid_argument when its explicit validation or runtime guard fails.
 * @throws std::invalid_argument when its explicit validation or runtime guard fails.
 */
AutoHomeController::AutoHomeController(AutoHomeConfig config,AutoHomeTransport& transport,AutoHomeJournal& journal)
 :config_(std::move(config)),transport_(transport),journal_(journal) {
 for(double v:{config_.command_rate_hz,config_.feedback_timeout_s,config_.target_timeout_s,config_.home_tolerance_rad,config_.connect_retry_s,config_.enable_feedback_grace_s})
  if(!std::isfinite(v)||v<=0)throw std::invalid_argument("Positive finite auto HOME settings required");
 if(!std::isfinite(config_.startup_delay_s)||config_.startup_delay_s<0||config_.command_rate_hz>1000||config_.target_timeout_s<=1/config_.command_rate_hz)
  throw std::invalid_argument("Invalid startup delay/rate/target timeout");
 for(float target:config_.home_target)if(target!=0)throw std::invalid_argument("This deployment requires seven zero HOME targets");
 status_.state=config_.enabled?AutoHomeState::WAIT_DEVICE:AutoHomeState::READ_ONLY;

}
/**
 * @brief Latch the supplied failure and revoke the affected control authority.
 * @param[in] reason Diagnostic reason identifying why the operation is rejected, stopped or
 *   invalidated.
 */
void AutoHomeController::Fault(const std::string& reason) {
 status_.state=AutoHomeState::FAULT_LATCHED;status_.last_error=reason;status_.arm_home_ready=false;status_.target_fresh=false;
 if(!journal_.RecordFault(reason))status_.last_error+="; journal_write_failed";
}
/**
 * @brief Request measured HOME through the existing arm owner without resetting calibration.
 * @param[in] now Current control time; use the same monotonic clock domain as the retained
 *   timestamps.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
bool AutoHomeController::ReturnHome(ArmTime now) {
 // Same owner/100Hz stream. Acceptance does not manufacture measured HOME.
 Observe(now);
 return config_.enabled&&status_.state==AutoHomeState::HOLD_HOME&&status_.communication.enabled&&
  UsableFeedback()&&status_.motors_enabled&&status_.target_fresh;
}
/**
 * @brief Attempt planned motor disable only with explicit stop authorization.
 * @param[in] stop_authorized Explicit authorization from the coordinated stop path to attempt motor
 *   disable.
 * @param[in] now Current control time; use the same monotonic clock domain as the retained
 *   timestamps.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
bool AutoHomeController::PlannedDisable(bool stop_authorized,ArmTime now) {
 if(!stop_authorized||!config_.enabled||status_.state==AutoHomeState::FAULT_LATCHED)return false;
 if(planned_disable_attempted_)return planned_disable_accepted_;
 const auto communication=transport_.Status();
 if(communication.watchdog_tripped||communication.stm32_watchdog_tripped){Fault("critical_watchdog_before_planned_disable");return false;}
 for(size_t i=0;i<7;++i){const auto& joints=status_.joints;
  if((joints.motor_id[i]!=0&&joints.motor_id[i]!=i+1)||(joints.valid[i]&&
     (!std::isfinite(joints.position[i])||!std::isfinite(joints.velocity[i])||joints.error[i]>1))){Fault("motor_fault_before_planned_disable");return false;}
 }
 planned_disable_attempted_=true;planned_disable_at_=now;
 // Revoke all target streaming before the SDK call. No fake HOME or feedback.
 status_.state=AutoHomeState::PLANNED_DISABLE_FAILED;status_.arm_home_ready=status_.target_fresh=false;
 try{planned_disable_accepted_=transport_.Disable();}
 catch(const std::exception& e){status_.last_error="planned_disable_exception: "+std::string(e.what());return false;}
 status_.state=planned_disable_accepted_?AutoHomeState::PLANNED_DISABLED:AutoHomeState::PLANNED_DISABLE_FAILED;
 status_.last_error=planned_disable_accepted_?"planned_disable_sent_not_physically_confirmed":"planned_disable_send_failed: "+transport_.Error();
 return planned_disable_accepted_;
}
/**
 * @brief Check fresh motor feedback for physical confirmation of planned disable.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
bool AutoHomeController::planned_disable_physically_confirmed() const {
 if(status_.state!=AutoHomeState::PLANNED_DISABLED||status_.communication.enabled||
    !planned_disable_accepted_||!planned_disable_at_||!status_.feedback_ready||
    !status_.feedback_stamp||*status_.feedback_stamp<=*planned_disable_at_)return false;
 // motors_enabled=false alone means "not all enabled", not "all disabled".
 for(auto code:status_.joints.error)if(code!=0)return false;
 return true;
}
/**
 * @brief Attempt the configured, validated emergency-disable path at most once.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
bool AutoHomeController::EmergencyDisable() {
 if(!config_.enabled||!config_.emergency_disable_enabled)return false;
 if(emergency_disable_attempted_)return emergency_disable_accepted_;
 emergency_disable_attempted_=true;
 // Stop the stream before SDK disable. No automatic re-enable/recovery.
 Fault("operator_emergency_disable_requested");
 emergency_disable_accepted_=transport_.Disable();
 if(!emergency_disable_accepted_)status_.last_error+="; sdk_disable_failed: "+transport_.Error();
 return emergency_disable_accepted_;
}
/**
 * @brief Check the accepted arm feedback for identity, motor-state and communication validity.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
bool AutoHomeController::UsableFeedback() const {
 if(!status_.feedback_ready)return false;
 for(auto motor_status:status_.joints.error)if(motor_status!=0&&motor_status!=1)return false;
 return true;
}
/**
 * @brief Clear feedback readiness and its retained measurement evidence.
 */
void AutoHomeController::ClearFeedback() {
 status_.feedback_stamp.reset();
 status_.feedback_sequence=0;
 status_.feedback_age_s=-1;
 status_.feedback_ready=false;
}
/**
 * @brief Update cached input evidence without granting authority from an old receipt.
 * @param now Current control time; use the same monotonic clock domain as the retained timestamps.
 */
void AutoHomeController::Observe(ArmTime& now) {
 rars_arm::JointFeedback feedback;
 if(transport_.Read(feedback,status_.communication,now)) {
  status_.joints=feedback.joints;
  status_.feedback_stamp=feedback.frame.received_at;
  status_.feedback_sequence=feedback.frame.sequence;
 }
 const auto& comm=status_.communication;
 status_.feedback_age_s=status_.feedback_stamp?Seconds(now,*status_.feedback_stamp):-1;
 // Preserve early measurements for diagnostics and fault checks. Once enable
 // starts, only a frame received in this stream can authorize a mission.
 const bool in_stream=status_.first_accepted_stamp&&status_.feedback_stamp&&
  *status_.feedback_stamp>=*status_.first_accepted_stamp;
 status_.feedback_ready=(!status_.enable_attempted||in_stream)&&
  status_.feedback_sequence!=0&&comm.connected&&comm.feedback_received&&!comm.watchdog_tripped&&!comm.stm32_watchdog_tripped&&
  status_.feedback_age_s>=0&&status_.feedback_age_s<=config_.feedback_timeout_s;
 status_.motors_enabled=true;bool at_home=true;
 for(size_t i=0;i<7;++i){const auto& joints=status_.joints;
  status_.feedback_ready=status_.feedback_ready&&joints.valid[i]&&joints.motor_id[i]==i+1&&
   std::isfinite(joints.position[i])&&std::isfinite(joints.velocity[i])&&joints.error[i]<8;
  status_.motors_enabled=status_.motors_enabled&&joints.error[i]==1;
  status_.home_error[i]=joints.position[i]-config_.home_target[i];
  at_home=at_home&&std::isfinite(status_.home_error[i])&&std::abs(status_.home_error[i])<=config_.home_tolerance_rad;
 }
 status_.target_age_s=status_.accepted_stamp?Seconds(now,*status_.accepted_stamp):-1;
 status_.target_fresh=status_.accepted_stamp&&status_.target_age_s>=0&&status_.target_age_s<=config_.target_timeout_s;
 status_.arm_home_ready=status_.state==AutoHomeState::HOLD_HOME&&comm.enabled&&status_.feedback_ready&&status_.motors_enabled&&status_.target_fresh&&at_home;
}
/**
 * @brief Advance the current control state using the supplied time and accepted input evidence.
 * @param[in] now Current control time; use the same monotonic clock domain as the retained
 *   timestamps.
 * @param[in] connect_allowed Whether this caller currently permits opening or retrying the device
 *   connection.
 * @param[in] command_timer_tick True only for a tick from the configured command-rate timer; missed
 *   slots are not replayed.
 */
void AutoHomeController::Tick(ArmTime now,bool connect_allowed,bool command_timer_tick) {
 Observe(now);
 if(status_.state==AutoHomeState::FAULT_LATCHED||planned_disable_attempted_){status_.arm_home_ready=false;status_.target_fresh=false;return;}
 if(!status_.communication.connected){
  if(status_.enable_attempted){Fault("runtime_disconnected");return;}
  countdown_.reset();ClearFeedback();status_.state=config_.enabled?AutoHomeState::WAIT_DEVICE:AutoHomeState::READ_ONLY;
  if(connect_allowed&&now>=next_connect_){next_connect_=now+Duration(config_.connect_retry_s);if(!transport_.Connect())status_.last_error="connect_failed: "+transport_.Error();}
  return;
 }
 if(!config_.enabled)return;
 if(!status_.enable_attempted){
  // Successful serial/receiver connection is startup communication. This STM
  // supplies motor feedback only after enable; requiring it here deadlocks boot.
  if(status_.communication.watchdog_tripped||status_.communication.stm32_watchdog_tripped){Fault("startup_watchdog_reported");return;}
  if(!countdown_)countdown_=now;
  status_.state=AutoHomeState::STARTUP_DELAY;status_.last_error.clear();
  if(Seconds(now,*countdown_)<config_.startup_delay_s)return;
  if(!journal_.RecordEnableAttempt())status_.last_error="journal_write_failed";
  status_.enable_attempted=true;
  // The owner's startup budget includes the synchronous enable handshake.
  enable_started_at_=now;
  if(!transport_.Enable()){Fault("enable_failed: "+transport_.Error());return;}
  status_.state=AutoHomeState::HOLD_HOME;next_send_=now;
  ClearFeedback();have_usable_feedback_=false;status_.arm_home_ready=false;
  // SDK enable can block for its protocol delay. Next callback starts the HOME
  // stream immediately, with readiness false until real feedback arrives.
  return;
 }
 if(UsableFeedback())have_usable_feedback_=true;
 const bool within_startup=Seconds(now,*enable_started_at_)<=config_.enable_feedback_grace_s;
 const bool initial_feedback_wait=!have_usable_feedback_&&within_startup;
 // SDK read() returns a USB payload even when motor IDs are still zero. Such
 // incomplete initial payloads may arrive before CAN replies or the first send.
 // Do not grant readiness, but permit zero streaming within initial grace.
 // A reported hardware fault, corrupt valid measurement or wrong nonzero ID
 // remains fatal immediately, even while waiting for the complete first frame.
 if(status_.feedback_stamp)for(size_t i=0;i<7;++i){
  const auto& j=status_.joints;
  if((j.motor_id[i]!=0&&j.motor_id[i]!=i+1)||
     (j.valid[i]&&(!std::isfinite(j.position[i])||!std::isfinite(j.velocity[i])||j.error[i]>1))){
   Fault("motor_feedback_reported_invalid");return;
  }
 }
 if(status_.communication.watchdog_tripped||status_.communication.stm32_watchdog_tripped){Fault("runtime_watchdog");return;}
 if(!UsableFeedback()&&!initial_feedback_wait){Fault("runtime_feedback_invalid_stale_or_watchdog");return;}
 // During bounded initial grace, stream HOME even without any feedback. This
 // matches SDK/GUI: first send arms the feedback watchdog; readiness stays false.
 if(!status_.communication.enabled){Fault("sdk_locally_disabled");return;}
 if(!status_.motors_enabled&&!within_startup){Fault("motor_disabled_after_enable_grace");return;}
 if(status_.accepted_stamp&&!status_.target_fresh){Fault("home_target_stream_stale");return;}
 if(!status_.accepted_stamp&&!within_startup){Fault("first_home_target_timeout");return;}
 if(command_timer_tick||now>=*next_send_){
  auto target=config_.home_target;
  bool sent=false;
  const auto supplied=provider_&&have_usable_feedback_?provider_(now,status_):std::nullopt;
  if(supplied){
   const auto& command=*supplied;target=command.q;
   for(size_t i=0;i<7;++i)if(!std::isfinite(target[i])||!std::isfinite(command.kp[i])||!std::isfinite(command.kd[i])||!std::isfinite(command.torque[i])){Fault("mission_command_nonfinite");return;}
   sent=transport_.SendConfigured(target,command.kp,command.kd,command.torque);
  }else sent=transport_.Send(config_.home_target);
  if(!sent){Fault("home_target_send_failed: "+transport_.Error());return;}
  if(!status_.first_accepted_stamp){
   const auto started=transport_.ControlStreamStartedAt();
   if(!started||*started<now){Fault("invalid_home_stream_start");return;}
   status_.first_accepted_stamp=started;
   now=*started;
  }
  accepted_target_=target;
  if(status_.accepted_stamp){
   status_.last_send_gap_ms=Seconds(now,*status_.accepted_stamp)*1000;
   status_.max_send_gap_ms=std::max(status_.max_send_gap_ms,status_.last_send_gap_ms);
  }
  ++status_.successful_sends;status_.accepted_stamp=now;
  const auto period=Duration(1/config_.command_rate_hz);
  // Retain the configured grid, skip missed slots without catch-up bursts.
  if(command_timer_tick)*next_send_=now+period;
  else {const auto slots=(now-*next_send_)/period+1;*next_send_+=period*slots;}
  status_.target_age_s=0;status_.target_fresh=true;
  // The sample remains measured; a send never substitutes HOME for q/dq.
  bool near=true;for(float error:status_.home_error)near=near&&std::isfinite(error)&&std::abs(error)<=config_.home_tolerance_rad;
  status_.arm_home_ready=status_.feedback_ready&&status_.motors_enabled&&near;
 }
}
} // namespace sim2real
