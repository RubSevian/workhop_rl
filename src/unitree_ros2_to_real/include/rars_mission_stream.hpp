/**
 * @file rars_mission_stream.hpp
 * @brief Rars mission stream interfaces, state and value helpers.
 */
#pragma once
#include "rars_auto_home.hpp"
#include "grasp_assessment.hpp"
#include "measured_gripper_control.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
namespace sim2real {
// Trajectory preparation has no heartbeat TTL. Cancellation is a time fence,
// including queued HOME plans that otherwise have controlled-stop authority.
/**
 * @brief Trajectory preparation has no heartbeat TTL.
 *
 * @details Trajectory preparation has no heartbeat TTL. Cancellation is a time fence, including
 *   queued HOME plans that otherwise have controlled-stop authority.
 * @param[in] observed_ns Host-monotonic observation timestamp in nanoseconds, not the current
 *   getter time.
 * @param[in] now_ns Current host-monotonic time in nanoseconds.
 * @param[in] cancelled_ns Timestamp or duration in nanoseconds used for cancelled.
 * @return The result of `observed_ns>0&&observed_ns<=now_ns&&observed_ns>cancelled_ns`.
 */
inline bool PlanTimestampAllowed(int64_t observed_ns,int64_t now_ns,int64_t cancelled_ns){
 return observed_ns>0&&observed_ns<=now_ns&&observed_ns>cancelled_ns;
}
/**
 * @brief Allow HOME or the first initial move while the optional ready-observe restriction is
 *   active.
 * @param[in] enabled Whether the caller requests the feature or output path to be enabled.
 * @param[in] initial_move_seen Whether initial move seen is selected for this operation.
 * @param[in] kind Kind text used by this operation.
 * @return The result of `!enabled||kind=="home"||(kind=="move"&&!initial_move_seen)`.
 */
inline bool ReadyObservePlanAllowed(bool enabled,bool initial_move_seen,const std::string& kind){
 return !enabled||kind=="home"||(kind=="move"&&!initial_move_seen);
}
/**
 * @brief Restrict preset refinement, scan-step and scan-return plans to their admitted mission
 *   phases.
 * @param[in] operation Operation text used by this operation.
 * @param[in] phase Phase text used by this operation.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
inline bool PresetSearchPlanAllowed(const std::string& operation,const std::string& phase){
 return (operation=="refine"&&phase=="VIEW_REFINEMENT")||(operation=="scan_step"&&phase=="ARM_SEARCH")||(operation=="scan_return"&&phase=="RETURN_HOME");
}
// SDK velocity limits apply only to the agreed operations in their live phases.
/**
 * @brief SDK velocity limits apply only to the agreed operations in their live phases.
 * @param[in] operation Operation text used by this operation.
 * @param[in] phase Phase text used by this operation.
 * @param[in] kind Kind text used by this operation.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
inline bool MotorLimitPlanAllowed(const std::string& operation,const std::string& phase,const std::string& kind){
 if(kind!="move")return false;
 return (operation=="scan_pose"&&phase=="ARM_SCAN_POSE")||
        (operation=="pregrasp"&&phase=="PREGRASP")||
        (operation=="approach"&&phase=="GRASP")||
        (operation=="retreat"&&(phase=="RETREAT"||phase=="WAIT_RETREAT_APPROVAL"||phase=="GRASP"))||
        (operation=="reverse_search"&&phase=="RETURN_SEARCH");
}
// Explicit operator policy; never label these paths collision checked.
/**
 * @brief Explicit operator policy; never label these paths collision checked.
 * @param[in] policy Policy text used by this operation.
 * @param[in] operation Operation text used by this operation.
 * @param[in] phase Phase text used by this operation.
 * @param[in] kind Kind text used by this operation.
 * @param[in] holding Whether holding is selected for this operation.
 * @param[in] points Points exposing `front`.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
inline bool UncheckedSearchPlanAllowed(const std::string& policy,const std::string& operation,
 const std::string& phase,const std::string& kind,bool holding,
 const std::vector<std::array<float,7>>& points){
 if(policy!="preset_search_unchecked"||kind!="move"||holding||points.size()<2)return false;
 if(operation=="scan_pose")return phase=="ARM_SCAN_POSE";
 if(!PresetSearchPlanAllowed(operation,phase))return false;
 // Search sweeps may move only joint 1; do not admit arbitrary arm paths.
 for(const auto& q:points)for(size_t j=1;j<7;++j)
  if(!std::isfinite(q[j])||std::abs(q[j]-points.front()[j])>1e-6F)return false;
 return true;
}
// Owner-local evidence: a cancelled/incomplete move never creates a scan reference.
/**
 * @brief Scan home reference state and value representation used by this component.
 */
class ScanHomeReference {
 public:
 /**
  * @brief Clear the current episode state so previous observations cannot complete a new episode.
  */
 void Reset(){q_.reset();pending_=false;}
 /**
  * @brief Start a new evidence or command episode and reset its previous confirmation state.
  * @param[in] operation Operation text used by this operation.
  * @param[in] returns_to_scan Whether returns to scan is selected for this operation.
  */
 void Begin(const std::string& operation,bool returns_to_scan=false){
  Reset();pending_=operation=="scan_pose"||operation=="scan_step"||operation=="scan_return"||operation=="refine"||(operation=="retreat"&&returns_to_scan);
 }
 /**
  * @brief Update cached input evidence without granting authority from an old receipt.
  * @param[in] state State snapshot consumed or populated by this operation; ownership is determined
  *   by the parameter qualifiers.
  * @param[in] measured Measured elements in the ordering required by the declared container type.
  */
 void Observe(const std::string& state,const std::array<float,7>& measured){
  if(!pending_)return;
  if(state=="SUCCEEDED"){q_=measured;pending_=false;}
  else if(state=="FAILED"||state=="CANCELLED")pending_=false;
 }
 /**
  * @brief Require a stored finite scan reference and six measured joints within the positive
  *   tolerance.
  * @param[in] measured Measured elements in the ordering required by the declared container type.
  * @param[in] tolerance Tolerance value in the representation given by `double tolerance`.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 bool Matches(const std::array<float,7>& measured,double tolerance)const{
  if(!q_||!std::isfinite(tolerance)||tolerance<=0)return false;
  for(size_t j=0;j<6;++j)if(!std::isfinite(measured[j])||!std::isfinite((*q_)[j])||std::abs(measured[j]-(*q_)[j])>tolerance)return false;
  return true;
 }
 private:
 std::optional<std::array<float,7>> q_;bool pending_=false;
};
/**
 * @brief Admit unchecked scan-to-HOME only for the confirmed scan and allowed completed/cancelled
 *   predecessor.
 * @param[in] policy Policy text used by this operation.
 * @param[in] operation Operation text used by this operation.
 * @param[in] phase Phase text used by this operation.
 * @param[in] kind Kind text used by this operation.
 * @param[in] confirmed_scan Whether confirmed scan is selected for this operation.
 * @param[in] previous_state Previous state text used by this operation.
 * @param[in] controlled_stop Whether controlled stop is selected for this operation.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
inline bool UncheckedScanHomeAllowed(const std::string& policy,const std::string& operation,
 const std::string& phase,const std::string& kind,bool confirmed_scan,const std::string& previous_state,bool controlled_stop=false){
 return policy=="scan_to_home_unchecked"&&operation=="home"&&kind=="home"&&confirmed_scan&&
        ((phase=="RETURN_HOME"&&previous_state=="SUCCEEDED")||
         (controlled_stop&&previous_state=="CANCELLED"));
}
/**
 * @brief Recognize the arm return, blocked and settling phases that permit controlled-stop HOME.
 * @param[in] phase Phase text used by this operation.
 * @return The result of
 *   `phase=="ARM_RETURN_HOME"||phase=="ARM_HOME_BLOCKED"||phase=="ARM_HOME_SETTLE"`.
 */
inline bool ControlledStopHomePhaseAllowed(const std::string& phase){
 return phase=="ARM_RETURN_HOME"||phase=="ARM_HOME_BLOCKED"||phase=="ARM_HOME_SETTLE";
}
// An approximate open-jaw collision result is not physical clearance evidence.
// Use both producer operation and owner health/hold facts, not message metadata alone.
/**
 * @brief An approximate open-jaw collision result is not physical clearance evidence.
 *
 * @details An approximate open-jaw collision result is not physical clearance evidence. Use both
 *   producer operation and owner health/hold facts, not message metadata alone.
 * @param[in] qualified Whether qualified is selected for this operation.
 * @param[in] operation Operation text used by this operation.
 * @param[in] phase Phase text used by this operation.
 * @param[in] holding Whether holding is selected for this operation.
 * @param[in] kind Kind text used by this operation.
 * @return The result of
 *   `qualified||!(operation=="retreat"||phase=="RETREAT"||(holding&&kind=="move"))`.
 */
inline bool PhysicalRetreatPlanAllowed(bool qualified,const std::string& operation,
                                      const std::string& phase,bool holding,const std::string& kind){
 return qualified||!(operation=="retreat"||phase=="RETREAT"||(holding&&kind=="move"));
}
// Explicit automatic-cycle authorization; not physical-clearance qualification.
// Other authority/collision/start/limit checks remain mandatory at admission.
/**
 * @brief Explicit automatic-cycle authorization; not physical-clearance qualification.
 *
 * @details Explicit automatic-cycle authorization; not physical-clearance qualification. Other
 *   authority/collision/start/limit checks remain mandatory at admission.
 * @param[in] enabled Whether the caller requests the feature or output path to be enabled.
 * @param[in] operation Operation text used by this operation.
 * @param[in] phase Phase text used by this operation.
 * @param[in] kind Kind text used by this operation.
 * @param[in] ready Whether ready is selected for this operation.
 * @return The result of
 *   `enabled&&operation=="retreat"&&(phase=="RETREAT"||phase=="GRASP")&&kind=="move"&&ready`.
 */
inline bool AutomaticRetreatPlanAllowed(bool enabled,const std::string& operation,
                                       const std::string& phase,const std::string& kind,bool ready){
 return enabled&&operation=="retreat"&&(phase=="RETREAT"||phase=="GRASP")&&kind=="move"&&ready;
}
// No SDK, ROS, inference, IK or collision work in this bounded command sampler.
// Admission is owned by ArmOwner; every tick rechecks its authority lease.
/**
 * @brief Mission stream config state and value representation used by this component.
 */
struct MissionStreamConfig {
 std::array<double,6> lower{},upper{},velocity{};
 std::optional<std::array<double,6>> search_velocity, motor_velocity;
 rars_arm::RarsArm::MotorValues kp{},kd{};
 double gripper_velocity=2,rate=100, start_tolerance=.025, reached_tolerance=.025, settled_velocity=.035;
 double settle_s=.2, completion_timeout_s=5.5, max_duration_s=60;
 double closed=0,open=1;
 MeasuredGripperConfig gripper_control;
 double move_kp=20,move_kd=1;
 double close_duration_s=8.,hard_stop=.01;
 GraspAssessmentConfig assessment;double feedback_ttl_s=.1;
};
/**
 * @brief Motion timeout snapshot state and value representation used by this component.
 */
struct MotionTimeoutSnapshot {
 uint64_t plan_id=0;
 std::array<float,7> target{},final_target{},measured{},velocity{};
 size_t sample_index=0,sample_count=0,checked_joints=0;
 double elapsed_s=0,position_tolerance=0,velocity_tolerance=0,settled_s=0,required_settle_s=0;
};
/**
 * @brief Admitted arm-trajectory stream with measured gripper control and completion evidence.
 */
class MissionStream {
 public:
 /**
  * @brief Construct MissionStream from the supplied dependencies and initial configuration.
  * @param[in] config Configuration defining this instance limits, timing and transport behavior.
  * @throws std::invalid_argument when its explicit validation or runtime guard fails.
  * @throws std::invalid_argument when its explicit validation or runtime guard fails.
  * @throws std::invalid_argument when its explicit validation or runtime guard fails.
  */
 explicit MissionStream(MissionStreamConfig config):cfg_(config),assessment_(config.assessment),gripper_(config.gripper_control,config.assessment,config.closed,config.open,config.rate,config.feedback_ttl_s){
  if(config.gripper_control.close_speed_rad_s>config.gripper_velocity)throw std::invalid_argument("closing speed exceeds SDK limit");
  for(size_t j=0;j<6;++j)if(!std::isfinite(cfg_.lower[j])||!std::isfinite(cfg_.upper[j])||cfg_.lower[j]>=cfg_.upper[j]||!std::isfinite(cfg_.velocity[j])||cfg_.velocity[j]<=0)throw std::invalid_argument("invalid mission joint limits");
  for(double value:{cfg_.rate,cfg_.gripper_velocity,cfg_.start_tolerance,cfg_.reached_tolerance,cfg_.max_duration_s,cfg_.settle_s,cfg_.completion_timeout_s,cfg_.close_duration_s})if(!std::isfinite(value)||value<=0)throw std::invalid_argument("invalid mission stream setting");
  held_.kp=cfg_.kp;held_.kd=cfg_.kd;
  if(cfg_.motor_velocity)for(double v:*cfg_.motor_velocity)if(!std::isfinite(v)||v<=0)throw std::invalid_argument("invalid motor velocity");
  if(cfg_.search_velocity)for(double v:*cfg_.search_velocity)if(!std::isfinite(v)||v<=0)throw std::invalid_argument("invalid search velocity");
 }
 bool CompletedBoxHoldAllowed(const AutoHomeStatus& status)const{
  if(state_!="SUCCEEDED"||busy_||holding()||!status.feedback_ready||!status.target_fresh||!status.motors_enabled)return false;
  for(size_t j=0;j<7;++j)if(!std::isfinite(status.joints.position[j])||std::abs(status.joints.position[j]-held_.q[j])>cfg_.reached_tolerance)return false;
  return true;
 }

 /**
  * @brief Start a new owned operation after its supplied inputs have been validated.
  * @param[in] id Id value checked against `last_id_`.
  * @param[in] kind Kind text used by this operation.
  * @param[in] points Points exposing `back`.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @param[in] status Status exposing `feedback_ready`, `motors_enabled`, `target_fresh`, `joints`.
  * @param[in] search Whether search is selected for this operation.
  * @param[in] motor_limits Whether motor limits is selected for this operation.
  * @param[in,out] rejection Rejection text used by this operation.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 bool Start(uint64_t id,const std::string& kind,const std::vector<std::array<float,7>>& points,
            ArmTime now,const AutoHomeStatus& status,bool search=false,bool motor_limits=false,
            std::string* rejection=nullptr){
  const auto reject=[&](const char* code,size_t sample=0,size_t motor=0){
   if(rejection){
    *rejection=code;
    if(motor)*rejection+=":sample="+std::to_string(sample)+":motor="+std::to_string(motor);
   }
   return false;
  };
  if(rejection)rejection->clear();
  if((search&&motor_limits)||(search&&!cfg_.search_velocity)||(motor_limits&&!cfg_.motor_velocity))return reject("TRAJECTORY_LIMIT_PROFILE");
  const auto& velocity=search?*cfg_.search_velocity:(motor_limits?*cfg_.motor_velocity:cfg_.velocity);
  if(id<=last_id_)return reject("TRAJECTORY_ID_NOT_NEW");
  if(busy_)return reject("TRAJECTORY_OWNER_BUSY");
  if(!status.feedback_ready)return reject("TRAJECTORY_FEEDBACK_UNAVAILABLE");
  if(!status.motors_enabled)return reject("TRAJECTORY_MOTORS_DISABLED");
  if(!status.target_fresh)return reject("TRAJECTORY_TARGET_STALE");
  if(kind!="move"&&kind!="home"&&kind!="close"&&kind!="release")return reject("TRAJECTORY_KIND_INVALID");
  if(points.size()<2||points.size()>size_t(cfg_.rate*cfg_.max_duration_s)+1)return reject("TRAJECTORY_SAMPLE_COUNT");
  if(kind=="close"&&holding_)return reject("TRAJECTORY_CLOSE_WHILE_HOLDING");
  const bool release=kind=="release";
  if(release){
   ObserveAssessment(now,status);
   if(!holding_||!gripper_.active())return reject("RETRY_RELEASE_HOLD_INACTIVE");
   if(assessment_.reason()!="EMPTY_AT_CLOSED_STOP")return reject("RETRY_RELEASE_EMPTY_UNCONFIRMED");
  }
  for(size_t n=0;n<points.size();++n)for(size_t j=0;j<7;++j){
   const double q=points[n][j];
   if(!std::isfinite(q))return reject("TRAJECTORY_NONFINITE",n+1,j+1);
   if((j<6&&(q<cfg_.lower[j]||q>cfg_.upper[j]))||
      (j==6&&(q<std::min(cfg_.closed,cfg_.open)||q>std::max(cfg_.closed,cfg_.open))))
    return reject("TRAJECTORY_POSITION_LIMIT",n+1,j+1);
   if(n==0&&!(holding_&&j==6&&!release)){
    const double error=j==6?GripperStartError(status.joints.position[j]-cfg_.closed,q-cfg_.closed,cfg_.assessment.negative_tolerance):std::abs(q-status.joints.position[j]);
    if(!std::isfinite(error)||error>cfg_.start_tolerance+1e-9)return reject("TRAJECTORY_START_MISMATCH",n+1,j+1);
   }
   if(n&&std::abs(q-points[n-1][j])*cfg_.rate>(j<6?velocity[j]:cfg_.gripper_velocity)+1e-5)
    return reject("TRAJECTORY_VELOCITY_LIMIT",n+1,j+1);
   if(holding_&&!release&&j==6&&((n==0&&std::abs(q-held_.q[6])>cfg_.start_tolerance)||(n&&std::abs(q-points[0][6])>1e-5)))
    return reject("TRAJECTORY_HOLD_CHANGED",n+1,j+1);
   if((kind=="close"||release)&&j<6&&std::abs(q-points[0][j])>1e-5)
    return reject("TRAJECTORY_ARM_NOT_STATIONARY",n+1,j+1);
  }
  if(release&&(cfg_.open>cfg_.closed?1.:-1.)*(points.back()[6]-status.joints.position[6]) < -cfg_.start_tolerance)
   return reject("RETRY_RELEASE_DIRECTION");
  if(kind=="home")for(size_t j=0;j<6;++j)if(std::abs(points.back()[j])>1e-6)
   return reject("TRAJECTORY_HOME_ENDPOINT",points.size(),j+1);
  if(release){holding_=false;gripper_.Stop();}
  if(kind=="close"){assessment_.Begin(now);gripper_.Begin(now,status);}
  Capture(status);last_id_=id;kind_=kind;points_=points;started_=now;settled_.reset();
  timeout_snapshot_.reset();next_index_=0;busy_=true;state_="EXECUTING";error_.clear();return true;
 }
 /**
  * @brief Capture available measured pose, stop gripper control and cancel the retained trajectory
  *   with its diagnostic.
  * @param[in] status Status exposing `feedback_ready`.
  * @param[in] reason Diagnostic reason identifying why the operation is rejected, stopped or
  *   invalidated.
  */
 void Cancel(const AutoHomeStatus& status,const std::string& reason){
  if(status.feedback_ready)Capture(status);
  gripper_.Stop();busy_=false;points_.clear();settled_.reset();state_="CANCELLED";error_=reason;
 }
 /**
  * @brief Advance the current control state using the supplied time and accepted input evidence.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @param[in] status Status exposing `feedback_ready`, `joints`.
  * @param[in] authority Whether authority is selected for this operation.
  * @return Current `held_` value.
  */
 AutoHomeController::Command Tick(ArmTime now,const AutoHomeStatus& status,bool authority){
  if(!initialized_)Capture(status);
  ObserveAssessment(now,status);
  
  if(gripper_.active()&&!gripper_.Update(now,status,authority,holding_)){
   // With untrustworthy contact feedback, remove positional closing effort.
   // Do not automatically resume this operation when feedback returns.
   if(!authority&&status.feedback_ready)Capture(status);
   holding_=false;gripper_.Stop();busy_=false;points_.clear();settled_.reset();
   error_="gripper_control:"+gripper_.reason();assessment_.Reset();
   held_.kp[6]=0;held_.kd[6]=cfg_.gripper_control.kd;held_.torque[6]=0;
   state_=authority?"FAILED":"CANCELLED";return held_;
  }
  if(busy_&&!authority)Cancel(status,"authority_revoked");
  if(gripper_.active())ApplyGripper();
  if(!busy_)return held_;
  const double elapsed=std::chrono::duration<double>(now-started_).count();
  // No burst/catch-up sends after a
  // callback delay: advance at most one checked sample, without a new 20ms
  // cancellation threshold. Existing SDK feedback/authority watchdogs remain.
  const auto index=std::min({points_.size()-1,size_t(std::max(0.,elapsed)*cfg_.rate),next_index_});
  next_index_=index+1;
  held_.q=points_[index];
  if(gripper_.active())ApplyGripper();
  if(kind_=="close"){
   const double sign=cfg_.open>cfg_.closed?1:-1;
   const bool at_stop=sign*(GripperClosedZero(status.joints.position[6],cfg_.assessment.negative_tolerance)-cfg_.closed)<cfg_.hard_stop;
   // Contact switches to regulation immediately, but leaves the confirmation
   // interval available before reporting a completed close to Mission.
   if(at_stop){gripper_.CaptureClosedStop();ApplyGripper();}
   if(gripper_.contact())holding_=true;
   if(at_stop||elapsed>=cfg_.close_duration_s||(holding_&&cfg_.assessment.enabled&&assessment_.state()=="GRASPED")){
    holding_=true;busy_=false;state_="SUCCEEDED";
    ObserveAssessment(now,status); // Publish final assessment with command completion.
   }
  }else if(index==points_.size()-1){
   bool reached=true;for(size_t j=0;j<((holding_||kind_=="home")?6u:7u);++j)reached=reached&&std::abs(status.joints.position[j]-held_.q[j])<=cfg_.reached_tolerance&&std::abs(status.joints.velocity[j])<=cfg_.settled_velocity;
   if(reached){if(!settled_)settled_=now;
    if(std::chrono::duration<double>(now-*settled_).count()>=cfg_.settle_s){busy_=false;state_="SUCCEEDED";}
   }else settled_.reset();
  }
  if(busy_&&elapsed>(kind_=="close"?cfg_.close_duration_s:points_.size()/cfg_.rate)+cfg_.completion_timeout_s){
   // Preserve the commanded target before Cancel captures measured angles.
   timeout_snapshot_=MotionTimeoutSnapshot{last_id_,held_.q,points_.back(),status.joints.position,status.joints.velocity,
    index,points_.size(),(holding_||kind_=="home")?6u:7u,elapsed,cfg_.reached_tolerance,cfg_.settled_velocity,
    settled_?std::chrono::duration<double>(now-*settled_).count():0.,cfg_.settle_s};
   Cancel(status,"trajectory_feedback_timeout");state_="FAILED";
  }
  return held_;
 }
 /**
  * @brief Check measured and held six-axis HOME tolerance without requiring the gripper target to
  *   be zero.
  * @param[in] status Status exposing `arm_home_ready`, `feedback_ready`, `motors_enabled`,
  *   `target_fresh`, `joints`.
  * @param[in] tolerance Tolerance value in the representation given by `double tolerance`.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 bool home6(const AutoHomeStatus& status,double tolerance)const{
  if(!initialized_)return status.arm_home_ready;
  if(busy_||!status.feedback_ready||!status.motors_enabled||!status.target_fresh)return false;
  for(size_t j=0;j<6;++j)if(std::abs(status.joints.position[j])>tolerance||std::abs(held_.q[j])>tolerance)return false;
  return true;
 }
 // holding() means a gripper command is retained; it is NOT object evidence.
 /**
  * @brief holding() means a gripper command is retained; it is NOT object evidence.
  * @param[in] status Status exposing `feedback_ready`.
  * @return The result of
  *   `cfg_.assessment.enabled&&status.feedback_ready&&assessment_.state()=="GRASPED"`.
  */
 bool HoldConfirmed(const AutoHomeStatus& status)const{return cfg_.assessment.enabled&&status.feedback_ready&&assessment_.state()=="GRASPED";}
 // Refresh before admission: unconfirmed contact is informational, invalid feedback is not.
 /**
  * @brief Refresh before admission: unconfirmed contact is informational, invalid feedback is not.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @param[in] status Status exposing `target_fresh`.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 bool RetreatReady(ArmTime now,const AutoHomeStatus& status){
  ObserveAssessment(now,status);
  return cfg_.assessment.enabled&&!busy_&&holding_&&gripper_.active()&&status.target_fresh&&
         (assessment_.state()=="GRASPED"||assessment_.state()=="NOT_GRASPED");
 }
 /**
  * @brief Observe assessment.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @param[in] status Status value in the representation given by `const AutoHomeStatus& status`.
  */
 void ObserveAssessment(ArmTime now,const AutoHomeStatus& status){
  if((kind_=="close"&&(state_=="EXECUTING"||state_=="SUCCEEDED"))||(holding_&&kind_!="release"))assessment_.Observe(now,status,true,holding_,cfg_.feedback_ttl_s);
  else if(kind_!="release")assessment_.Reset();
 }
 /**
  * @brief Read contact target nm from the current stored state.
  * @return The result of `cfg_.gripper_control.contact_torque_nm`.
  */
 double contact_target_nm()const{return cfg_.gripper_control.contact_torque_nm;}
 /**
  * @brief Read assessment from the current stored state.
  * @return Current `assessment_` value.
  */
 const GraspAssessment& assessment()const{return assessment_;}
 /**
  * @brief Read operation from the current stored state.
  * @return Current `kind_` value.
  */
 const std::string& operation()const{return kind_;}
 // Terminal success may retain an already active hold after a completed HOME.
 // This grants no new trajectory authority and cannot restart a stopped regulator.
 /**
  * @brief Terminal success may retain an already active hold after a completed HOME.
  *
  * @details Terminal success may retain an already active hold after a completed HOME. This grants
  *   no new trajectory authority and cannot restart a stopped regulator.
  * @param[in] phase Phase text used by this operation.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 bool CompletedHomeHoldAllowed(const std::string& phase)const{
  return (phase=="GRASP_PRESUMED_SUCCESS"||phase=="TARGET_NOT_GRASPED"||phase=="HOME_RETRY_BLOCKED"||
          phase=="RETURN_NAV_PREPARE"||phase=="RETURN_NAVIGATING"||
          phase=="RETURN_NAV_SETTLE"||phase=="RETURNED_TO_START")&&kind_=="home"&&state_=="SUCCEEDED"&&
         !busy_&&holding_&&gripper_.active();
 }
 /**
  * @brief Check whether the same mission may retain arm HOME during return navigation.
  * @param[in] phase Phase text used by this operation.
  * @param[in] status Status value in the representation given by `const AutoHomeStatus& status`.
  * @param[in] home_tolerance Home tolerance value in the representation given by `double
  *   home_tolerance`.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 bool ReturnNavigationHoldAllowed(const std::string& phase,const AutoHomeStatus& status,double home_tolerance)const{
  return (phase=="RETURN_NAV_PREPARE"||phase=="RETURN_NAVIGATING"||phase=="RETURN_NAV_SETTLE")&&
         CompletedHomeHoldAllowed(phase)&&home6(status,home_tolerance)&&HoldConfirmed(status);
 }
 /**
  * @brief Read has command from the current stored state.
  * @return Current `initialized_` value.
  */
 bool has_command()const{return initialized_;}
 /**
  * @brief Read busy from the current stored state.
  * @return Current `busy_` value.
  */
 bool busy()const{return busy_;}
 /**
  * @brief Read holding from the current stored state.
  * @return Current `holding_` value.
  */
 bool holding()const{return holding_;}
 /**
  * @brief Read gripper active from the current stored state.
  * @return The result of `gripper_.active()`.
  */
 bool gripper_active()const{return gripper_.active();}
 /**
  * @brief Read id from the current stored state.
  * @return Current `last_id_` value.
  */
 uint64_t id()const{return last_id_;}
 /**
  * @brief Read state from the current stored state.
  * @return Current `state_` value.
  */
 const std::string& state()const{return state_;}
 /**
  * @brief Read error from the current stored state.
  * @return Current `error_` value.
  */
 const std::string& error()const{return error_;}
 /**
  * @brief Read timeout snapshot from the current stored state.
  * @return Current `timeout_snapshot_` value.
  */
 const std::optional<MotionTimeoutSnapshot>& timeout_snapshot()const{return timeout_snapshot_;}
 /**
  * @brief Read command from the current stored state.
  * @return Current `held_` value.
  */
 const AutoHomeController::Command& command()const{return held_;}
 private:
 /**
  * @brief Capture measured arm pose while preserving an active held-gripper target.
  * @param[in] s S exposing `joints`.
  */
 void Capture(const AutoHomeStatus& s){
  const float grip=held_.q[6];held_.q=s.joints.position;
  if(holding_)held_.q[6]=grip;else {held_.kp[6]=cfg_.move_kp;held_.kd[6]=cfg_.move_kd;held_.torque[6]=0;}
  initialized_=true;
 }
 /**
  * @brief Apply gripper.
  */
 void ApplyGripper(){held_.q[6]=gripper_.target();held_.kp[6]=cfg_.gripper_control.kp;held_.kd[6]=cfg_.gripper_control.kd;held_.torque[6]=0;}
 MissionStreamConfig cfg_;GraspAssessment assessment_;MeasuredGripperControl gripper_;AutoHomeController::Command held_;
 std::vector<std::array<float,7>> points_;
 std::optional<MotionTimeoutSnapshot> timeout_snapshot_;
 ArmTime started_{};std::optional<ArmTime> settled_;
 bool initialized_=false,busy_=false,holding_=false;uint64_t last_id_=0;
 size_t next_index_=0;
 std::string kind_,state_="IDLE",error_;
};
} // namespace sim2real
