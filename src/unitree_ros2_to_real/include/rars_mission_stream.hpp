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
inline bool PlanTimestampAllowed(int64_t observed_ns,int64_t now_ns,int64_t cancelled_ns){
 return observed_ns>0&&observed_ns<=now_ns&&observed_ns>cancelled_ns;
}
inline bool ReadyObservePlanAllowed(bool enabled,bool initial_move_seen,const std::string& kind){
 return !enabled||kind=="home"||(kind=="move"&&!initial_move_seen);
}
inline bool PresetSearchPlanAllowed(const std::string& operation,const std::string& phase){
 return (operation=="refine"&&phase=="VIEW_REFINEMENT")||(operation=="scan_step"&&phase=="ARM_SEARCH")||(operation=="scan_return"&&phase=="RETURN_HOME");
}
// SDK velocity limits apply only to the agreed operations in their live phases.
inline bool MotorLimitPlanAllowed(const std::string& operation,const std::string& phase,const std::string& kind){
 if(kind!="move")return false;
 return (operation=="scan_pose"&&phase=="ARM_SCAN_POSE")||
        (operation=="pregrasp"&&phase=="PREGRASP")||
        (operation=="approach"&&phase=="GRASP")||
        (operation=="retreat"&&(phase=="RETREAT"||phase=="WAIT_RETREAT_APPROVAL"||phase=="GRASP"))||
        (operation=="reverse_search"&&phase=="RETURN_SEARCH");
}
// Explicit operator policy; never label these paths collision checked.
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
class ScanHomeReference {
 public:
 void Reset(){q_.reset();pending_=false;}
 void Begin(const std::string& operation,bool returns_to_scan=false){
  Reset();pending_=operation=="scan_pose"||operation=="scan_step"||operation=="scan_return"||operation=="refine"||(operation=="retreat"&&returns_to_scan);
 }
 void Observe(const std::string& state,const std::array<float,7>& measured){
  if(!pending_)return;
  if(state=="SUCCEEDED"){q_=measured;pending_=false;}
  else if(state=="FAILED"||state=="CANCELLED")pending_=false;
 }
 bool Matches(const std::array<float,7>& measured,double tolerance)const{
  if(!q_||!std::isfinite(tolerance)||tolerance<=0)return false;
  for(size_t j=0;j<6;++j)if(!std::isfinite(measured[j])||!std::isfinite((*q_)[j])||std::abs(measured[j]-(*q_)[j])>tolerance)return false;
  return true;
 }
 private:
 std::optional<std::array<float,7>> q_;bool pending_=false;
};
inline bool UncheckedScanHomeAllowed(const std::string& policy,const std::string& operation,
 const std::string& phase,const std::string& kind,bool confirmed_scan,const std::string& previous_state,bool controlled_stop=false){
 return policy=="scan_to_home_unchecked"&&operation=="home"&&kind=="home"&&confirmed_scan&&
        ((phase=="RETURN_HOME"&&previous_state=="SUCCEEDED")||
         (controlled_stop&&previous_state=="CANCELLED"));
}
inline bool ControlledStopHomePhaseAllowed(const std::string& phase){
 return phase=="ARM_RETURN_HOME"||phase=="ARM_HOME_BLOCKED"||phase=="ARM_HOME_SETTLE";
}
// An approximate open-jaw collision result is not physical clearance evidence.
// Use both producer operation and owner health/hold facts, not message metadata alone.
inline bool PhysicalRetreatPlanAllowed(bool qualified,const std::string& operation,
                                      const std::string& phase,bool holding,const std::string& kind){
 return qualified||!(operation=="retreat"||phase=="RETREAT"||(holding&&kind=="move"));
}
// Explicit automatic-cycle authorization; not physical-clearance qualification.
// Other authority/collision/start/limit checks remain mandatory at admission.
inline bool AutomaticRetreatPlanAllowed(bool enabled,const std::string& operation,
                                       const std::string& phase,const std::string& kind,bool ready){
 return enabled&&operation=="retreat"&&(phase=="RETREAT"||phase=="GRASP")&&kind=="move"&&ready;
}
// No SDK, ROS, inference, IK or collision work in this bounded command sampler.
// Admission is owned by ArmOwner; every tick rechecks its authority lease.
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
struct MotionTimeoutSnapshot {
 uint64_t plan_id=0;
 std::array<float,7> target{},final_target{},measured{},velocity{};
 size_t sample_index=0,sample_count=0,checked_joints=0;
 double elapsed_s=0,position_tolerance=0,velocity_tolerance=0,settled_s=0,required_settle_s=0;
};
class MissionStream {
 public:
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
 void Cancel(const AutoHomeStatus& status,const std::string& reason){
  if(status.feedback_ready)Capture(status);
  gripper_.Stop();busy_=false;points_.clear();settled_.reset();state_="CANCELLED";error_=reason;
 }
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
 bool home6(const AutoHomeStatus& status,double tolerance)const{
  if(!initialized_)return status.arm_home_ready;
  if(busy_||!status.feedback_ready||!status.motors_enabled||!status.target_fresh)return false;
  for(size_t j=0;j<6;++j)if(std::abs(status.joints.position[j])>tolerance||std::abs(held_.q[j])>tolerance)return false;
  return true;
 }
 // holding() means a gripper command is retained; it is NOT object evidence.
 bool HoldConfirmed(const AutoHomeStatus& status)const{return cfg_.assessment.enabled&&status.feedback_ready&&assessment_.state()=="GRASPED";}
 // Refresh before admission: unconfirmed contact is informational, invalid feedback is not.
 bool RetreatReady(ArmTime now,const AutoHomeStatus& status){
  ObserveAssessment(now,status);
  return cfg_.assessment.enabled&&!busy_&&holding_&&gripper_.active()&&status.target_fresh&&
         (assessment_.state()=="GRASPED"||assessment_.state()=="NOT_GRASPED");
 }
 void ObserveAssessment(ArmTime now,const AutoHomeStatus& status){
  if((kind_=="close"&&(state_=="EXECUTING"||state_=="SUCCEEDED"))||(holding_&&kind_!="release"))assessment_.Observe(now,status,true,holding_,cfg_.feedback_ttl_s);
  else if(kind_!="release")assessment_.Reset();
 }
 double contact_target_nm()const{return cfg_.gripper_control.contact_torque_nm;}
 const GraspAssessment& assessment()const{return assessment_;}
 const std::string& operation()const{return kind_;}
 // Terminal success may retain an already active hold after a completed HOME.
 // This grants no new trajectory authority and cannot restart a stopped regulator.
 bool CompletedHomeHoldAllowed(const std::string& phase)const{
  return (phase=="GRASP_PRESUMED_SUCCESS"||phase=="TARGET_NOT_GRASPED"||phase=="HOME_RETRY_BLOCKED"||
          phase=="RETURN_NAV_PREPARE"||phase=="RETURN_NAVIGATING"||
          phase=="RETURN_NAV_SETTLE"||phase=="RETURNED_TO_START")&&kind_=="home"&&state_=="SUCCEEDED"&&
         !busy_&&holding_&&gripper_.active();
 }
 bool ReturnNavigationHoldAllowed(const std::string& phase,const AutoHomeStatus& status,double home_tolerance)const{
  return (phase=="RETURN_NAV_PREPARE"||phase=="RETURN_NAVIGATING"||phase=="RETURN_NAV_SETTLE")&&
         CompletedHomeHoldAllowed(phase)&&home6(status,home_tolerance)&&HoldConfirmed(status);
 }
 bool has_command()const{return initialized_;}
 bool busy()const{return busy_;}bool holding()const{return holding_;}
 bool gripper_active()const{return gripper_.active();}
 uint64_t id()const{return last_id_;}const std::string& state()const{return state_;}
 const std::string& error()const{return error_;}
 const std::optional<MotionTimeoutSnapshot>& timeout_snapshot()const{return timeout_snapshot_;}
 const AutoHomeController::Command& command()const{return held_;}
 private:
 void Capture(const AutoHomeStatus& s){
  const float grip=held_.q[6];held_.q=s.joints.position;
  if(holding_)held_.q[6]=grip;else {held_.kp[6]=cfg_.move_kp;held_.kd[6]=cfg_.move_kd;held_.torque[6]=0;}
  initialized_=true;
 }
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
