/**
 * @file measured_gripper_control.hpp
 * @brief Measured gripper control interfaces, state and value helpers.
 */
#pragma once
#include "grasp_assessment.hpp"
namespace sim2real {
// A sampled contact regulator, NOT a motor-side or instantaneous torque limit.
/**
 * @brief Measured gripper config state and value representation used by this component.
 */
struct MeasuredGripperConfig {
 double kp=20,kd=1,close_speed_rad_s=.15,contact_torque_nm=2.2;
 double hold_gain_rad_s_per_nm=.05,hold_deadband_nm=.1,max_target_lead_rad=.15;
};
/**
 * @brief Host gripper target controller driven by newly received, valid feedback frames.
 */
class MeasuredGripperControl {
 public:
 /**
  * @brief Construct MeasuredGripperControl from the supplied dependencies and initial
  *   configuration.
  * @param[in] c C exposing `kp`, `kd`, `close_speed_rad_s`, `contact_torque_nm`,
  *   `hold_gain_rad_s_per_nm`.
  * @param[in] geometry Grasp-assessment geometry used to construct the gripper guard. Initializes
  *   `guard_`.
  * @param[in] closed Closed value checked against `open`.
  * @param[in] open Open value in the representation given by `double open`.
  * @param[in] rate Rate value in the representation given by `double rate`.
  * @param[in] ttl Maximum permitted evidence age in seconds.
  * @throws std::invalid_argument when its explicit validation or runtime guard fails.
  * @throws std::invalid_argument when its explicit validation or runtime guard fails.
  */
 MeasuredGripperControl(MeasuredGripperConfig c,GraspAssessmentConfig geometry,double closed,double open,double rate,double ttl)
 :cfg_(c),guard_(Enabled(geometry)),closed_(closed),open_(open),rate_(rate),ttl_(ttl){
  for(double v:{c.kp,c.kd,c.close_speed_rad_s,c.contact_torque_nm,c.hold_gain_rad_s_per_nm,c.hold_deadband_nm,c.max_target_lead_rad,rate,ttl})
   if(!std::isfinite(v)||v<=0)throw std::invalid_argument("invalid measured gripper control config");
  if(!std::isfinite(closed)||!std::isfinite(open)||closed==open||c.hold_deadband_nm>=c.contact_torque_nm)
   throw std::invalid_argument("invalid measured gripper range/deadband");
 }
 /**
  * @brief Start a new evidence or command episode and reset its previous confirmation state.
  * @param[in] now Unused by this implementation; retained by the declared interface.
  * @param[in] s S exposing `joints`.
  */
 void Begin(ArmTime now,const AutoHomeStatus& s){
  guard_.Reset();active_=true;failed_=contact_=false;frame_=0;stamp_.reset();reason_.clear();
  target_=std::clamp(double(s.joints.position[6]),std::min(closed_,open_),std::max(closed_,open_));
 }
 /**
  * @brief Stop the owned activity and release its pending work through the existing shutdown path.
  */
 void Stop(){active_=false;}
 /**
  * @brief Capture the measured closed-stop target without modifying the raw encoder calibration.
  */
 void CaptureClosedStop(){target_=closed_;}
 /**
  * @brief Update this episode from the supplied measurements and return its current decision.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @param[in] s S exposing `feedback_sequence`, `feedback_stamp`, `joints`.
  * @param[in] authority Whether authority is selected for this operation.
  * @param[in] hold Whether hold is selected for this operation.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 bool Update(ArmTime now,const AutoHomeStatus& s,bool authority,bool hold){
  if(!active_||failed_)return !failed_;
  guard_.Observe(now,s,true,false,ttl_);
  if(!authority||!guard_.torque()){
   failed_=true;active_=false;reason_=authority?guard_.reason():"AUTHORITY_REVOKED";return false;
  }
  // Updating the same received frame never integrates more closing motion.
  if(s.feedback_sequence<=frame_)return true;
  const double dt=stamp_?std::clamp(std::chrono::duration<double>(*s.feedback_stamp-*stamp_).count(),0.,1./rate_):0.;
  stamp_=s.feedback_stamp;frame_=s.feedback_sequence;
  const double tau=*guard_.torque(),q=s.joints.position[6],direction=closed_<open_?-1.:1.;
  if(tau>=cfg_.contact_torque_nm)contact_=true;
  double speed=cfg_.close_speed_rad_s;
  if(contact_||hold){
   const double error=cfg_.contact_torque_nm-tau;
   speed=std::abs(error)<=cfg_.hold_deadband_nm?0.:std::clamp(cfg_.hold_gain_rad_s_per_nm*error,-cfg_.close_speed_rad_s,cfg_.close_speed_rad_s);
  }
  // On a threshold sample there is no further closing increment; overload
  // unwinds the target at bounded speed. Only fresh feedback may resume it.
  if(tau>=cfg_.contact_torque_nm)speed=std::min(0.,speed);
  if(speed>0&&dt>0)speed=std::min(speed,std::max(0.,cfg_.max_target_lead_rad-direction*(target_-q))/dt);
  target_=std::clamp(target_+direction*speed*dt,std::min(closed_,open_),std::max(closed_,open_));
  return true;
 }
 /**
  * @brief Read active from the current stored state.
  * @return Current `active_` value.
  */
 bool active()const{return active_;}
 /**
  * @brief Read failed from the current stored state.
  * @return Current `failed_` value.
  */
 bool failed()const{return failed_;}
 /**
  * @brief Read contact from the current stored state.
  * @return Current `contact_` value.
  */
 bool contact()const{return contact_;}
 /**
  * @brief Read target from the current stored state.
  * @return Current `target_` value.
  */
 double target()const{return target_;}
 /**
  * @brief Read reason from the current stored state.
  * @return Current `reason_` value.
  */
 const std::string& reason()const{return reason_;}
 /**
  * @brief Read config from the current stored state.
  * @return Current `cfg_` value.
  */
 const MeasuredGripperConfig& config()const{return cfg_;}
 private:
 /**
  * @brief Return the supplied grasp-assessment configuration with assessment explicitly enabled.
  * @param[in] c C exposing `enabled`.
  * @return Current `c` value.
  */
 static GraspAssessmentConfig Enabled(GraspAssessmentConfig c){c.enabled=true;return c;}
 MeasuredGripperConfig cfg_;GraspAssessment guard_;double closed_,open_,rate_,ttl_,target_=0;
 bool active_=false,failed_=false,contact_=false;uint64_t frame_=0;std::optional<ArmTime> stamp_;std::string reason_;
};
}
