/**
 * @file grasp_assessment.hpp
 * @brief Grasp assessment interfaces, state and value helpers.
 */
#pragma once
#include "rars_auto_home.hpp"
#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
namespace sim2real {
/**
 * @brief Grasp assessment config state and value representation used by this component.
 */
struct GraspAssessmentConfig {
 bool enabled=false;
 double contact_torque_nm=1.5,min_grasp_width_m=.05,confirmation_duration_s=.5;
 // Legacy field name: negative_tolerance now defines a symmetric closed-zero band.
 double radius=.0375,rod=.040,carriage=.030,angle_limit=1.,negative_tolerance=0.;
};
// Interpretation only: retain raw encoder positions for MIT and diagnostics.
/**
 * @brief Interpretation only: retain raw encoder positions for MIT and diagnostics.
 * @param[in] q Joint or motor position values in radians, in the order and coordinates declared by
 *   the interface.
 * @param[in] tolerance Tolerance value in the representation given by `double tolerance`.
 * @return The result of `std::abs(q)<=tolerance+1e-9?0.:q`.
 */
inline double GripperClosedZero(double q,double tolerance){
 return std::abs(q)<=tolerance+1e-9?0.:q;
}
/**
 * @brief Compute gripper target error after applying the closed-stop interpretation.
 * @param[in] measured Measured value in the representation given by `double measured`.
 * @param[in] commanded Commanded value in the representation given by `double commanded`.
 * @param[in] tolerance Tolerance value in the representation given by `double tolerance`.
 * @return The result of
 *   `std::abs(GripperClosedZero(measured,tolerance)-GripperClosedZero(commanded,tolerance))`.
 */
inline double GripperStartError(double measured,double commanded,double tolerance){
 return std::abs(GripperClosedZero(measured,tolerance)-GripperClosedZero(commanded,tolerance));
}
// Exact scalar port of RarsGripperGeometry.opening_width/linkage_angle_for_width.
// Same YAML geometry; no new jaw calibration. Parity against Python is tested.
/**
 * @brief Exact scalar port of RarsGripperGeometry.opening_width/linkage_angle_for_width.
 *
 * @details Exact scalar port of RarsGripperGeometry.opening_width/linkage_angle_for_width. Same
 *   YAML geometry; no new jaw calibration. Parity against Python is tested.
 * @param[in] q Joint or motor position values in radians, in the order and coordinates declared by
 *   the interface.
 * @param[in] c C exposing `negative_tolerance`, `angle_limit`, `carriage`, `radius`, `rod`.
 * @return The result of
 *   `2*(c.radius*std::cos(theta)+std::sqrt(std::max(0.,c.rod*c.rod-c.radius*c.radius*std::sin(theta)*std::sin(theta))))-c.carriage`.
 * @throws std::invalid_argument when its explicit validation or runtime guard fails.
 * @throws std::invalid_argument when its explicit validation or runtime guard fails.
 */
inline double GripperInnerWidth(double q,const GraspAssessmentConfig& c){
 if(!std::isfinite(q)||q < -c.negative_tolerance-1e-9||q>c.angle_limit+1e-9)throw std::invalid_argument("gripper measured angle invalid");
 q=GripperClosedZero(q,c.negative_tolerance);
 const double x=c.carriage/2.;
 const double cosine=(x*x+c.radius*c.radius-c.rod*c.rod)/(2*x*c.radius);
 if(cosine < -1.-1e-9||cosine>1.+1e-9)throw std::invalid_argument("gripper linkage invalid");
 const double theta=std::acos(std::clamp(cosine,-1.,1.))-q;
 return 2*(c.radius*std::cos(theta)+std::sqrt(std::max(0.,c.rod*c.rod-c.radius*c.radius*std::sin(theta)*std::sin(theta))))-c.carriage;
}
/**
 * @brief Estimate total MIT torque from position/velocity errors and feed-forward torque.
 * @param[in] kp Position-control gains in the declared motor order.
 * @param[in] q_des Q des value in the representation given by `double q_des`.
 * @param[in] q Joint or motor position values in radians, in the order and coordinates declared by
 *   the interface.
 * @param[in] kd Velocity-control gains in the declared motor order.
 * @param[in] dq_des Dq des value in the representation given by `double dq_des`.
 * @param[in] dq Joint or motor angular velocities in rad/s in the declared motor order.
 * @param[in] ff Ff value in the representation given by `double ff`.
 * @return The result of `kp*(q_des-q)+kd*(dq_des-dq)+ff`.
 * @throws std::invalid_argument when its explicit validation or runtime guard fails.
 */
inline double TotalMitTorque(double kp,double q_des,double q,double kd,double dq_des,double dq,double ff){
 for(double v:{kp,q_des,q,kd,dq_des,dq,ff})if(!std::isfinite(v))throw std::invalid_argument("nonfinite MIT term");
 return kp*(q_des-q)+kd*(dq_des-dq)+ff;
}
// Host-side estimate only. No motor-side saturation/configuration API exists in
// this SDK/protocol; sampling q/dq cannot bound changes between host commands.
/**
 * @brief Host-side estimate only.
 *
 * @details Host-side estimate only. No motor-side saturation/configuration API exists in this
 *   SDK/protocol; sampling q/dq cannot bound changes between host commands.
 * @return The constant `false` required by this implementation.
 */
inline constexpr bool ControllerTotalTorqueCapSupported(){return false;}
/**
 * @brief Torque-and-linkage-width evidence used to classify a measured gripper outcome.
 */
class GraspAssessment {
 public:
 /**
  * @brief Construct GraspAssessment from the supplied dependencies and initial configuration.
  * @param[in] cfg Configuration retained by the grasp-assessment state machine. Initializes
  *   `cfg_`.
  * @throws std::invalid_argument when its explicit validation or runtime guard fails.
  * @throws std::invalid_argument when its explicit validation or runtime guard fails.
  */
 explicit GraspAssessment(GraspAssessmentConfig cfg={}):cfg_(cfg){
  for(double v:{cfg_.contact_torque_nm,cfg_.min_grasp_width_m,cfg_.confirmation_duration_s,cfg_.radius,cfg_.rod,cfg_.carriage,cfg_.angle_limit})if(!std::isfinite(v)||v<=0)throw std::invalid_argument("invalid grasp assessment config");
  if(!std::isfinite(cfg_.negative_tolerance)||cfg_.negative_tolerance<0)throw std::invalid_argument("invalid torque direction/tolerance");
 }
 /**
  * @brief Start a new evidence or command episode and reset its previous confirmation state.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  */
 void Begin(ArmTime now){Reset();earliest_=now;}
 /**
  * @brief Clear the current episode state so previous observations cannot complete a new episode.
  */
 void Reset(){earliest_.reset();since_.reset();empty_since_.reset();last_stamp_.reset();last_frame_=0;state_="UNKNOWN";reason_="NO_CLOSE_FEEDBACK";width_.reset();torque_.reset();}
 /**
  * @brief Update cached input evidence without granting authority from an old receipt.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @param[in] s S exposing `communication`, `joints`, `state`, `feedback_ready`, `motors_enabled`.
  * @param[in] active Whether the supplied operation or ownership evidence is currently active.
  * @param[in] complete Whether the current command/trajectory has reached its terminal completion
  *   condition.
  * @param[in] ttl Maximum permitted evidence age in seconds.
  */
 void Observe(ArmTime now,const AutoHomeStatus& s,bool active,bool complete,double ttl){
  if(!cfg_.enabled||!active){Reset();return;}
  const auto& comm=s.communication;const auto& j=s.joints;
  const bool valid=s.state==AutoHomeState::HOLD_HOME&&s.feedback_ready&&s.motors_enabled&&comm.connected&&comm.enabled&&comm.feedback_received&&!comm.watchdog_tripped&&!comm.stm32_watchdog_tripped&&s.feedback_stamp&&
   now>=*s.feedback_stamp&&std::chrono::duration<double>(now-*s.feedback_stamp).count()<=ttl&&j.valid[6]&&j.motor_id[6]==7&&j.error[6]==1&&std::isfinite(j.torque[6]);
  if(!valid){Invalidate("FEEDBACK_INVALID_OR_STALE");return;}
  if(earliest_&&*s.feedback_stamp<*earliest_){Invalidate("FEEDBACK_PREDATES_CLOSE");return;}
  try{width_=GripperInnerWidth(j.position[6],cfg_);}catch(const std::exception&){Invalidate("WIDTH_INVALID");return;}
  torque_=std::abs(j.torque[6]);
  // Use the sequence and receipt time attached to these joint measurements.
  // Repeated snapshots never accumulate confirmation time.
  const auto frame=s.feedback_sequence;
  if(frame==0||frame<last_frame_||(frame>last_frame_&&last_stamp_&&*s.feedback_stamp<*last_stamp_)){Invalidate("FEEDBACK_EPOCH_OR_COUNTER_INVALID");return;}
  const bool satisfied=*torque_>cfg_.contact_torque_nm&&*width_>=cfg_.min_grasp_width_m;
  const bool at_closed_stop=GripperClosedZero(j.position[6],cfg_.negative_tolerance)==0.;
  if(!at_closed_stop)empty_since_.reset();
  if(!satisfied){since_.reset();state_=complete?"NOT_GRASPED":"UNKNOWN";reason_="TORQUE_OR_WIDTH_NOT_SATISFIED";}
  const bool new_sample=frame>last_frame_&&(!last_stamp_||*s.feedback_stamp>*last_stamp_);
  if(!new_sample){
   if(last_stamp_&&std::chrono::duration<double>(now-*last_stamp_).count()>ttl){Invalidate("NO_NEW_FEEDBACK_WITHIN_TTL");return;}
   if(complete&&state_!="GRASPED"){state_="NOT_GRASPED";reason_="CONFIRMATION_NOT_REACHED";}
   MarkEmptyStop(complete);
   return;
  }
  if(last_stamp_&&std::chrono::duration<double>(*s.feedback_stamp-*last_stamp_).count()>ttl){
   since_.reset();empty_since_.reset();
  }
  last_stamp_=s.feedback_stamp;last_frame_=frame;
  if(at_closed_stop&&!empty_since_)empty_since_=s.feedback_stamp;
  if(satisfied){
   if(!since_)since_=s.feedback_stamp;
   const bool confirmed=std::chrono::duration<double>(*s.feedback_stamp-*since_).count()>=cfg_.confirmation_duration_s;
   state_=confirmed?"GRASPED":complete?"NOT_GRASPED":"UNKNOWN";reason_=confirmed?"TORQUE_WIDTH_CONFIRMED_PRELIMINARY":"CONFIRMATION_PENDING";
  }else{since_.reset();state_=complete?"NOT_GRASPED":"UNKNOWN";reason_="TORQUE_OR_WIDTH_NOT_SATISFIED";}
  MarkEmptyStop(complete);
 }
 /**
  * @brief Read state from the current stored state.
  * @return Current `state_` value.
  */
 const std::string& state()const{return state_;}
 /**
  * @brief Read reason from the current stored state.
  * @return Current `reason_` value.
  */
 const std::string& reason()const{return reason_;}
 /**
  * @brief Read width from the current stored state.
  * @return Current `width_` value.
  */
 std::optional<double> width()const{return width_;}
 /**
  * @brief Read torque from the current stored state.
  * @return Current `torque_` value.
  */
 std::optional<double> torque()const{return torque_;}
 /**
  * @brief Read confirmation seconds from the current stored state.
  * @return The result of
  *   `since_&&last_stamp_?std::chrono::duration<double>(*last_stamp_-*since_).count():0.`.
  */
 double confirmation_seconds()const{return since_&&last_stamp_?std::chrono::duration<double>(*last_stamp_-*since_).count():0.;}
 private:
 /**
  * @brief Report an empty closed stop only after its measured confirmation interval.
  * @param[in] complete Whether the current command/trajectory has reached its terminal completion
  *   condition.
  */
 void MarkEmptyStop(bool complete){
  if(complete&&state_=="NOT_GRASPED"&&empty_since_&&last_stamp_&&
     std::chrono::duration<double>(*last_stamp_-*empty_since_).count()>=cfg_.confirmation_duration_s)
   reason_="EMPTY_AT_CLOSED_STOP";
 }
 /**
  * @brief Revoke the current cached evidence and preserve a diagnostic reason.
  * @param[in] why Why text used by this operation.
  */
 void Invalidate(const char* why){since_.reset();empty_since_.reset();state_="UNKNOWN";reason_=why;width_.reset();torque_.reset();}
 GraspAssessmentConfig cfg_;std::optional<ArmTime> earliest_,since_,empty_since_,last_stamp_;uint64_t last_frame_=0;
 std::string state_="UNKNOWN",reason_="NO_CLOSE_FEEDBACK";std::optional<double> width_,torque_;
};
} // namespace sim2real
