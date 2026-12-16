/**
 * @file rars_r3_owner.cpp
 * @brief Rars r3 owner component implementation and executable support.
 */
#include "rars_auto_home.hpp"
#include "rars_mission_stream.hpp"
#include "mission_plan_identity.hpp"
#include "mission_health_freshness.hpp"
#include "retreat_trial.hpp"
#include "optional_yaml_scalar.hpp"
#include "process_memory_lock.hpp"
#include <regex>
#include <sstream>
#include <future>
#include "rars_bridge.hpp"
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <rars01_state_interfaces/msg/arm_fast_state.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <yaml-cpp/yaml.h>
#include <filesystem>
#include <fstream>
#include <algorithm>
#include <cmath>
using namespace sim2real;
namespace {
/**
 * @brief Convert the supplied steady-clock duration to integer nanoseconds.
 * @param[in] t Steady-clock instant; compare only with timestamps from the same clock domain.
 * @return The result of
 *   `std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count()`.
 */
int64_t Ns(ArmTime t){return std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count();}
/**
 * @brief Copy a fixed-size value array into a vector without changing its element order.
 * @param[in] a A elements in the ordering required by the declared container type.
 * @return The result of `std::vector<T>(a.begin(),a.end())`.
 */
template<class T,size_t N> std::vector<T> Values(const std::array<T,N>& a){return std::vector<T>(a.begin(),a.end());}
/**
 * @brief Read the current Linux boot ID, rejecting unavailable or empty boot identity.
 * @return Current `id` value.
 * @throws std::runtime_error when its explicit validation or runtime guard fails.
 */
std::string BootId(){std::ifstream file("/proc/sys/kernel/random/boot_id");std::string id;std::getline(file,id);if(id.empty())throw std::runtime_error("Cannot read boot ID");return id;}
/**
 * @brief Sdk home transport state and value representation used by this component.
 */
class SdkHomeTransport final:public AutoHomeTransport {
 public:
 /**
  * @brief Construct SdkHomeTransport from the supplied dependencies and initial configuration.
  * @param sdk Arm SDK interface retained by reference for transport operations. Initializes
  *   `sdk_`.
  */
 explicit SdkHomeTransport(rars_arm::RarsArm& sdk):sdk_(sdk){}
 /**
  * @brief Read connect from the current stored state.
  * @return The result of `sdk_.connect()`.
  */
 bool Connect() override{return sdk_.connect();}
 /**
  * @brief Read enable from the current stored state.
  * @return The result of `sdk_.enable()`.
  */
 bool Enable() override{return sdk_.enable();}
 /**
  * @brief Read disable from the current stored state.
  * @return The result of `sdk_.disable()`.
  */
 bool Disable() override{return sdk_.disable();}
 /**
  * @brief Send the supplied command through this interface after its caller-side authority checks.
  * @param[in] q Joint or motor position values in radians, in the order and coordinates declared by
  *   the interface.
  * @return The result of `sdk_.sendPositionTargets(q)`.
  */
 bool Send(const rars_arm::RarsArm::MotorValues& q) override{return sdk_.sendPositionTargets(q);}
 std::optional<ArmTime> ControlStreamStartedAt() const override{return sdk_.controlStreamStartedAt();}
 /**
  * @brief Send arm targets with the explicitly supplied control gains through the transport
  *   boundary.
  * @param[in] q Joint or motor position values in radians, in the order and coordinates declared by
  *   the interface.
  * @param[in] kp Position-control gains in the declared motor order.
  * @param[in] kd Velocity-control gains in the declared motor order.
  * @param[in] tau Tau value in the representation given by `const rars_arm::RarsArm::MotorValues&
  *   tau`.
  * @return The result of `sdk_.sendConfigured(q,zero,kp,kd,tau)`.
  */
 bool SendConfigured(const rars_arm::RarsArm::MotorValues& q,const rars_arm::RarsArm::MotorValues& kp,const rars_arm::RarsArm::MotorValues& kd,const rars_arm::RarsArm::MotorValues& tau) override{rars_arm::RarsArm::MotorValues zero{};return sdk_.sendConfigured(q,zero,kp,kd,tau);}
 /**
  * @brief Read the current accepted data through this transport or snapshot interface.
  * @param[out] feedback Joint measurements and the sequence/receipt time of the same accepted
  *   serial frame.
  * @param[out] communication Communication/watchdog evidence returned by the transport, with its
  *   original feedback age.
  * @param[out] observed_at Output host-steady-clock time sampled after the transport read.
  * @return Current `received` value.
  */
 bool Read(rars_arm::JointFeedback& feedback,rars_arm::CommunicationStatus& communication,ArmTime& observed_at) override {
  const bool received=sdk_.tryReadJointFeedback(feedback);
  communication=sdk_.communicationStatus();
  observed_at=ArmClock::now();
  return received;
 }
 /**
  * @brief Read status from the current stored state.
  * @return The result of `sdk_.communicationStatus()`.
  */
 rars_arm::CommunicationStatus Status() const override{return sdk_.communicationStatus();}
 /**
  * @brief Read error from the current stored state.
  * @return The result of `sdk_.lastError()`.
  */
 std::string Error() const override{return sdk_.lastError();}
 private:rars_arm::RarsArm& sdk_;
};
}
/**
 * @brief ROS serial owner that admits mission plans and remains the only sender of arm commands.
 */
class ArmOwner final:public rclcpp::Node {
 public:
 /**
  * @brief Construct ArmOwner from the supplied dependencies and initial configuration.
  * @throws std::runtime_error when its explicit validation or runtime guard fails.
  * @throws std::runtime_error when its explicit validation or runtime guard fails.
  * @throws std::runtime_error when its explicit validation or runtime guard fails.
  */
 ArmOwner():Node("rars01_r3_serial_owner") {
  const auto path=declare_parameter<std::string>("sdk_config_path","");
  const auto deployment_path=declare_parameter<std::string>("config_path","");
  if(path.empty()||deployment_path.empty())throw std::runtime_error("Existing SDK and deployment config paths required");
  const auto cfg=YAML::LoadFile(path)["robot"]["rars01"];
  const auto deployment=YAML::LoadFile(deployment_path)["real_deployment"]["rars01"];
  const auto auto_cfg=deployment["auto_home"];
  if(!cfg||!auto_cfg)throw std::runtime_error("Expected robot.rars01 and real_deployment.rars01.auto_home");
  rars_arm::ArmConfiguration config;
  config.port_name=declare_parameter<std::string>("device_path",cfg["port"].as<std::string>());
  config.baud_rate=cfg["baud_rate"].as<unsigned>();
  const auto directions=cfg["joint_directions"].as<std::vector<float>>();if(directions.size()!=7)throw std::runtime_error("Seven SDK directions required");
  for(int i=0;i<7;++i)config.motors[i].direction=directions[i];
  // Load saved calibration exactly once; conversion remains inside the SDK.
  if(cfg["joint_zero_offsets"]){auto z=cfg["joint_zero_offsets"].as<std::vector<float>>();if(z.size()!=7)throw std::runtime_error("Seven existing offsets required");for(int i=0;i<7;++i)config.motors[i].zero_offset=z[i];}
  auto seven=[&](const char* key,auto& out){auto v=cfg[key].as<std::vector<float>>();if(v.size()!=7)throw std::runtime_error("Seven SDK control values required");std::copy(v.begin(),v.end(),out.begin());};
  seven("position_kp",config.default_kp);seven("position_kd",config.default_kd);seven("position_velocity_limits_rad_s",config.position_velocity_limits);
  auto modes=cfg["control_modes"].as<std::vector<std::string>>();if(modes.size()!=7)throw std::runtime_error("Seven SDK modes required");
  for(int i=0;i<7;++i){if(modes[i]=="pos_vel")config.control_modes[i]=rars_arm::ArmControlMode::PositionVelocity;else if(modes[i]=="mit")config.control_modes[i]=rars_arm::ArmControlMode::MIT;else throw std::runtime_error("Unknown SDK mode");}
  config.command_rate_hz=cfg["command_rate_hz"].as<float>();
  if(auto_cfg["command_rate_hz"])config.command_rate_hz=auto_cfg["command_rate_hz"].as<float>();
  config.feedback_watchdog_enabled=true;
  config.feedback_timeout=std::chrono::milliseconds(int(deployment["feedback_timeout_s"].as<double>()*1000));
  if(cfg["initial_feedback_grace_ms"])config.initial_feedback_grace=std::chrono::milliseconds(cfg["initial_feedback_grace_ms"].as<int>());
  connect_=declare_parameter<bool>("connect_serial",false);
  const bool read_only=declare_parameter<bool>("read_only",true);
  rcl_interfaces::msg::ParameterDescriptor immutable;immutable.read_only=true;
  memory_lock_.Require(declare_parameter<bool>("memory_lock_required",!read_only,immutable));
  if(!read_only&&!memory_lock_.required())throw std::runtime_error("Physical arm owner requires memory_lock_required=true");
  AutoHomeConfig home;home.enabled=auto_cfg["enabled"].as<bool>()&&!read_only;
  home.emergency_disable_validated=deployment["emergency_disable_validated"]&&deployment["emergency_disable_validated"].as<bool>();
  home.emergency_disable_enabled=deployment["emergency_disable_enabled"]?deployment["emergency_disable_enabled"].as<bool>():home.emergency_disable_validated;
  home.startup_delay_s=auto_cfg["startup_delay_s"].as<double>();home.command_rate_hz=config.command_rate_hz;
  home.home_tolerance_rad=auto_cfg["home_tolerance_rad"].as<double>();
  home.feedback_timeout_s=deployment["feedback_timeout_s"].as<double>();home.target_timeout_s=deployment["target_timeout_s"].as<double>();
  home.enable_feedback_grace_s=config.initial_feedback_grace.count()/1000.;
  if(cfg["port_retry_interval_s"])home.connect_retry_s=cfg["port_retry_interval_s"].as<double>();
  const auto target=auto_cfg["home_target"].as<std::vector<float>>();if(target.size()!=7)throw std::runtime_error("Seven HOME targets required");std::copy(target.begin(),target.end(),home.home_target.begin());
  if(home.enabled&&!connect_)throw std::runtime_error("AUTO HOME requires explicit connect_serial=true");
  const auto lockdir=declare_parameter<std::string>("lock_directory","");
  if(lockdir.empty())throw std::runtime_error("Shared serial lease directory required");
  std::filesystem::create_directories(lockdir);
  // A deployment-wide owner lock remains stable while /dev/by-id appears or
  // changes its symlink target. Also retain the cooperating per-device lease.
  owner_lease_=std::make_unique<SerialOwnerLease>(lockdir,"/rars01-single-owner");
  lease_=std::make_unique<SerialOwnerLease>(lockdir,config.port_name);
  if(!owner_lease_->acquired()||!lease_->acquired())throw std::runtime_error("Serial owner lease busy");
  const auto journal=declare_parameter<std::string>("journal_path","");
  if(journal.empty())throw std::runtime_error("Persistent journal path required");
  std::filesystem::create_directories(std::filesystem::path(journal).parent_path());
  journal_=std::make_unique<FileAutoHomeJournal>(journal,BootId());
  sdk_=std::make_unique<rars_arm::RarsArm>(config);transport_=std::make_unique<SdkHomeTransport>(*sdk_);
  home_=std::make_unique<AutoHomeController>(home,*transport_,*journal_);
  owner_session_=std::to_string(Ns(ArmClock::now()));
  operator_trial_=declare_parameter<bool>("operator_trial",false);
  const auto mission_path=declare_parameter<std::string>("mission_config_path","");
  const auto workspace=declare_parameter<std::string>("workspace","");
  if(!mission_path.empty())ConfigureMission(mission_path,workspace,config,path,read_only);
  ObserveController();
  cancel_=create_service<std_srvs::srv::Trigger>("/rars01/mission/cancel_manipulation",[this](std_srvs::srv::Trigger::Request::SharedPtr,std_srvs::srv::Trigger::Response::SharedPtr response){
   RevokeRetreatTrial("CANCELLED");
   plan_cancelled_ns_=Ns(ArmClock::now());
   if(mission_)mission_->Cancel(home_->status(),"operator_cancel");
   // Revoke this coordinator session: queued plans and a late inference result
   // cannot restart the owner after X/B. A new operator session is required.
   if(!mission_session_.empty())retired_session_=mission_session_;
   response->success=true;response->message="owner advancement cancelled; gripper hold preserved; no HOME issued";
  });
  state_=create_publisher<std_msgs::msg::String>("/rars01/commissioning/state",10);
  temperatures_=create_publisher<std_msgs::msg::String>("/rars01/diagnostics/temperatures",1);
  if(declare_parameter<bool>("fast_state_enabled",false))
   fast_state_=create_publisher<rars01_state_interfaces::msg::ArmFastState>("/rars01/commissioning/fast_state",10);
  return_home_=create_service<std_srvs::srv::Trigger>("/rars01/control/return_home",[this](std_srvs::srv::Trigger::Request::SharedPtr,std_srvs::srv::Trigger::Response::SharedPtr response){
   RevokeRetreatTrial("HOME_REQUESTED");
   home_requested_=bool(mission_);
   response->success=mission_?(home_->status().feedback_ready&&home_->status().motors_enabled&&home_->status().target_fresh):home_->ReturnHome(ArmClock::now());response->message=response->success?"HOME stream accepted; completion requires measured HOME":"healthy enabled owner/feedback/target required; no enable issued";
  });
  planned_disable_=create_service<std_srvs::srv::Trigger>("/rars01/control/planned_disable",[this](std_srvs::srv::Trigger::Request::SharedPtr,std_srvs::srv::Trigger::Response::SharedPtr response){
   const auto now=ArmClock::now();const double age=std::chrono::duration<double>(now-r3_stamp_).count();
   if(!r3_planned_disable_ready_||age<0||age>mission_ttl_||count_publishers("/go2/locomotion_status")!=1){
    response->success=false;response->message="WAIT_R3_PD_HOLD_CONFIRMED_ARM_DISABLE";return;
   }
   // Normal finish must still have a measured HOME. The failed-arm PD path
   // retains its existing independent admission contract.
   if(!r3_stopping_&&!home_->planned_disable_attempted()){
    // ReturnHome refreshes feedback and checks stream health; acceptance alone
    // is not measured HOME. A mission may retain a closed gripper at six-axis HOME.
    const bool healthy=home_->ReturnHome(now);
    const bool measured_home=mission_?mission_->home6(home_->status(),home_->config().home_tolerance_rad):home_->status().arm_home_ready;
    if(!healthy||!measured_home){
     response->success=false;response->message="WAIT_MEASURED_ARM_HOME";return;
    }
   }
   RevokeRetreatTrial("PLANNED_DISABLED");
   plan_cancelled_ns_=Ns(now);home_requested_=false;
   if(mission_)mission_->Cancel(home_->status(),"planned_disable");
   if(!mission_session_.empty())retired_session_=mission_session_;
   response->success=home_->PlannedDisable(true,now);
   response->message=response->success?"planned disable sent; physical disable not asserted":"planned disable rejected or SDK send failed; stream remains stopped if attempted";
  });
  emergency_=create_service<std_srvs::srv::Trigger>("/rars01/control/emergency_disable",[this](std_srvs::srv::Trigger::Request::SharedPtr,std_srvs::srv::Trigger::Response::SharedPtr response){
   RevokeRetreatTrial("EMERGENCY");
   response->success=home_->EmergencyDisable();response->message=response->success?"disable sent; physical disable requires measured confirmation":"emergency disable rejected: bench validation missing, read-only, or SDK failure";
  });
  timer_=create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1/config.command_rate_hz)),[this]{Poll();});
  RCLCPP_INFO(get_logger(),"RARS owner: device=%s read_only=%d delay=%.3fs rate=%.3fHz HOME=[0,0,0,0,0,0,0]",config.port_name.c_str(),read_only,home.startup_delay_s,home.command_rate_hz);
  for(size_t i=0;i<7;++i)RCLCPP_INFO(get_logger(),"saved calibration motor%zu direction=%g offset=%g",i+1,config.motors[i].direction,config.motors[i].zero_offset);
 }
 /**
  * @brief Prepare the arm-owner memory state before entering the active control path.
  */
 void PrepareMemory() {
  if(!memory_lock_.required())return;
  PrefaultControlStack();memory_lock_.Activate();PrefaultControlStack();memory_lock_.VerifyAndPublish();
  const auto memory=memory_lock_.evidence();
  RCLCPP_INFO(get_logger(),"MEMORY_LOCK_READY VmSize_kib=%llu VmRSS_kib=%llu VmLck_kib=%llu limit_bytes=%llu; serial not connected",
   (unsigned long long)memory.virtual_kib,(unsigned long long)memory.resident_kib,
   (unsigned long long)memory.locked_kib,(unsigned long long)memory.limit_bytes);
 }
 private:
 bool christmas_=false,r3_christmas_hold_=false;
 /**
  * @brief Accept controller ownership evidence with its original receipt and session identity.
  */
 void ObserveController(){
  r3_sub_=create_subscription<std_msgs::msg::String>("/go2/locomotion_status",1,[this](std_msgs::msg::String::SharedPtr msg){
   try{auto v=YAML::Load(msg->data);const auto ns=v["observed_ns"].as<int64_t>();
    if(ns<=Ns(r3_stamp_))return;r3_authority_=r3_return_hold_=r3_christmas_hold_=r3_planned_disable_ready_=false;r3_stamp_=ArmTime(std::chrono::nanoseconds(ns));
    r3_nav_session_=v["navigation_session_id"].as<std::string>();
    const auto session=v["controller_session_id"].as<std::string>();
    if(!r3_session_.empty()&&r3_session_!=session){scan_home_reference_.Reset();if(mission_)mission_->Cancel(home_->status(),"controller_session_changed");retired_session_=mission_session_;}
    const auto phase=v["phase"].as<std::string>();
    const bool active=v["state"].as<std::string>()=="ACTIVE";
    r3_session_=session;r3_active_=active&&phase=="RL_ZERO";
    r3_stopping_=v["state"].as<std::string>()=="CONTROLLED_STOP";
    r3_home_phase_allowed_=ControlledStopHomePhaseAllowed(v["phase"].as<std::string>());
    r3_planned_disable_ready_=!v["fault_latched"].as<bool>()&&(
     (r3_stopping_&&v["phase"].as<std::string>()=="ARM_DISABLE"&&v["pd_hold_confirmed"]&&v["pd_hold_confirmed"].as<bool>())||
     (v["state"].as<std::string>()=="SYSTEM_HOLD"&&v["phase"].as<std::string>()=="LIE_DOWN_HOLD"&&
      !v["output_enabled"].as<bool>()&&v["output_stop_confirmed"].as<bool>()&&
      !v["lowcmd_lease_present"].as<bool>()&&v["passive_sequence_complete"].as<bool>()));
    const auto command=v["motion_command"].as<std::vector<double>>();
    const bool valid_command=command.size()==3&&std::all_of(command.begin(),command.end(),[](double x){return std::isfinite(x);});
    const bool arm_allowed=valid_command&&v["operation_profile"].as<std::string>()==(christmas_?"christmas":"full_navigation_mission")&&v["capabilities"]["arm_motion"].as<bool>()&&!v["fault_latched"].as<bool>();
    r3_authority_=arm_allowed&&std::all_of(command.begin(),command.end(),[](double x){return std::abs(x)<1e-6;});
    r3_christmas_hold_=christmas_&&arm_allowed&&active&&(phase=="RL_ACTIVE"||phase=="RL_ZERO")&&v["command_source"].as<std::string>("")=="REMOTE";
    r3_return_hold_=arm_allowed&&active&&phase=="RL_ACTIVE"&&v["command_source"].as<std::string>("")=="NAVIGATION";
   }catch(...){r3_authority_=r3_return_hold_=r3_christmas_hold_=r3_planned_disable_ready_=false;}
  });
 }
 /**
  * @brief Validate the current mission and controller lease before allowing arm commands.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @param[in] home_request Whether home request is selected for this operation.
  * @param[in] retain_completed_hold Whether retain completed hold is selected for this operation.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 bool Authority(ArmTime now,bool home_request=false,bool retain_completed_hold=false){
  const auto age=[&](ArmTime stamp){return stamp==ArmTime{}?-1.:std::chrono::duration<double>(now-stamp).count();};
  const bool return_hold=retain_completed_hold&&r3_return_hold_;
  const bool box_hold=retain_completed_hold&&r3_christmas_hold_&&health_phase_=="BOX_PUSH_READY";
  const auto& status=home_->status();
  authority_reason_="READY";authority_publishers_={-1,-1,-1};
  const auto reject=[&](const char* reason){authority_reason_=reason;return false;};
  if(!(r3_authority_||return_hold||box_hold)||!mission_)return reject("R3_AUTHORITY_REVOKED");
  if(const auto reason=MissionFreshnessFailure(age(r3_stamp_),age(nav_stamp_),age(health_stamp_),
       status.feedback_age_s,mission_r3_ttl_,mission_health_ttl_,mission_feedback_ttl_,mission_nav_ttl_))return reject(reason);
  if(!nav_ready_)return reject("NAV_NOT_READY");
  if(!health_ready_)return reject("MISSION_NOT_READY");
  if(mission_session_.empty()||(mission_session_==retired_session_&&!(home_request&&r3_stopping_&&r3_home_phase_allowed_)))return reject("MISSION_SESSION_REVOKED");
  if(nav_session_!=health_nav_session_||r3_nav_session_!=nav_session_)return reject("NAV_SESSION_MISMATCH");
  const std::array<const char*,3> topics={"/go2/locomotion_status","/go2/mission/readiness","/go2/mission/health"};
  const std::array<const char*,3> reasons={"R3_PUBLISHER_NOT_UNIQUE","NAV_PUBLISHER_NOT_UNIQUE","MISSION_PUBLISHER_NOT_UNIQUE"};
  for(size_t i=0;i<topics.size();++i){
   authority_publishers_[i]=int(count_publishers(topics[i]));
   if(authority_publishers_[i]!=1)return reject(reasons[i]);
  }
  // Used only by the command sampler, never by plan admission. Six-axis
  // HOME and the already active gripper hold must still be confirmed.
  if(box_hold)return mission_->CompletedBoxHoldAllowed(status)||reject("BOX_HOLD_UNCONFIRMED");
  if(return_hold)return (health_goal_revision_>0&&mission_->ReturnNavigationHoldAllowed(health_phase_,status,home_->config().home_tolerance_rad))||reject("RETURN_HOME_HOLD_UNCONFIRMED");
  return (r3_active_&&health_goal_revision_>0&&(health_manipulating_||(retain_completed_hold&&mission_->CompletedHomeHoldAllowed(health_phase_))))||
    (home_request&&r3_stopping_&&r3_home_phase_allowed_)||reject("MISSION_PHASE_NOT_ALLOWED");
 }
 /**
  * @brief Configure mission.
  * @param[in] path Path geometry or filesystem path handled by this operation, as identified by its
  *   declared type.
  * @param[in] workspace Workspace text used by this operation.
  * @param[in] sdk_config Sdk config exposing `position_velocity_limits`, `default_kp`,
  *   `default_kd`, `command_rate_hz`.
  * @param[in] read_only Whether read only is selected for this operation.
  * @throws std::runtime_error when its explicit validation or runtime guard fails.
  * @throws std::runtime_error when its explicit validation or runtime guard fails.
  * @throws std::runtime_error when its explicit validation or runtime guard fails.
  */
 void ConfigureMission(const std::string& path,const std::string& workspace,const rars_arm::ArmConfiguration& sdk_config,const std::string&,bool read_only){
  const auto y=YAML::LoadFile(path)["go2_mission"];christmas_=y["task_mode"].as<std::string>("")=="christmas";mission_ttl_=y["execution"]["heartbeat_ttl_s"].as<double>();
  mission_r3_ttl_=y["execution"]["arm_r3_status_ttl_s"]?y["execution"]["arm_r3_status_ttl_s"].as<double>():mission_ttl_;
  if(!std::isfinite(mission_r3_ttl_)||mission_r3_ttl_<=0||mission_r3_ttl_>.5)throw std::runtime_error("invalid arm_r3_status_ttl_s");
  mission_nav_ttl_=y["execution"]["nav_readiness_ttl_s"]?y["execution"]["nav_readiness_ttl_s"].as<double>():mission_ttl_;
  if(!std::isfinite(mission_nav_ttl_)||mission_nav_ttl_<=0||mission_nav_ttl_>.5)throw std::runtime_error("invalid nav_readiness_ttl_s");
  mission_health_ttl_=y["execution"]["mission_health_ttl_s"]?y["execution"]["mission_health_ttl_s"].as<double>():mission_ttl_;
  if(!std::isfinite(mission_health_ttl_)||mission_health_ttl_<mission_ttl_||mission_health_ttl_>.5)throw std::runtime_error("invalid mission_health_ttl_s");
  if(!y["physical_enabled"].as<bool>()||read_only){mission_blocker_="mission_physical_disabled";return;}
  auto absolute=[&](const std::string& name){return (std::filesystem::path(workspace)/y["paths"][name].as<std::string>()).string();};
  // Mission evidence is not an owner admission protocol. The owner enforces
  // live authority, feedback, trajectory bounds and the existing stop FSM.
  if(y["frames"]["vehicle_to_mount"].IsNull())throw std::runtime_error("mission mount transform missing");
  const auto override_mode=declare_parameter<std::string>("test_mode","");
  const auto mode=override_mode.empty()?(y["test_mode"]?y["test_mode"].as<std::string>():"full"):override_mode;
  if(mode!="full"&&mode!="ready_observe")throw std::runtime_error("invalid test_mode");
  ready_observe_=mode=="ready_observe";
  automatic_retreat_=y["execution"]["automatic_retreat"]?y["execution"]["automatic_retreat"].as<bool>():false;
  if(automatic_retreat_)trial_state_="AUTOMATIC";
  else if(operator_trial_)trial_state_="IDLE_UNQUALIFIED";
  if(operator_trial_&&ready_observe_)throw std::runtime_error("operator_trial requires full mode");
  const auto clearance=y["collision"]["retreat_physical_clearance_validated"];
  const auto clearance_evidence=y["collision"]["retreat_physical_clearance_evidence"];
  retreat_clearance_qualified_=clearance&&clearance.as<bool>()&&clearance_evidence&&
    clearance_evidence.as<std::string>().find_first_not_of(" \t\r\n")!=std::string::npos;
  if(!ready_observe_&&!retreat_clearance_qualified_&&!operator_trial_&&!automatic_retreat_)
   throw std::runtime_error("physical RETREAT clearance unqualified: open-gripper approximation");
  const auto grasp=YAML::LoadFile(absolute("sdk_config"));const auto g=grasp["robot"]["gripper"]["rars01"];
  const auto feedback=grasp["robot"]["motion"]["motion_feedback"];mission_feedback_ttl_=feedback["max_feedback_age_s"].as<double>();
  grasp_verification_mode_=y["grasp_verification"]["mode"].as<std::string>();
  if(grasp_verification_mode_!="torque_width"&&grasp_verification_mode_!="stub")throw std::runtime_error("unsupported grasp verification mode");
  payload_checks_enabled_=y["collision"]["payload_enabled"]?y["collision"]["payload_enabled"].as<bool>():true;
  MissionStreamConfig c;c.close_duration_s=y["grasp_verification"]["close_duration_s"].as<double>();c.gripper_velocity=sdk_config.position_velocity_limits[6];c.kp=sdk_config.default_kp;c.kd=sdk_config.default_kd;c.rate=sdk_config.command_rate_hz;
  c.start_tolerance=y["execution"]["start_tolerance_rad"].as<double>();scan_home_tolerance_=c.start_tolerance;c.reached_tolerance=y["execution"]["joint_reached_tolerance_rad"].as<double>();
  c.max_duration_s=y["execution"]["max_plan_duration_s"].as<double>();
  max_plan_samples_=size_t(c.rate*c.max_duration_s)+1;
  c.settled_velocity=feedback["velocity_tolerance_deg_s"].as<double>()*std::acos(-1.)/180;
  c.settle_s=feedback["settle_time_s"].as<double>();c.completion_timeout_s=feedback["timeout_margin_s"].as<double>();
  c.closed=g["closed_position_rad"].as<double>();c.open=g["angle_open"].as<double>();
  c.move_kp=g["move_kp"].as<double>();c.move_kd=g["move_kd"].as<double>();
  c.hard_stop=g["hard_stop_angle_rad"].as<double>();
  const auto control=y["gripper_torque_control"];
  if(control["mode"].as<std::string>()!="measured_contact")throw std::runtime_error("unsupported gripper torque control mode");
  c.gripper_control.kp=control["kp"].as<double>();c.gripper_control.kd=control["kd"].as<double>();
  c.gripper_control.close_speed_rad_s=control["close_speed_rad_s"].as<double>();
  c.gripper_control.contact_torque_nm=control["contact_torque_nm"].as<double>();
  c.gripper_control.hold_gain_rad_s_per_nm=control["hold_gain_rad_s_per_nm"].as<double>();
  c.gripper_control.hold_deadband_nm=control["hold_deadband_nm"].as<double>();
  c.gripper_control.max_target_lead_rad=control["max_target_lead_rad"].as<double>();
  c.feedback_ttl_s=mission_feedback_ttl_;c.assessment.enabled=grasp_verification_mode_=="torque_width";
  if(c.assessment.enabled){const auto a=y["grasp_assessment"];
  c.assessment.contact_torque_nm=a["contact_torque_nm"].as<double>();
  c.assessment.min_grasp_width_m=a["min_grasp_width_m"].as<double>();
  c.assessment.confirmation_duration_s=a["confirmation_duration_s"].as<double>();}
  c.assessment.radius=g["linkage_radius_m"].as<double>();c.assessment.rod=g["connecting_rod_length_m"].as<double>();
  c.assessment.carriage=g["carriage_width_m"].as<double>();c.assessment.angle_limit=std::abs(c.open);
  c.assessment.negative_tolerance=y["collision"]["gripper_closed_measurement_tolerance_rad"].as<double>();
  if(g["hold_ramp_s"].as<double>()!=0)throw std::runtime_error("unsupported gripper hold ramp; do not silently alter it");
  // Read authoritative URDF joint bounds without copying them to mission YAML.
  std::ifstream f(absolute("arm_urdf"));std::stringstream buffer;buffer<<f.rdbuf();const auto xml=buffer.str();
  c.search_velocity=std::array<double,6>{};
  c.motor_velocity=std::array<double,6>{};
  for(int j=0;j<6;++j){
   std::smatch joint,limit,lo,hi;
   if(!std::regex_search(xml,joint,std::regex("<joint\\s+name=\"joint"+std::to_string(j+1)+"\"[\\s\\S]*?</joint>")))throw std::runtime_error("URDF joint limit missing");
   const auto joint_text=joint.str();if(!std::regex_search(joint_text,limit,std::regex("<limit[^>]*>")))throw std::runtime_error("URDF limit missing");
   const auto text=limit.str();
   if(!std::regex_search(text,lo,std::regex("lower=\"([^\"]+)\""))||!std::regex_search(text,hi,std::regex("upper=\"([^\"]+)\"")))throw std::runtime_error("URDF bounds missing");
   c.lower[j]=std::stod(lo[1]);c.upper[j]=std::stod(hi[1]);c.velocity[j]=double(sdk_config.position_velocity_limits[j]);
   (*c.motor_velocity)[j]=double(sdk_config.position_velocity_limits[j]);
   (*c.search_velocity)[j]=j==0?std::min(double(sdk_config.position_velocity_limits[j]),y["search"]["speed_rad_s"].as<double>()):double(sdk_config.position_velocity_limits[j]);
  }
  mission_=std::make_unique<MissionStream>(c);
  home_->SetMissionProvider([this](ArmTime now,const AutoHomeStatus& status)->std::optional<AutoHomeController::Command>{
   if(!mission_->has_command())return std::nullopt;
   const bool authority=Authority(now,home_requested_||active_home_,true);
   if(!authority&&(mission_->busy()||mission_->gripper_active())){
    RCLCPP_ERROR(get_logger(),"MISSION_HEALTH_TIMING observed_ns=%lld callback_ns=%lld callback_gap_s=%.6f producer_gap_s=%.6f age_at_callback_s=%.6f decode_s=%.6f callback_silence_s=%.6f",
     static_cast<long long>(Ns(health_stamp_)),static_cast<long long>(Ns(health_callback_stamp_)),health_callback_gap_s_,health_producer_gap_s_,health_age_at_callback_s_,health_decode_s_,
     health_callback_stamp_==ArmTime{}?-1.:std::chrono::duration<double>(now-health_callback_stamp_).count());
    const auto age=[&](ArmTime stamp){return stamp==ArmTime{}?-1.:std::chrono::duration<double>(now-stamp).count();};
    RCLCPP_ERROR(get_logger(),"ARM_AUTHORITY_REVOKED reason=%s plan=%llu heartbeat_ttl_s=%.3f arm_r3_status_ttl_s=%.3f nav_readiness_ttl_s=%.3f mission_health_ttl_s=%.3f feedback_ttl_s=%.3f r3_age_s=%.6f nav_age_s=%.6f health_age_s=%.6f feedback_age_s=%.6f r3_authority=%d nav_ready=%d health_ready=%d r3_active=%d manipulating=%d home_request=%d stopping=%d home_phase=%d completed_home_hold=%d mission_session_present=%d retired_session=%d nav_health_match=%d nav_r3_match=%d revision=%llu r3_publishers=%d nav_publishers=%d health_publishers=%d phase=%s",
     authority_reason_,static_cast<unsigned long long>(mission_->id()),mission_ttl_,mission_r3_ttl_,mission_nav_ttl_,mission_health_ttl_,mission_feedback_ttl_,age(r3_stamp_),age(nav_stamp_),age(health_stamp_),status.feedback_age_s,
     int(r3_authority_),int(nav_ready_),int(health_ready_),int(r3_active_),int(health_manipulating_),int(home_requested_||active_home_),int(r3_stopping_),int(r3_home_phase_allowed_),int(mission_->CompletedHomeHoldAllowed(health_phase_)),int(!mission_session_.empty()),int(mission_session_==retired_session_),int(nav_session_==health_nav_session_),int(r3_nav_session_==nav_session_),static_cast<unsigned long long>(health_goal_revision_),authority_publishers_[0],authority_publishers_[1],authority_publishers_[2],health_phase_.c_str());
   }
   auto command=mission_->Tick(now,status,authority);
   scan_home_reference_.Observe(mission_->state(),status.joints.position);
   return command;
  });
  nav_sub_=create_subscription<std_msgs::msg::String>("/go2/mission/readiness",1,[this](std_msgs::msg::String::SharedPtr msg){
   try{auto v=YAML::Load(msg->data);const auto ns=v["observed_ns"].as<int64_t>();if(ns<=Ns(nav_stamp_))return;nav_ready_=false;
    nav_stamp_=ArmTime(std::chrono::nanoseconds(ns));nav_session_=v["session_id"].as<std::string>();nav_ready_=v["navigation_ready"].as<bool>();
   }catch(...){nav_ready_=false;}
  });
  health_sub_=create_subscription<std_msgs::msg::String>("/go2/mission/health",1,[this](std_msgs::msg::String::SharedPtr msg){
   const auto callback_started=ArmClock::now();
   try{auto v=YAML::Load(msg->data);const auto ns=v["observed_ns"].as<int64_t>();if(ns<=Ns(health_stamp_))return;health_ready_=false;
    // Diagnostic timestamps do not renew the producer lease.
    health_callback_gap_s_=health_callback_stamp_==ArmTime{}?-1.:std::chrono::duration<double>(callback_started-health_callback_stamp_).count();
    health_producer_gap_s_=health_stamp_==ArmTime{}?-1.:double(ns-Ns(health_stamp_))/1e9;
    health_age_at_callback_s_=double(Ns(callback_started)-ns)/1e9;
    health_decode_s_=std::chrono::duration<double>(ArmClock::now()-callback_started).count();
    health_callback_stamp_=callback_started;
    health_stamp_=ArmTime(std::chrono::nanoseconds(ns));const auto session=v["session_id"].as<std::string>();
    if(!mission_session_.empty()&&mission_session_!=session){scan_home_reference_.Reset();mission_->Cancel(home_->status(),"mission_session_changed");retired_session_=mission_session_;}
    mission_session_=session;health_nav_session_=v["navigation_session_id"].as<std::string>();health_ready_=v["ready"].as<bool>();health_goal_revision_=v["goal_revision"].as<uint64_t>();
    const auto phase=v["phase"].as<std::string>();
    health_phase_=phase;
    health_manipulating_=phase=="BASE_SETTLE"||phase=="ARM_SCAN_POSE"||phase=="ARM_SEARCH"||phase=="VIEW_REFINEMENT"||phase=="PLAN_GRASP"||phase=="PREGRASP"||phase=="GRASP"||phase=="WAIT_RETREAT_APPROVAL"||phase=="RETREAT"||phase=="RETURN_HOME"||phase=="RETURN_SEARCH";
   }catch(...){health_ready_=false;}
  });
  plan_sub_=create_subscription<std_msgs::msg::String>("/rars01/mission/trajectory",1,[this](std_msgs::msg::String::SharedPtr msg){
   const auto identity=PlanWireIdentity(msg->data);
   if(trial_pending_){RejectPlan(identity,"RETREAT_TRIAL_PENDING_NO_PLAN_REPLACEMENT");return;}
   if(msg->data.size()>max_plan_samples_*256+65536||plan_future_.valid()){RejectPlan(identity,"plan too large or parser busy");return;}
   // YAML/arrays can take longer than an arm command slot. Decode on a separate
   // OTHER thread. The ROS owner remains responsive to cancel/emergency/timer.
   plan_future_=std::async(std::launch::async,[msg,identity,limit=max_plan_samples_]{
    return ParseMissionPlan(msg->data,limit,identity);
   });
  });
 }
 /**
  * @brief Reject a mission plan and retain its diagnostic identity.
  * @param[in] identity Identity value in the representation given by `const
  *   std::optional<MissionPlanIdentity>& identity`.
  * @param[in] reason Diagnostic reason identifying why the operation is rejected, stopped or
  *   invalidated.
  */
 void RejectPlan(const std::optional<MissionPlanIdentity>& identity,const std::string& reason){
  mission_blocker_=reason;
  // No stream cancellation or disable here. This is a correlated admission
  // result; Mission applies its existing cancellation policy for its own ID.
  if(identity){rejected_plan_=identity;rejection_reason_=reason;rejected_ns_=Ns(ArmClock::now());}
 }
 /**
  * @brief Validate plan identity, timestamps and motion permissions before handing it to the
  *   stream.
  * @throws std::runtime_error when its explicit validation or runtime guard fails.
  * @throws std::runtime_error when its explicit validation or runtime guard fails.
  * @throws std::runtime_error when its explicit validation or runtime guard fails.
  */
 void AdmitPlan(){
  if(!mission_)return;
  ParsedPlan result;bool approved_trial=false;
  if(trial_pending_&&trial_approval_.approved()){
   result=std::move(*trial_pending_);trial_pending_.reset();approved_trial=true;
  }else{
   if(!plan_future_.valid()||plan_future_.wait_for(std::chrono::seconds(0))!=std::future_status::ready)return;
   result=plan_future_.get();
  }
  try{
   if(!result.error.empty())throw std::runtime_error(result.error);
   const auto& v=result.header;const auto now=ArmClock::now();const bool is_home=v["kind"].as<std::string>()=="home";
   // Heartbeat TTL belongs to live Authority(), not parsing/planning duration.
   // Recheck cancellation, sessions, current feedback and start pose on admission.
   if(!PlanTimestampAllowed(v["observed_ns"].as<int64_t>(),Ns(now),plan_cancelled_ns_))
      throw std::runtime_error("plan timestamp invalid or predates cancellation");
   const auto operation=v["operation"]?v["operation"].as<std::string>():"";
   const auto policy=v["collision_policy"]?v["collision_policy"].as<std::string>():"";
   const bool collision_admitted=v["collision_checked"].as<bool>()||(!christmas_&&(
    UncheckedScanHomeAllowed(policy,operation,health_phase_,v["kind"].as<std::string>(),scan_home_reference_.Matches(home_->status().joints.position,scan_home_tolerance_),mission_->state(),r3_home_phase_allowed_&&home_requested_)||
    UncheckedSearchPlanAllowed(policy,operation,health_phase_,v["kind"].as<std::string>(),mission_->holding(),result.points)));
   if(!Authority(now,is_home)||count_publishers("/rars01/mission/trajectory")!=1||
      v["session_id"].as<std::string>()!=mission_session_||v["owner_session_id"].as<std::string>()!=owner_session_||
      v["navigation_session_id"].as<std::string>()!=nav_session_||v["goal_revision"].as<uint64_t>()!=health_goal_revision_||!collision_admitted||
      v["payload_checked"].as<bool>()!=(payload_checks_enabled_&&mission_->holding()))throw std::runtime_error("plan authority/session/collision rejected");
   const auto kind=v["kind"].as<std::string>();
   if(christmas_&&!((operation=="scan_pose"&&kind=="move"&&health_phase_=="ARM_SCAN_POSE")||
       (operation=="box_approach"&&kind=="move"&&health_phase_=="ARM_SEARCH")||
       (operation=="home"&&kind=="home"&&(health_phase_=="RETURN_HOME"||(r3_stopping_&&r3_home_phase_allowed_)))))
    throw std::runtime_error("CHRISTMAS_PLAN_NOT_ALLOWED");
   const bool is_retreat=operation=="retreat";
   if(automatic_retreat_&&is_retreat){
    mission_->ObserveAssessment(now,home_->status());
    if(!AutomaticRetreatPlanAllowed(automatic_retreat_,operation,health_phase_,kind,
                                   mission_->RetreatReady(now,home_->status())))
     throw std::runtime_error("AUTOMATIC_RETREAT_REQUIRES_STATIONARY_HOLD_AND_VALID_ASSESSMENT");
   }else if(operator_trial_&&is_retreat){
    mission_->ObserveAssessment(now,home_->status());
    if(kind!="move"||mission_->busy()||!mission_->holding()||!mission_->RetreatReady(now,home_->status())||
       (health_phase_!="WAIT_RETREAT_APPROVAL"&&health_phase_!="GRASP"))
      throw std::runtime_error("RETREAT_TRIAL_REQUIRES_STATIONARY_HOLD_AND_VALID_ASSESSMENT");
    if(!approved_trial){
     const auto ticket="t"+owner_session_+"_"+std::to_string(v["id"].as<uint64_t>())+"_"+std::to_string(Ns(now));
     trial_approval_.Stage(ticket);trial_plan_id_=v["id"].as<uint64_t>();
     trial_service_name_="/rars01/mission/approve_retreat/"+ticket;
     trial_state_="WAITING_OPERATOR";trial_pending_=std::move(result);
     trial_service_=create_service<std_srvs::srv::Trigger>(trial_service_name_,[this,ticket](std_srvs::srv::Trigger::Request::SharedPtr,std_srvs::srv::Trigger::Response::SharedPtr response){
      const auto now=ArmClock::now();mission_->ObserveAssessment(now,home_->status());
      const bool live=trial_pending_.has_value()&&Authority(now)&&health_phase_=="WAIT_RETREAT_APPROVAL"&&!mission_->busy()&&mission_->holding()&&mission_->RetreatReady(now,home_->status());
      response->success=trial_approval_.Approve(ticket,live);
      if(response->success)trial_state_="APPROVED_PENDING_REVALIDATION";
      response->message=response->success?"one-shot approval accepted; all live/start/limit gates rechecked before motion":"approval rejected: ticket, authority, phase or grasp changed";
     });
     mission_blocker_="WAIT_OPERATOR_RETREAT_APPROVAL";return;
    }
    if(!trial_approval_.Consume(trial_approval_.ticket(),true))throw std::runtime_error("RETREAT_TRIAL_APPROVAL_NOT_VALID");
   }else if(!PhysicalRetreatPlanAllowed(retreat_clearance_qualified_,operation,health_phase_,mission_->holding(),kind))
    throw std::runtime_error("PHYSICAL_RETREAT_CLEARANCE_UNQUALIFIED");
   if(!ReadyObservePlanAllowed(ready_observe_,ready_move_seen_,kind))throw std::runtime_error("ready_observe permits one initial move and HOME only");
   const auto preset=v["preset_operation"]?v["preset_operation"].as<std::string>():std::string{};
   const bool search=PresetSearchPlanAllowed(preset,health_phase_);
   if(!preset.empty()&&!search)throw std::runtime_error("preset search operation/phase rejected");
   const bool motor_limits=MotorLimitPlanAllowed(operation,health_phase_,kind);
   if(kind=="release"&&operation=="retry_home_open"&&
      (health_phase_!="ARM_SCAN_POSE"||!mission_->home6(home_->status(),scan_home_tolerance_)))
    throw std::runtime_error("RETRY_RELEASE_HOME_UNCONFIRMED");
   mission_->ObserveAssessment(now,home_->status());
   std::string rejection;
   if(!mission_->Start(v["id"].as<uint64_t>(),kind,result.points,now,home_->status(),search,motor_limits,&rejection))
    throw std::runtime_error(rejection);
   scan_home_reference_.Begin(operation,v["returns_to_scan"]&&v["returns_to_scan"].as<bool>());
   if(ready_observe_&&kind=="move")ready_move_seen_=true;
   if(approved_trial){trial_state_="EXECUTING";trial_service_.reset();}
   mission_blocker_.clear();active_home_=is_home;if(is_home)home_requested_=false;
  }catch(const std::exception& e){RejectPlan(result.identity,e.what());if(approved_trial)RevokeRetreatTrial("ADMISSION_REJECTED");}
 }
 /**
  * @brief Clear pending retreat authorization and its service while retaining the revocation
  *   diagnostic.
  * @param[in] reason Diagnostic reason identifying why the operation is rejected, stopped or
  *   invalidated.
  */
 void RevokeRetreatTrial(const std::string& reason){
  if(!trial_approval_.ticket().empty()||trial_pending_)trial_state_=reason;
  if(trial_pending_)mission_blocker_="RETREAT_TRIAL_"+reason;
  trial_pending_.reset();trial_approval_.Revoke();trial_service_.reset();trial_service_name_.clear();
 }
 /**
  * @brief Drain pending authority updates before deciding whether the arm may continue.
  */
 void ConsumePendingAuthority(){
  // The single-thread executor may select the command timer before ready
  // subscriptions. Apply at most one queued sample per depth-one stream,
  // through its normal decoder, before testing the producer timestamps.
  for(const auto& subscription:{r3_sub_,nav_sub_,health_sub_}){
   if(!subscription)continue;
   auto message=std::make_shared<std_msgs::msg::String>();
   rclcpp::MessageInfo info;
   if(subscription->take(*message,info)){
    std::shared_ptr<void> erased=message;
    subscription->handle_message(erased,info);
   }
  }
 }
 /**
  * @brief Admit pending authority/plans, advance measured arm supervision and publish coherent
  *   retained evidence.
  */
 void Poll(){
  if(!memory_lock_.allows_control())return; // No serial connect/enable before startup memory admission.
  ConsumePendingAuthority();
  if(trial_pending_&&(!Authority(ArmClock::now())||(health_phase_!="WAIT_RETREAT_APPROVAL"&&health_phase_!="GRASP")))RevokeRetreatTrial("AUTHORITY_REVOKED");
  AdmitPlan();
  const bool gripper_active_before=gripper_was_active_||(mission_&&mission_->gripper_active());
  const auto previous_feedback_sequence=home_->status().feedback_sequence;
  const auto previous_feedback_stamp=home_->status().feedback_stamp;
  // ROS already schedules this callback at ArmConfiguration.command_rate_hz.
  // A second deadline gate would drop early callbacks under normal jitter.
  try{home_->Tick(ArmClock::now(),connect_,true);}catch(const std::exception& e){home_->Fault(std::string("owner_exception: ")+e.what());}
  const auto& s=home_->status();
  const bool gripper_active=mission_&&mission_->gripper_active();
  if(gripper_active_before&&!gripper_active){
   // One edge event, using existing feedback. No extra serial reads or DDS queries.
   RCLCPP_WARN(get_logger(),"GRIPPER_CONTROL_STOPPED plan=%llu operation=%s phase=%s reason=%s authority_reason=%s holding=%d q7=%.6f target7=%.6f torque7_nm=%.6f feedback_age_s=%.6f feedback_sequence=%llu previous_feedback_sequence=%llu sdk_valid_frames=%llu feedback_received_ns=%lld previous_feedback_received_ns=%lld assessment=%s",
    static_cast<unsigned long long>(mission_->id()),mission_->operation().c_str(),health_phase_.c_str(),
    mission_->error().empty()?"PLANNED_RELEASE":mission_->error().c_str(),authority_reason_,int(mission_->holding()),
    double(s.joints.position[6]),double(mission_->command().q[6]),double(s.joints.torque[6]),s.feedback_age_s,
    static_cast<unsigned long long>(s.feedback_sequence),static_cast<unsigned long long>(previous_feedback_sequence),
    static_cast<unsigned long long>(s.communication.valid_frames),static_cast<long long>(s.feedback_stamp?Ns(*s.feedback_stamp):0),
    static_cast<long long>(previous_feedback_stamp?Ns(*previous_feedback_stamp):0),mission_->assessment().state().c_str());
  }
  gripper_was_active_=gripper_active;
  // Diagnostic-only snapshot from the existing owner; no extra serial reads.
  const auto thermal_now=ArmClock::now();
  if(thermal_now>=next_temperature_){
   next_temperature_=thermal_now+std::chrono::seconds(1);
   YAML::Emitter thermal;thermal<<YAML::Flow<<YAML::BeginMap
    <<YAML::Key<<"observed_ns"<<YAML::Value<<Ns(thermal_now)
    <<YAML::Key<<"owner_session_id"<<YAML::Value<<owner_session_
    <<YAML::Key<<"frame_received_ns"<<YAML::Value<<(s.feedback_stamp?Ns(*s.feedback_stamp):0)
    <<YAML::Key<<"connected"<<YAML::Value<<s.communication.connected
    <<YAML::Key<<"valid"<<YAML::Value<<Values(s.joints.valid)
    <<YAML::Key<<"motor_id"<<YAML::Value<<std::vector<int>(s.joints.motor_id.begin(),s.joints.motor_id.end())
    <<YAML::Key<<"mos_c"<<YAML::Value<<Values(s.joints.mos_temperature)
    <<YAML::Key<<"rotor_c"<<YAML::Value<<Values(s.joints.rotor_temperature)
    <<YAML::EndMap;
   std_msgs::msg::String message;message.data=thermal.c_str();temperatures_->publish(message);
  }
  if(mission_)mission_->ObserveAssessment(ArmClock::now(),s);
  if(mission_&&mission_->timeout_snapshot()&&mission_->timeout_snapshot()->plan_id!=logged_timeout_id_){
   const auto& d=*mission_->timeout_snapshot();logged_timeout_id_=d.plan_id;
   RCLCPP_WARN(get_logger(),"TRAJECTORY_FEEDBACK_TIMEOUT plan=%llu elapsed_s=%.3f sample=%zu/%zu position_limit_rad=%.6f velocity_limit_rad_s=%.6f settled_s=%.3f required_settle_s=%.3f",
    static_cast<unsigned long long>(d.plan_id),d.elapsed_s,d.sample_index+1,d.sample_count,d.position_tolerance,d.velocity_tolerance,d.settled_s,d.required_settle_s);
   for(size_t j=0;j<7;++j)RCLCPP_WARN(get_logger(),
    "  motor=%zu checked=%s target_rad=%.6f final_rad=%.6f actual_rad=%.6f error_rad=%.6f velocity_rad_s=%.6f position_ok=%s velocity_ok=%s",
    j+1,j<d.checked_joints?"yes":"no",d.target[j],d.final_target[j],d.measured[j],d.measured[j]-d.target[j],d.velocity[j],
    std::abs(d.measured[j]-d.target[j])<=d.position_tolerance?"yes":"no",std::abs(d.velocity[j])<=d.velocity_tolerance?"yes":"no");
  }
  if(trial_state_=="EXECUTING"&&mission_&&mission_->id()==trial_plan_id_&&!mission_->busy())trial_state_=mission_->state();
  if(s.state!=last_state_){RCLCPP_INFO(get_logger(),"arm state=%s error=%s",AutoHomeStateName(s.state),s.last_error.c_str());last_state_=s.state;}
  // Optional typed snapshot; legacy100Hz YAML remains for native R3/readers.
  if(fast_state_){
   rars01_state_interfaces::msg::ArmFastState fast;
   fast.observed_ns=Ns(ArmClock::now());
   fast.owner_session_id=owner_session_;
   fast.mission_capable=bool(mission_);
   fast.mission_id=(mission_?mission_->id():0);
   fast.mission_state=(mission_?mission_->state():"DISABLED");
   fast.mission_error=(mission_?mission_->error():mission_blocker_);
   fast.mission_blocker=mission_blocker_;
   fast.rejected_plan_id=rejected_plan_?rejected_plan_->id:0;
   fast.rejected_session_id=rejected_plan_?rejected_plan_->session:"";
   fast.rejected_owner_session_id=rejected_plan_?rejected_plan_->owner:"";
   fast.rejected_navigation_session_id=rejected_plan_?rejected_plan_->navigation:"";
   fast.rejected_goal_revision=rejected_plan_?rejected_plan_->revision:0;
   fast.rejected_ns=rejected_ns_;fast.rejection_reason=rejection_reason_;
   fast.home_requested=home_requested_;
   fast.grasp_verification=(mission_?grasp_verification_mode_:"inactive");
   fast.grasp_assessment=(mission_?mission_->assessment().state():"UNKNOWN");
   fast.grasp_assessment_reason=(mission_?mission_->assessment().reason():"NO_MISSION");
   fast.home_joint_count=(mission_?6:7);
   fast.gripper_command_active=(mission_&&mission_->holding());
   fast.gripper_hold_confirmed=(mission_&&mission_->HoldConfirmed(s));
   fast.gripper_command_torque_nm=(mission_?mission_->command().torque[6]:0);
   fast.gripper_hold_target=(mission_?mission_->command().q[6]:0);
   fast.owner_state=AutoHomeStateName(s.state);
   fast.connected=s.communication.connected;
   fast.enabled_local=s.communication.enabled;
   fast.enable_attempted=s.enable_attempted;
   fast.command_rate_hz=home_->config().command_rate_hz;
   fast.successful_sends=s.successful_sends;
   fast.first_accepted_ns=(s.first_accepted_stamp?Ns(*s.first_accepted_stamp):0);
   fast.last_send_gap_ms=s.last_send_gap_ms;
   fast.max_send_gap_ms=s.max_send_gap_ms;
   fast.frame_received_ns=(s.feedback_stamp?Ns(*s.feedback_stamp):0);
   fast.common_feedback_age_s=s.feedback_age_s;
   fast.feedback_age_s=s.feedback_age_s;
   std::copy_n(s.joints.position.begin(),6,fast.measured_q.begin());
   std::copy_n(s.joints.velocity.begin(),6,fast.measured_dq.begin());
   std::copy_n(s.joints.motor_id.begin(),6,fast.motor_ids.begin());
   std::copy_n(s.joints.valid.begin(),6,fast.valid.begin());
   std::copy_n(s.joints.motor_id.begin(),7,fast.motor_id.begin());
   std::copy_n(s.joints.error.begin(),7,fast.motor_status.begin());
   std::copy_n(s.joints.valid.begin(),7,fast.valid7.begin());
   std::copy_n(s.joints.position.begin(),7,fast.q.begin());
   std::copy_n(s.joints.velocity.begin(),7,fast.dq.begin());
   std::copy_n(s.joints.torque.begin(),7,fast.torque.begin());
   std::copy_n(s.home_error.begin(),7,fast.home_error.begin());
   std::copy_n(home_->config().home_target.begin(),7,fast.home_target.begin());
   fast.feedback_ready=s.feedback_ready;
   fast.motors_enabled=s.motors_enabled;
   fast.static_hold=(mission_?mission_->home6(s,home_->config().home_tolerance_rad):s.arm_home_ready);
   fast.arm_emergency_disable_enabled=home_->config().emergency_disable_enabled;
   fast.arm_emergency_validated=home_->config().emergency_disable_validated;
   fast.arm_home_ready=(mission_?mission_->home6(s,home_->config().home_tolerance_rad):s.arm_home_ready);
   fast.watchdog_armed=s.communication.watchdog_armed;
   fast.watchdog_tripped=s.communication.watchdog_tripped;
   fast.stm32_watchdog_tripped=s.communication.stm32_watchdog_tripped;
   fast.protocol_v2_detected=s.communication.protocol_v2_detected;
   fast.per_joint_freshness_proven=false;
   fast.target_age_s=s.target_age_s;
   fast.target_valid=s.target_fresh;
   fast.last_error=s.last_error;
   if(s.accepted_stamp){fast.accepted_target_valid=true;fast.accepted_ns=Ns(*s.accepted_stamp);
    std::copy_n(home_->accepted_target().begin(),6,fast.accepted_target.begin());}
   fast_state_->publish(fast);
  }
  YAML::Emitter e;e<<YAML::Flow<<YAML::BeginMap
   <<YAML::Key<<"observed_ns"<<YAML::Value<<Ns(ArmClock::now())
   <<YAML::Key<<"owner_session_id"<<YAML::Value<<owner_session_
   <<YAML::Key<<"mission_capable"<<YAML::Value<<bool(mission_)
   <<YAML::Key<<"mission_id"<<YAML::Value<<(mission_?mission_->id():0)
   <<YAML::Key<<"mission_state"<<YAML::Value<<(mission_?mission_->state():"DISABLED")
   <<YAML::Key<<"mission_error"<<YAML::Value<<(mission_?mission_->error():mission_blocker_)
   <<YAML::Key<<"mission_blocker"<<YAML::Value<<mission_blocker_
   <<YAML::Key<<"rejected_plan_id"<<YAML::Value<<(rejected_plan_?rejected_plan_->id:0)
   <<YAML::Key<<"rejected_session_id"<<YAML::Value<<(rejected_plan_?rejected_plan_->session:"")
   <<YAML::Key<<"rejected_owner_session_id"<<YAML::Value<<(rejected_plan_?rejected_plan_->owner:"")
   <<YAML::Key<<"rejected_navigation_session_id"<<YAML::Value<<(rejected_plan_?rejected_plan_->navigation:"")
   <<YAML::Key<<"rejected_goal_revision"<<YAML::Value<<(rejected_plan_?rejected_plan_->revision:0)
   <<YAML::Key<<"rejected_ns"<<YAML::Value<<rejected_ns_
   <<YAML::Key<<"rejection_reason"<<YAML::Value<<rejection_reason_
   <<YAML::Key<<"operator_trial"<<YAML::Value<<operator_trial_
   <<YAML::Key<<"automatic_retreat"<<YAML::Value<<automatic_retreat_
   <<YAML::Key<<"retreat_trial"<<YAML::Value<<YAML::BeginMap
   <<YAML::Key<<"state"<<YAML::Value<<trial_state_
   <<YAML::Key<<"plan_id"<<YAML::Value<<trial_plan_id_
   <<YAML::Key<<"approval_service"<<YAML::Value<<trial_service_name_
   <<YAML::Key<<"speed_scale"<<YAML::Value<<1.0
   <<YAML::Key<<"samples"<<YAML::Value<<(trial_pending_?trial_pending_->points.size():0)
   <<YAML::Key<<"duration_s"<<YAML::Value<<(trial_pending_?(trial_pending_->points.size()-1)/home_->config().command_rate_hz:0.)
   <<YAML::Key<<"goal_revision"<<YAML::Value<<health_goal_revision_
   <<YAML::Key<<"mission_session_id"<<YAML::Value<<mission_session_
   <<YAML::Key<<"start_q"<<YAML::Value<<(trial_pending_?Values(trial_pending_->points.front()):std::vector<float>{})
   <<YAML::Key<<"end_q"<<YAML::Value<<(trial_pending_?Values(trial_pending_->points.back()):std::vector<float>{})
   <<YAML::EndMap
   <<YAML::Key<<"retreat_physical_clearance_qualified"<<YAML::Value<<retreat_clearance_qualified_
   <<YAML::Key<<"planned_disable_attempted"<<YAML::Value<<home_->planned_disable_attempted()
   <<YAML::Key<<"planned_disable_sent"<<YAML::Value<<home_->planned_disable_accepted()
   <<YAML::Key<<"planned_disable_physically_confirmed"<<YAML::Value<<home_->planned_disable_physically_confirmed()
   // Match R3's string type even when the session ID contains only digits.
   <<YAML::Key<<"controller_session_id"<<YAML::Value<<YAML::DoubleQuoted<<r3_session_<<YAML::Auto
   <<YAML::Key<<"home_requested"<<YAML::Value<<home_requested_
   <<YAML::Key<<"grasp_assessment"<<YAML::Value<<(mission_?mission_->assessment().state():"UNKNOWN")
   <<YAML::Key<<"grasp_assessment_reason"<<YAML::Value<<(mission_?mission_->assessment().reason():"NO_MISSION")
   <<YAML::Key<<"grasp_width_m"<<YAML::Value<<sim2real::OptionalYamlScalar{mission_?mission_->assessment().width():std::nullopt}
   <<YAML::Key<<"grasp_confirmation_s"<<YAML::Value<<(mission_?mission_->assessment().confirmation_seconds():0.)
   <<YAML::Key<<"gripper_torque_control"<<YAML::Value<<"measured_contact"
   <<YAML::Key<<"gripper_contact_target_nm"<<YAML::Value<<(mission_?mission_->contact_target_nm():0.)
   <<YAML::Key<<"guaranteed_total_torque_cap_qualified"<<YAML::Value<<false
   <<YAML::Key<<"total_torque_cap_controller_supported"<<YAML::Value<<ControllerTotalTorqueCapSupported()
   <<YAML::Key<<"grasp_verification"<<YAML::Value<<(mission_?grasp_verification_mode_:"inactive")
   <<YAML::Key<<"object_grasped"<<YAML::Value<<YAML::Null
   <<YAML::Key<<"home_joint_count"<<YAML::Value<<(mission_?6:7)
   <<YAML::Key<<"gripper_command_active"<<YAML::Value<<(mission_&&mission_->holding())
   <<YAML::Key<<"gripper_hold_confirmed"<<YAML::Value<<(mission_&&mission_->HoldConfirmed(s))
   <<YAML::Key<<"gripper_command_torque_nm"<<YAML::Value<<(mission_?mission_->command().torque[6]:0)
   <<YAML::Key<<"gripper_hold_target"<<YAML::Value<<(mission_?mission_->command().q[6]:0)
   <<YAML::Key<<"owner_state"<<YAML::Value<<AutoHomeStateName(s.state)
   <<YAML::Key<<"memory_lock_required"<<YAML::Value<<memory_lock_.required()
   <<YAML::Key<<"memory_locked"<<YAML::Value<<memory_lock_.ready()
   <<YAML::Key<<"memory_locked_kib"<<YAML::Value<<memory_lock_.evidence().locked_kib
   <<YAML::Key<<"memory_virtual_kib"<<YAML::Value<<memory_lock_.evidence().virtual_kib
   <<YAML::Key<<"memory_lock_limit_bytes"<<YAML::Value<<memory_lock_.evidence().limit_bytes
   <<YAML::Key<<"connected"<<YAML::Value<<s.communication.connected
   <<YAML::Key<<"enabled_local"<<YAML::Value<<s.communication.enabled
   <<YAML::Key<<"enable_attempted"<<YAML::Value<<s.enable_attempted
   <<YAML::Key<<"command_rate_hz"<<YAML::Value<<home_->config().command_rate_hz
   <<YAML::Key<<"successful_sends"<<YAML::Value<<s.successful_sends
   <<YAML::Key<<"first_accepted_ns"<<YAML::Value<<(s.first_accepted_stamp?Ns(*s.first_accepted_stamp):0)
   <<YAML::Key<<"last_send_gap_ms"<<YAML::Value<<s.last_send_gap_ms
   <<YAML::Key<<"max_send_gap_ms"<<YAML::Value<<s.max_send_gap_ms
   <<YAML::Key<<"frame_received_ns"<<YAML::Value<<(s.feedback_stamp?Ns(*s.feedback_stamp):0)
   <<YAML::Key<<"common_feedback_age_s"<<YAML::Value<<s.feedback_age_s
   <<YAML::Key<<"feedback_age_s"<<YAML::Value<<s.feedback_age_s
   <<YAML::Key<<"measured_q"<<YAML::Value<<std::vector<float>(s.joints.position.begin(),s.joints.position.begin()+6)
   <<YAML::Key<<"measured_dq"<<YAML::Value<<std::vector<float>(s.joints.velocity.begin(),s.joints.velocity.begin()+6)
   <<YAML::Key<<"motor_ids"<<YAML::Value<<std::vector<int>(s.joints.motor_id.begin(),s.joints.motor_id.begin()+6)
   <<YAML::Key<<"valid"<<YAML::Value<<std::vector<bool>(s.joints.valid.begin(),s.joints.valid.begin()+6)
   <<YAML::Key<<"motor_id"<<YAML::Value<<std::vector<int>(s.joints.motor_id.begin(),s.joints.motor_id.end())
   <<YAML::Key<<"motor_status"<<YAML::Value<<std::vector<int>(s.joints.error.begin(),s.joints.error.end())
   <<YAML::Key<<"valid7"<<YAML::Value<<Values(s.joints.valid)
   <<YAML::Key<<"q"<<YAML::Value<<Values(s.joints.position)<<YAML::Key<<"dq"<<YAML::Value<<Values(s.joints.velocity)
   <<YAML::Key<<"torque"<<YAML::Value<<Values(s.joints.torque)
   <<YAML::Key<<"home_error"<<YAML::Value<<Values(s.home_error)
   <<YAML::Key<<"home_target"<<YAML::Value<<Values(home_->config().home_target)
   <<YAML::Key<<"feedback_ready"<<YAML::Value<<s.feedback_ready
   <<YAML::Key<<"motors_enabled"<<YAML::Value<<s.motors_enabled
   <<YAML::Key<<"static_hold"<<YAML::Value<<(mission_?mission_->home6(s,home_->config().home_tolerance_rad):s.arm_home_ready)
   <<YAML::Key<<"arm_emergency_disable_enabled"<<YAML::Value<<home_->config().emergency_disable_enabled
   <<YAML::Key<<"arm_emergency_validated"<<YAML::Value<<home_->config().emergency_disable_validated
   <<YAML::Key<<"arm_home_ready"<<YAML::Value<<(mission_?mission_->home6(s,home_->config().home_tolerance_rad):s.arm_home_ready)
   <<YAML::Key<<"watchdog_armed"<<YAML::Value<<s.communication.watchdog_armed
   <<YAML::Key<<"watchdog_tripped"<<YAML::Value<<s.communication.watchdog_tripped
   <<YAML::Key<<"stm32_watchdog_tripped"<<YAML::Value<<s.communication.stm32_watchdog_tripped
   <<YAML::Key<<"protocol_v2_detected"<<YAML::Value<<s.communication.protocol_v2_detected
   <<YAML::Key<<"per_joint_freshness_proven"<<YAML::Value<<false
   <<YAML::Key<<"target_age_s"<<YAML::Value<<s.target_age_s
   <<YAML::Key<<"target_valid"<<YAML::Value<<s.target_fresh
   <<YAML::Key<<"last_error"<<YAML::Value<<s.last_error;
  if(s.accepted_stamp)e<<YAML::Key<<"accepted_target"<<YAML::Value<<std::vector<float>(home_->accepted_target().begin(),home_->accepted_target().begin()+6)
   <<YAML::Key<<"accepted_ns"<<YAML::Value<<Ns(*s.accepted_stamp);
  e<<YAML::EndMap;std_msgs::msg::String msg;msg.data=e.c_str();state_->publish(msg);
 }
 using ParsedPlan=ParsedMissionPlan;
 std::future<ParsedPlan> plan_future_;
 std::optional<MissionPlanIdentity> rejected_plan_;std::string rejection_reason_;uint64_t rejected_ns_{};
 std::optional<ParsedPlan> trial_pending_;RetreatTrialApproval trial_approval_;
 bool operator_trial_=false,automatic_retreat_=false;uint64_t trial_plan_id_=0;
 std::string trial_state_="DISABLED",trial_service_name_;
 rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr trial_service_;
 const char* authority_reason_="NOT_EVALUATED";
 std::array<int,3> authority_publishers_{{-1,-1,-1}};
 bool gripper_was_active_=false;
 int64_t plan_cancelled_ns_=0;
 bool ready_observe_=false,ready_move_seen_=false,retreat_clearance_qualified_=false;
 size_t max_plan_samples_=0;
 std::unique_ptr<MissionStream> mission_;std::string owner_session_,mission_session_,retired_session_,nav_session_,health_nav_session_,r3_session_,r3_nav_session_,mission_blocker_,health_phase_;
 uint64_t health_goal_revision_=0;bool health_manipulating_=false;
 std::string grasp_verification_mode_="inactive";
 double mission_feedback_ttl_=.1,mission_ttl_=.25,mission_r3_ttl_=.25,mission_nav_ttl_=.25,mission_health_ttl_=.25;bool r3_home_phase_allowed_=false,r3_planned_disable_ready_=false,payload_checks_enabled_=true,r3_authority_=false,r3_return_hold_=false,r3_active_=false,r3_stopping_=false,nav_ready_=false,health_ready_=false,home_requested_=false,active_home_=false;
 ArmTime r3_stamp_{},nav_stamp_{},health_stamp_{},health_callback_stamp_{};
 double health_callback_gap_s_=-1.,health_producer_gap_s_=-1.,health_age_at_callback_s_=-1.,health_decode_s_=-1.;
 rclcpp::Subscription<std_msgs::msg::String>::SharedPtr r3_sub_,nav_sub_,health_sub_,plan_sub_;
 rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr cancel_;
 ProcessMemoryLock memory_lock_;
 bool connect_=false;AutoHomeState last_state_=AutoHomeState::READ_ONLY;
 std::unique_ptr<SerialOwnerLease> owner_lease_,lease_;
 std::unique_ptr<FileAutoHomeJournal> journal_;
 std::unique_ptr<rars_arm::RarsArm> sdk_;std::unique_ptr<SdkHomeTransport> transport_;
 std::unique_ptr<AutoHomeController> home_;
 rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr return_home_,emergency_,planned_disable_;
 uint64_t logged_timeout_id_=0;
 ScanHomeReference scan_home_reference_;double scan_home_tolerance_=.025;
 rclcpp::Publisher<rars01_state_interfaces::msg::ArmFastState>::SharedPtr fast_state_;
 rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_;rclcpp::TimerBase::SharedPtr timer_;
 rclcpp::Publisher<std_msgs::msg::String>::SharedPtr temperatures_;
 ArmClock::time_point next_temperature_{};
};
/**
 * @brief Initialize this executable and run the ArmOwner component with its configured interfaces.
 * @param[in] argc Number of command-line arguments, including the executable name.
 * @param argv Command-line argument vector; mode and configuration choices are parsed by this
 *   executable.
 * @return Process exit status: zero for normal completion, otherwise the implemented failure code.
 */
int main(int argc,char** argv){rclcpp::init(argc,argv);try{auto owner=std::make_shared<ArmOwner>();owner->PrepareMemory();rclcpp::spin(owner);}catch(const std::exception& e){RCLCPP_ERROR(rclcpp::get_logger("rars_r3"),"Failed closed: %s",e.what());rclcpp::shutdown();return 1;}rclcpp::shutdown();}
