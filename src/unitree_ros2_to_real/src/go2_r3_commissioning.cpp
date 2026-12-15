/**
 * @file go2_r3_commissioning.cpp
 * @brief Go2 r3 commissioning component implementation and executable support.
 */
#include "christmas_manual_gate.hpp"
#include "r3_commissioning.hpp"
#include "real_controller_core.hpp"
#include "policy_tensor_io.hpp"
#include "output_lease.hpp"
#include "sdk_mode_session.hpp"
#include "sport_query_schedule.hpp"
#include "async_mode_worker.hpp"
#include "motion_trace.hpp"
#include "control_latency.hpp"
#include "latest_lowstate_control.hpp"
#include "lowstate_timing.hpp"
#include "receiver_schedstat.hpp"
#include "arm_status_snapshot.hpp"
#include "arm_fast_snapshot.hpp"
#include <go2_navigation_interfaces/msg/navigation_readiness.hpp>
#include "navigation_request_gate.hpp"
#include "control_diagnostics.hpp"
#include "transition_events.hpp"
#include "control_executors.hpp"
#include "ros_context_work.hpp"
#include "policy_rt_registration.hpp"
#include "policy_thread.hpp"
#include "policy_process.hpp"
#include "isolated_replay.hpp"
#include <future>
#include <time.h>
#include <ATen/Parallel.h>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <mutex>
#include <functional>
#include <filesystem>
#include <cmath>
#include <algorithm>
#include <limits>
#include <cstdlib>
#include <ctime>
#include <fstream>
using namespace sim2real;
namespace {
#ifdef R3_COMPUTE_PROBE_ONLY
constexpr bool compute_probe=true;
#else
constexpr bool compute_probe=false;
#endif
#ifdef R3_LIVE_SHADOW_ONLY
constexpr bool live_shadow=true;
#else
constexpr bool live_shadow=false;
#endif
/**
 * @brief Reject a live probe unless its network-isolation contract is satisfied.
 * @throws std::runtime_error when its explicit validation or runtime guard fails.
 */
void RequireProbeNetwork() {
 if constexpr(!live_shadow) { RequireIsolatedReplay(); return; }
 const auto domain=std::getenv("ROS_DOMAIN_ID"),dds=std::getenv("CYCLONEDDS_URI");
 if(!domain||std::string(domain)!="0"||!dds||std::string(dds).find("name=\"enP8p1s0\"")==std::string::npos)
  throw std::runtime_error("Live shadow requires real domain0/enP8p1s0");
}
/**
 * @brief Read or convert the clock value used by this timing interface.
 * @return The result of
 *   `clock_gettime(CLOCK_THREAD_CPUTIME_ID,&t)==0?int64_t(t.tv_sec)*1000000000+t.tv_nsec:-1`.
 */
int64_t ThreadCpuNs(){timespec t{};return clock_gettime(CLOCK_THREAD_CPUTIME_ID,&t)==0?int64_t(t.tv_sec)*1000000000+t.tv_nsec:-1;}
/**
 * @brief Read or convert the clock value used by this timing interface.
 * @param[in] ns Ns value in the representation given by `int64_t ns`.
 * @return The result of `SafetyTime(std::chrono::nanoseconds(ns))`.
 */
SafetyTime TimeNs(int64_t ns){return SafetyTime(std::chrono::nanoseconds(ns));}
/**
 * @brief Compute signed elapsed seconds between two instants in the safety clock domain.
 * @param[in] now Current control time; use the same monotonic clock domain as the retained
 *   timestamps.
 * @param[in] stamp Stamp value in the representation given by `SafetyTime stamp`.
 * @return The result of `std::chrono::duration<double>(now-stamp).count()`.
 */
double Age(SafetyTime now,SafetyTime stamp){return std::chrono::duration<double>(now-stamp).count();}
/**
 * @brief Load exactly six finite arm values from YAML, rejecting invalid length or nonfinite
 *   entries.
 * @param[in] n N exposing `as`.
 * @return Current `a` value.
 * @throws std::runtime_error when its explicit validation or runtime guard fails.
 * @throws std::runtime_error when its explicit validation or runtime guard fails.
 */
std::array<float,6> Six(const YAML::Node& n){auto v=n.as<std::vector<float>>();if(v.size()!=6)throw std::runtime_error("Exactly six arm values required");std::array<float,6> a;std::copy(v.begin(),v.end(),a.begin());for(float x:a)if(!std::isfinite(x))throw std::runtime_error("Invalid arm values");return a;}
/**
 * @brief Format twelve motor values as a YAML flow sequence for diagnostics.
 * @param[in] values Values elements in the ordering required by the declared container type.
 * @return The result of `e.c_str()`.
 */
std::string FloatList(const std::array<float,12>& values){YAML::Emitter e;e<<YAML::Flow<<std::vector<float>(values.begin(),values.end());return e.c_str();}
}
/**
 * @brief ROS adapter owning control callback groups, policy scheduling and the guarded native
 *   supervisor.
 */
class R3Node final:public rclcpp::Node {
 public:
 /**
  * @brief Construct R3Node from the supplied dependencies and initial configuration.
  * @throws std::runtime_error when its explicit validation or runtime guard fails.
  * @throws std::runtime_error when its explicit validation or runtime guard fails.
  * @throws std::runtime_error when its explicit validation or runtime guard fails.
  */
 R3Node():Node("go2_r3_commissioning") {
  at::set_num_threads(1);at::set_num_interop_threads(1);
  rcl_interfaces::msg::ParameterDescriptor immutable;immutable.read_only=true;
  if(declare_parameter<bool>("cooperative_policy_registration",false,immutable))policy_rt_=std::make_unique<PolicyRtRegistration>();
  const auto config=declare_parameter<std::string>("config_path","",immutable);
  const auto model=declare_parameter<std::string>("model_path","",immutable);
  const auto y=YAML::LoadFile(config),d=y["real_deployment"],r=d["r3_commissioning"],trace_config=r["motion_diagnostics"];
  const bool trace_enabled=declare_parameter<bool>("motion_diagnostics_enabled",compute_probe||trace_config["enabled"].as<bool>(),immutable);
  const double trace_seconds=declare_parameter<double>("motion_diagnostics_duration_s",trace_config["duration_s"].as<double>(),immutable);
  const auto trace_prefix=declare_parameter<std::string>("motion_diagnostics_path",trace_config["path"].as<std::string>(),immutable);
  if(trace_enabled) {
   const auto path=trace_prefix+"-"+std::to_string(SafetyClock::now().time_since_epoch().count())+".csv";
   motion_trace_=std::make_unique<MotionTrace>(path,trace_seconds,trace_config["queue_capacity"].as<size_t>(),trace_config["writer_idle_ms"].as<int>(),trace_config["max_duration_s"].as<double>());
   RCLCPP_INFO(get_logger(),"Temporary motion diagnostics: %s; auto-stop after %.1fs from first sample",path.c_str(),trace_seconds);
  }
  services_.push_back(create_service<std_srvs::srv::Trigger>("/go2/diagnostics/stop_motion_log",[this](std_srvs::srv::Trigger::Request::SharedPtr,std_srvs::srv::Trigger::Response::SharedPtr response){
   if(motion_trace_)motion_trace_->Stop();response->success=true;response->message="motion logging stopped; queued rows drain asynchronously";
  }));
  const auto& overrides=get_node_parameters_interface()->get_parameter_overrides();
  for(const char* obsolete:{"control_mode","motion_commands_enabled","remote_test_mode","remote_rl_mode"})
   if(overrides.count(obsolete))throw std::runtime_error(std::string("Obsolete parameter ")+obsolete+"; select operation_profile=remote_rl or full_navigation_mission");
  const auto profile_name=declare_parameter<std::string>("operation_profile","",immutable);
  const auto operation=profile_name.empty()?OperationProfile::READ_ONLY:ParseOperationProfile(profile_name);
  const auto capabilities=ResolveOperationCapabilities(operation);
  read_only_=declare_parameter<bool>("read_only",!capabilities.physical_leg_output,immutable);
  if(read_only_!=!capabilities.physical_leg_output)throw std::runtime_error("read_only conflicts with selected operation_profile");
  if(compute_probe&&!read_only_)throw std::runtime_error("Diagnostic executable cannot enable physical output");
  memory_lock_.Require(declare_parameter<bool>("memory_lock_required",!read_only_,immutable));
  if(!read_only_&&!memory_lock_.required())throw std::runtime_error("Physical leg output requires memory_lock_required=true");
  automatic_sequence_=declare_parameter<bool>("remote_auto_sequence",r["runtime"]["remote_auto_sequence"].as<bool>(),immutable);
  control_mode_=capabilities.command_source==CommandSource::NAVIGATION?"full_navigation_mission":"remote_rl";
  motion_commands_enabled_=capabilities.allow_nonzero_velocity;
  remote_rl_mode_=capabilities.command_source==CommandSource::REMOTE&&motion_commands_enabled_;
  network_interface_=declare_parameter<std::string>("network_interface","",immutable);
  receiver_trace_path_=declare_parameter<std::string>("receiver_diagnostics_path","",immutable);
  io_trace_path_=declare_parameter<std::string>("io_diagnostics_path","",immutable);
  if(!receiver_trace_path_.empty()||!io_trace_path_.empty()) {
   RequireProbeNetwork();
   if(!read_only_||!network_interface_.empty())throw std::runtime_error("Input/IO diagnostics require read_only and no SDK interface");
   if(!receiver_trace_path_.empty())receiver_trace_.reserve(300001);
   if(!io_trace_path_.empty())io_trace_.reserve(300001);
  }
  worker_self_test_frames_=declare_parameter<int>("policy_worker_self_test_frames",r["diagnostics"]["policy_worker_self_test_frames"].as<int>(),immutable);
  if(worker_self_test_frames_<0||worker_self_test_frames_>1000)throw std::runtime_error("worker self test frames must be 0..1000");
  if(worker_self_test_frames_) {
   RequireIsolatedReplay();
   const auto domain=std::getenv("ROS_DOMAIN_ID"),dds=std::getenv("CYCLONEDDS_URI");
   if(operation!=OperationProfile::READ_ONLY||!read_only_||!network_interface_.empty()||
      !domain||std::string(domain)!="228"||!dds||std::string(dds).find("name=\"lo\"")==std::string::npos)
    throw std::runtime_error("Worker self test requires read_only, domain228, loopback and empty SDK interface");
  }
  if constexpr(compute_probe) {
   RequireProbeNetwork();
   const auto domain=std::getenv("ROS_DOMAIN_ID"),dds=std::getenv("CYCLONEDDS_URI");
   if((!live_shadow&&(!domain||std::string(domain)!="228"||!dds||std::string(dds).find("name=\"lo\"")==std::string::npos))||
      operation!=OperationProfile::READ_ONLY||!read_only_||!network_interface_.empty())
    throw std::runtime_error("Compute probe requires loopback domain228, read_only profile and empty SDK interface");
   probe_shared_executor_=declare_parameter<bool>("probe_shared_executor",false,immutable);
   if(probe_shared_executor_&&policy_rt_)throw std::runtime_error("RT requires dedicated policy executor");
   const double seconds=declare_parameter<double>("probe_duration_s",r["diagnostics"]["probe_duration_s"].as<double>(),immutable);
   if(!std::isfinite(seconds)||seconds<=0||seconds>r["diagnostics"]["probe_max_duration_s"].as<double>())throw std::runtime_error("Probe duration must be 0..600 seconds");
   probe_stop_=create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(seconds)),[]{rclcpp::shutdown();});
  }
  sdk_helper_=(std::filesystem::read_symlink("/proc/self/exe").parent_path()/"go2_mode_switch").string();
  if(declare_parameter<bool>("enable_actuator_output",false,immutable))throw std::runtime_error("startup output must be false; use explicit service gate");
  sdk_session_=std::make_shared<ModeSessionProcess>(sdk_helper_,network_interface_,config);
  sdk_worker_=std::make_unique<AsyncModeWorker>([session=sdk_session_](bool release,int timeout){return session->Request(release,timeout);});
  core_.Load(config,model);
  // Warm TorchScript before any subscriptions, output publisher or takeover.
  // Discard all warm-up targets; the real RL entry resets history from feedback.
  {
   InitializePolicyThread();
   torch::InferenceMode inference;
   auto& a=core_.agent();a.obs.dof_pos=a.params.default_dof_pos.clone();a.ResetPolicyState();
   const int warmup=r["diagnostics"]["policy_warmup_frames"].as<int>();
   if(warmup<1)throw std::runtime_error("Invalid configured policy warmup");
   for(int i=0;i<warmup;++i){const auto q=a.Act();
    if(q.numel()!=12||!torch::isfinite(q).all().item<bool>())throw std::runtime_error("Policy warm-up returned invalid targets");
   }
   a.ResetPolicyState();
  }
  const auto latency=r["control_latency"];
  if(latency && latency["enabled"].as<bool>()) {
   const auto path=latency["path"].as<std::string>()+"-"+std::to_string(ControlMonotonicNs())+".csv";
   control_latency_=std::make_unique<ControlLatency>(path,latency["queue_capacity"].as<size_t>(),latency["duration_s"].as<double>(),latency["flush_ms"].as<int>(),latency["writer_idle_ms"].as<int>());
   RCLCPP_INFO(get_logger(),"Control latency trace: %s (CLOCK_MONOTONIC); control mutex=PTHREAD_PRIO_INHERIT",path.c_str());
  }
  home_tolerance_=d["rars01"]["auto_home"]["home_tolerance_rad"].as<double>();
  if(!std::isfinite(home_tolerance_)||home_tolerance_<=0)throw std::runtime_error("Invalid HOME tolerance");
  auto profile=LoadR3Profile(y);
  const auto limits=capabilities.command_source==CommandSource::NAVIGATION?profile.NavigationBounds():profile.RemoteBounds();
  RCLCPP_INFO(get_logger(),"Motion profile %s: command limits vx=%.3f vy=%.3f wz=%.3f",OperationProfileName(operation),limits[0],limits[1],limits[2]);
  policy_period_ns_=int64_t(profile.policy_period_ms)*1000000;
  const auto execution=r["runtime"]["policy_execution"].as<std::string>("monotonic_thread");
  if(execution!="monotonic_thread"&&execution!="ros_executor")throw std::runtime_error("Invalid policy_execution");
  if(!read_only_&&execution!="monotonic_thread")throw std::runtime_error("Physical policy requires monotonic_thread");
  direct_policy_=execution=="monotonic_thread"&&!probe_shared_executor_;
  if(memory_lock_.required()&&!direct_policy_)throw std::runtime_error("Memory-locked policy requires its dedicated worker");
  profile.controlled_stop_lie_down_trial=declare_parameter<bool>("controlled_stop_lie_down_trial",profile.controlled_stop_lie_down_trial,immutable);
  supervisor_=std::make_unique<R3Supervisor>(profile,operation);
  sdk_query_schedule_=std::make_unique<SportQuerySchedule>(profile.sport_startup_only,profile.sdk_query_period_ms);
  if(policy_rt_) {
   const auto guardian=r["guardian"];
   const auto seconds=guardian["native_registration_timeout_s"].as<double>();
   const auto poll=guardian["native_registration_poll_ms"].as<int>();
   if(!std::isfinite(seconds)||seconds<=0||seconds>8||poll<1||poll>100)throw std::runtime_error("Invalid native RT admission timing");
   policy_rt_->registration_timeout_ns=uint64_t(seconds*1.e9);policy_rt_->registration_poll_ms=poll;
  }
  navigation_gate_=std::make_unique<NavigationRequestGate>(profile.NavigationBounds(),profile.command_timeout_s);
  lowcmd_wait_=std::make_unique<LowCmdDiscoveryWait>(profile.lowcmd_discovery_timeout_s,profile.lowcmd_clear_duration_s);
  lowstate_=LowStateReader(profile.lowstate_timeout_s);
  lowstate_control_=std::make_unique<LatestLowStateControl>(profile.remote_timeout_s);
  lowstate_channel_=std::make_unique<LatestLowStateChannel>(profile.lowstate_timeout_s,r["remote"]["controlled_abort_chord"].as<std::vector<std::string>>(),r["remote"]["emergency_chord"].as<std::vector<std::string>>(),d["remote"]["takeover_hold_s"].as<double>(),profile.remote_timeout_s);
  output_lock_=r["output_lock"].as<std::string>();
  inputs_.ready.model_loaded=core_.loaded();inputs_.ready.config_valid=true;inputs_.ready.transport_ready=!read_only_;
  status_=create_publisher<std_msgs::msg::String>("/go2/locomotion_status",10);
  // Parsing arm/NAV status must not exclude delivery of the next leg sample
  // through the default mutually-exclusive callback group.
  state_group_=create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions state_options;state_options.callback_group=state_group_;
  // LowState must not wait for either shared status/service executor worker.
  lowstate_group_=create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,false);
  rclcpp::SubscriptionOptions lowstate_options;lowstate_options.callback_group=lowstate_group_;
  low_sub_=create_subscription<unitree_go::msg::LowState>("/lowstate",rclcpp::SensorDataQoS().keep_last(1),[this](unitree_go::msg::LowState::ConstSharedPtr m,const rclcpp::MessageInfo& info){
   ControlScope callback(control_latency_.get(),5,__LINE__);
   const auto callback_started=SafetyClock::now();
   int64_t trace_real_ns=0,trace_clock_end_ns=0,trace_cpu_ns=-1,trace_wait_ns=-1;
   if(!receiver_trace_path_.empty()) {
    trace_real_ns=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
    trace_clock_end_ns=SafetyClock::now().time_since_epoch().count();
    trace_cpu_ns=ThreadCpuNs();trace_wait_ns=ReceiverRunnableWaitNs();
   }
   const auto now=callback_started; // Local callback receipt, never a robot measurement timestamp.
   lowstate_timing_.Receive(now);
   lowstate_channel_->Receive(*m,now);
   if(policy_rt_)policy_rt_->Input();
   if(!receiver_trace_path_.empty()) {
    if(receiver_trace_.size()<receiver_trace_.capacity())receiver_trace_.push_back({m->tick,callback_started.time_since_epoch().count(),now.time_since_epoch().count(),trace_real_ns,trace_clock_end_ns,info.get_rmw_message_info().source_timestamp,info.get_rmw_message_info().received_timestamp,trace_cpu_ns,SafetyClock::now().time_since_epoch().count(),trace_wait_ns});
    else ++receiver_trace_dropped_;
   }
  },lowstate_options);
  sport_sub_=create_subscription<std_msgs::msg::String>("/go2/commissioning/sport_observation",10,[this](std_msgs::msg::String::ConstSharedPtr m){
   ControlLock lock(mutex_,control_latency_.get(),__LINE__);if(!network_interface_.empty())return;try{auto y=YAML::Load(m->data);inputs_.sport=ParseSportMode(y["state"].as<std::string>());inputs_.sport_stamp=TimeNs(y["observed_ns"].as<int64_t>());}
   catch(...){inputs_.sport=SportMode::ERROR;inputs_.sport_stamp=SafetyTime{};}
  });
  const auto nav_transport=declare_parameter<std::string>("navigation_state_transport","json",immutable);
  if(nav_transport!="json"&&nav_transport!="typed")throw std::runtime_error("invalid navigation_state_transport");
  navigation_readiness_topic_=nav_transport=="typed"?"/go2/mission/readiness_typed":"/go2/mission/readiness";
  // Only the FAR bridge configured for validated room goals publishes this envelope.
  if(operation==OperationProfile::MAP_NAVIGATION) {
   if(nav_transport!="typed")throw std::runtime_error("map_navigation requires typed readiness");
   navigation_readiness_topic_="/go2/room/readiness_typed";
  }
  if(nav_transport=="typed") {
   typed_readiness_sub_=create_subscription<go2_navigation_interfaces::msg::NavigationReadiness>(navigation_readiness_topic_,rclcpp::QoS(1),[this](go2_navigation_interfaces::msg::NavigationReadiness::ConstSharedPtr m){
    ControlLock lock(mutex_,control_latency_.get(),__LINE__);
    try {
     if(m->schema_version!=1||m->observed_ns>uint64_t(std::numeric_limits<int64_t>::max()))throw std::runtime_error("invalid navigation schema/time");
     const auto stamp=TimeNs(int64_t(m->observed_ns));
     if(!navigation_gate_->Observe(m->session_id,m->navigation_ready,m->command_enabled,stamp,SafetyClock::now())){
      if(!navigation_gate_->Ready(SafetyClock::now()))mission_perception_ready_=false;
      return;
     }
     mission_readiness_stamp_=stamp;mission_session_=m->session_id;mission_perception_ready_=m->perception_ready;
     if(control_mode_=="full_navigation_mission"&&motion_commands_enabled_&&supervisor_->system_state()!=SystemState::CONTROLLED_STOP&&!supervisor_->fault_latched())
      navigation_gate_->Accept(m->session_id,m->command,m->command_age_s,stamp,SafetyClock::now());
    }catch(...){navigation_gate_->Invalidate();mission_readiness_stamp_={};mission_perception_ready_=false;}
   },state_options);
  } else mission_readiness_sub_=create_subscription<std_msgs::msg::String>("/go2/mission/readiness",rclcpp::QoS(1),[this](std_msgs::msg::String::ConstSharedPtr message){
   YAML::Node decoded;std::string decode_error;
   try{if(message->data.size()>4096)throw std::runtime_error("oversize navigation envelope");decoded=YAML::Load(message->data);}
   catch(const std::exception& e){decode_error=e.what();}
   ControlLock lock(mutex_,control_latency_.get(),__LINE__);
   try{if(!decode_error.empty())throw std::runtime_error(decode_error);
    const auto& y=decoded;const auto stamp=TimeNs(y["observed_ns"].as<int64_t>());
    const auto session=y["session_id"].as<std::string>();const bool ready=y["navigation_ready"].as<bool>();
    if(!navigation_gate_->Observe(session,ready,y["command_enabled"].as<bool>(),stamp,SafetyClock::now())) {
     if(!navigation_gate_->Ready(SafetyClock::now()))mission_perception_ready_=false;
     return;
    }
    mission_readiness_stamp_=stamp;mission_session_=session;
    mission_perception_ready_=y["perception_ready"].as<bool>();
    // Atomic envelope binds readiness, session and velocity. /cmd_vel remains
    // a standard output for diagnostics; unbound publishers cannot drive R3.
    const auto c=y["command"];
    if(!c.IsSequence()||c.size()!=3)throw std::runtime_error("invalid navigation command shape");
    if(control_mode_=="full_navigation_mission"&&motion_commands_enabled_&&supervisor_->system_state()!=SystemState::CONTROLLED_STOP&&!supervisor_->fault_latched())
     navigation_gate_->Accept(session,{c[0].as<double>(),c[1].as<double>(),c[2].as<double>()},y["command_age_s"].as<double>(),stamp,SafetyClock::now());
   }catch(...){navigation_gate_->Invalidate();mission_readiness_stamp_={};mission_perception_ready_=false;}
  },state_options);
  if(operation==OperationProfile::CHRISTMAS) {
   christmas_health_sub_=create_subscription<std_msgs::msg::String>("/go2/mission/health",rclcpp::QoS(1),[this](std_msgs::msg::String::ConstSharedPtr m){
    YAML::Node value;bool decoded=false;
    try{if(m->data.size()<=32768){value=YAML::Load(m->data);decoded=true;}}catch(...){}
    ControlLock lock(mutex_,control_latency_.get(),__LINE__);
    try{
     if(!decoded)throw std::runtime_error("invalid Christmas health");
     const auto now=SafetyClock::now();const auto& v=value;
     const bool allowed=v["task_mode"].as<std::string>("")=="christmas"&&v["phase"].as<std::string>("")=="BOX_PUSH_READY"&&
      v["manual_rl_allowed"].as<bool>(false)&&v["ready"].as<bool>(false)&&v["physical"].as<bool>(false)&&
      v["controller_session_id"].as<std::string>("")==controller_session_id_&&v["navigation_session_id"].as<std::string>("")==mission_session_;
     std::array<double,6> q{};
     if(allowed){const auto values=v["box_hold_q"].as<std::vector<double>>();if(values.size()!=7)throw std::runtime_error("invalid hold pose");std::copy_n(values.begin(),6,q.begin());}
     christmas_gate_.Observe(v["observed_ns"].as<int64_t>(),now.time_since_epoch().count(),allowed,
      v["box_plan_id"].as<uint64_t>(0),v["session_id"].as<std::string>(),q);
    }catch(...){christmas_gate_.Revoke();}
   },state_options);
  }
  arm_home_client_=create_client<std_srvs::srv::Trigger>("/rars01/control/return_home");
  arm_planned_disable_client_=create_client<std_srvs::srv::Trigger>("/rars01/control/planned_disable");
  arm_emergency_client_=create_client<std_srvs::srv::Trigger>("/rars01/control/emergency_disable");
  nav_cancel_client_=create_client<std_srvs::srv::Trigger>("/go2/mission/cancel_navigation");
  manipulation_cancel_client_=create_client<std_srvs::srv::Trigger>("/rars01/mission/cancel_manipulation");
  port_group_=create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  port_timer_=create_wall_timer(std::chrono::milliseconds(profile.port_period_ms),[this]{
   WithRosContext(get_node_base_interface()->get_context(),[this]{PortTick();});
  },port_group_);
  const auto arm_transport=declare_parameter<std::string>("arm_state_transport","yaml",immutable);
  if(arm_transport!="yaml"&&arm_transport!="typed")throw std::runtime_error("invalid arm_state_transport");
  if(arm_transport=="typed") {
   arm_fast_sub_=create_subscription<rars01_state_interfaces::msg::ArmFastState>("/rars01/commissioning/fast_state",rclcpp::QoS(1),[this](rars01_state_interfaces::msg::ArmFastState::ConstSharedPtr m){
    ControlScope callback(control_latency_.get(),4,__LINE__);
    auto parsed=ParseArmFastStatus(*m,home_tolerance_,SafetyClock::now());
    ControlLock lock(mutex_,control_latency_.get(),__LINE__);
    ApplyArmStatus(parsed,inputs_,arm_q_,arm_dq_,arm_target_);arm_error_.swap(parsed.error);
   },state_options);
  } else arm_sub_=create_subscription<std_msgs::msg::String>("/rars01/commissioning/state",rclcpp::QoS(1),[this](std_msgs::msg::String::ConstSharedPtr m){
   ControlScope callback(control_latency_.get(),4,__LINE__);
   auto parsed=ParseArmStatus(m->data,home_tolerance_,SafetyClock::now());
   {
    ControlLock lock(mutex_,control_latency_.get(),__LINE__);
    ApplyArmStatus(parsed,inputs_,arm_q_,arm_dq_,arm_target_);
    arm_error_.swap(parsed.error);
   }
  },state_options);
  enable_=create_service<std_srvs::srv::SetBool>("/go2/commissioning/enable_output",[this](const std_srvs::srv::SetBool::Request::SharedPtr req,std_srvs::srv::SetBool::Response::SharedPtr res){
   ControlLock lock(mutex_,control_latency_.get(),__LINE__);const auto now=SafetyClock::now();
   const bool stopped=HandleRemote(now);
   if(req->data&&stopped){res->success=false;res->message="operator stop takes priority over output enable";return;}
   supervisor_->CancelRemoteSequence();
   const auto result=SetOutput(req->data,now);res->success=result.success;res->message=result.message;
  });
  Trigger("request_hold",[this](auto now){return supervisor_->Dispatch(SystemEvent::REQUEST_HOLD,now);});
  Trigger("request_stand",[this](auto now){return supervisor_->Dispatch(SystemEvent::REQUEST_STAND,now);});
  Trigger("request_rl",[this](auto now){return supervisor_->Dispatch(SystemEvent::REQUEST_RL,now);});
  Trigger("request_lie_down",[this](auto now){return supervisor_->Dispatch(SystemEvent::REQUEST_LIE_DOWN,now);});
  Trigger("controlled_abort",[this](auto now){return supervisor_->Dispatch(SystemEvent::REQUEST_X,now);});
  Trigger("emergency_damp",[this](auto now){return supervisor_->Dispatch(SystemEvent::REQUEST_B,now);});
  Trigger("request_return_to_stock",[this](auto now){return supervisor_->Dispatch(SystemEvent::RETURN_TO_STOCK,now);});

  io_group_=create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,false);
  const int io_ms=r["lowcmd_period_ms"].as<int>();if(io_ms!=2)throw std::runtime_error("Current transport profile expects SDK example 2ms period");
  io_timer_=create_wall_timer(std::chrono::milliseconds(io_ms),[this](const rclcpp::TimerInfo& info){
   ControlScope callback(control_latency_.get(),3,__LINE__,info.expected_call_time.nanoseconds(),info.actual_call_time.nanoseconds());
   if(!io_trace_path_.empty()) {
    if(io_trace_.size()<io_trace_.capacity())io_trace_.push_back(SafetyClock::now().time_since_epoch().count());
    else ++io_trace_dropped_;
   }
   ControlLock lock(mutex_,control_latency_.get(),__LINE__);const auto now=SafetyClock::now();HandleRemote(now);
   lowstate_timing_.Use(inputs_.lowstate_stamp,SafetyClock::now());
   if(compute_probe||(motion_trace_&&motion_trace_->enabled())) {
    if(last_io_tick_!=SafetyTime{})io_interval_max_ms_=std::max(io_interval_max_ms_,Age(now,last_io_tick_)*1000.);
    last_io_tick_=now;
   }
   // NAV dropout/cancel changes velocity only, never switches leg mode.
   if(!read_only_&&control_mode_=="full_navigation_mission"&&supervisor_->system_state()==SystemState::ACTIVE&&supervisor_->NeedsPolicy()) {
    supervisor_->NavigationCommand(inputs_.navigation_ready?navigation_gate_->Get(now):std::array<double,3>{},now);
    last_deadman_=now;
   }
   if(supervisor_->state()==R3State::RL_ACTIVE&&Age(now,last_deadman_)>supervisor_->profile().command_timeout_s)
    supervisor_->CommandTimeout(now);
   auto packet=supervisor_->Tick(now);
   if(output_&&packet&&!supervisor_->AllowsPacket(*packet,now))supervisor_->Fault("crc_or_packet_validation",now);
   else if(output_&&packet) {
    try{{ControlScope publish(control_latency_.get(),6,__LINE__);output_->publish(*packet);}
     ++sent_;const auto published=SafetyClock::now();supervisor_->NotifyPacketPublished(*packet,published);
     if(motion_trace_&&motion_trace_->enabled()) {
      try{TraceMotionIo(*packet,published);}catch(...){motion_trace_->Stop();}
     }
    }catch(...){supervisor_->Fault("transport_exception",now);StopPublisher();}
   }
   if(output_&&!supervisor_->output_enabled())StopPublisher();
   TraceState(now);
   if(policy_rt_)policy_rt_->Io();
  },io_group_);
  policy_group_=create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,false);
  if(!direct_policy_)policy_timer_=create_wall_timer(std::chrono::milliseconds(profile.policy_period_ms),[this](const rclcpp::TimerInfo& info){PolicyCycle(info.expected_call_time.nanoseconds(),info.actual_call_time.nanoseconds());},policy_group_);
  status_group_=create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  status_timer_=create_wall_timer(std::chrono::milliseconds(profile.status_period_ms),[this]{StatusTick();},status_group_);
  RCLCPP_INFO(get_logger(),"R3 read_only=%d; startup disarmed; remote sequence requires fresh chord and all prerequisites",read_only_);
  RCLCPP_INFO(get_logger(),"config=%s fixed_kp=%s fixed_kd=%s rl_kp=%s rl_kd=%s",config.c_str(),FloatList(profile.kp).c_str(),FloatList(profile.kd).c_str(),FloatList(profile.rl_kp).c_str(),FloatList(profile.rl_kd).c_str());
 }
 /**
  * @brief Release the resources owned by this R3Node instance.
  */
 ~R3Node() override {
  try{FlushTransitions();}catch(const std::exception& e){RCLCPP_ERROR(get_logger(),"Final transition log failed: %s",e.what());}
  if(!receiver_trace_path_.empty()) {
   std::ofstream f(receiver_trace_path_);f<<"sequence,callback_begin_ns,receive_ns,callback_real_ns,clock_pair_end_ns,dds_source_ns,dds_receive_ns,thread_cpu_ns,callback_end_ns,thread_runqueue_wait_ns\n";
   for(const auto& r:receiver_trace_)f<<r.sequence<<','<<r.callback<<','<<r.receive<<','<<r.real<<','<<r.clock_end<<','<<r.dds_source<<','<<r.dds_receive<<','<<r.cpu<<','<<r.end<<','<<r.wait<<'\n';
   std::ofstream(receiver_trace_path_+".meta.json")<<"{\"dropped\":"<<receiver_trace_dropped_<<"}\n";
   if(!f)RCLCPP_ERROR(get_logger(),"Failed to export receiver diagnostics");
  }
  if(!io_trace_path_.empty()) {
   std::ofstream f(io_trace_path_);f<<"callback_begin_ns\n";for(auto t:io_trace_)f<<t<<'\n';
   std::ofstream(io_trace_path_+".meta.json")<<"{\"dropped\":"<<io_trace_dropped_<<"}\n";
   if(!f)RCLCPP_ERROR(get_logger(),"Failed to export IO diagnostics");
  }
 }
 /**
  * @brief Expose the callback group owned by the control I/O executor.
  * @return Current `io_group_` value.
  */
 auto IoGroup()const{return io_group_;}
 /**
  * @brief Expose the callback group that accepts low-state measurements.
  * @return Current `lowstate_group_` value.
  */
 auto LowStateGroup()const{return lowstate_group_;}
 /**
  * @brief Expose the callback group used for policy scheduling.
  * @return Current `policy_group_` value.
  */
 auto PolicyGroup()const{return policy_group_;}
 /**
  * @brief Read shared probe executor from the current stored state.
  * @return Current `probe_shared_executor_` value.
  */
 bool SharedProbeExecutor()const{return probe_shared_executor_;}
 /**
  * @brief Read direct policy from the current stored state.
  * @return Current `direct_policy_` value.
  */
 bool DirectPolicy()const{return direct_policy_;}
 /**
  * @brief Read policy period ns from the current stored state.
  * @return Current `policy_period_ns_` value.
  */
 int64_t PolicyPeriodNs()const{return policy_period_ns_;}
 /**
  * @brief Execute a due policy cycle and report its progress to the real-time guardian.
  * @param[in] expected Expected value in the representation given by `int64_t expected`.
  * @param[in] actual Actual value in the representation given by `int64_t actual`.
  */
 void PolicyCycle(int64_t expected,int64_t actual) {
  ControlScope callback(control_latency_.get(),2,__LINE__,expected,actual);
  if(policy_rt_)policy_rt_->Begin();
  PolicyTick(expected,actual);
  if(policy_rt_)policy_rt_->Complete();
 }
 private:
 // The IO callback handles the remote even while Torch is computing.
 // mutex_ serializes cancellation with PolicyResult and packet publication.
 /**
  * @brief The IO callback handles the remote even while Torch is computing.
  *
  * @details The IO callback handles the remote even while Torch is computing. mutex_ serializes
  *   cancellation with PolicyResult and packet publication.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 bool HandleRemote(SafetyTime now) {
  if constexpr(live_shadow) { Refresh(now); return false; }
  ConsumeLowState(now);
  const auto event=lowstate_control_->TakeDecision(*lowstate_channel_,now);Refresh(now,false);
  if(event==R3RemoteEvent::TAKEOVER&&(!memory_lock_.allows_control()||(policy_rt_&&!policy_rt_->Ready())))return false;
  switch(event) {
   case R3RemoteEvent::TAKEOVER: {
    if(supervisor_->system_state()==SystemState::SYSTEM_HOLD) {
     // Verify ownership at the restart edge, never poll the graph at 500Hz.
     inputs_.own_output_healthy=output_&&lease_&&lease_->acquired()&&count_publishers("/lowcmd")==1;
     supervisor_->Observe(inputs_,now);
    }
    const auto reply=((!read_only_&&automatic_sequence_))?supervisor_->Dispatch(SystemEvent::REQUEST_A,now):supervisor_->Takeover(now);
    sequence_message_=reply.message;break;
   }
   case R3RemoteEvent::CONTROLLED_ABORT:supervisor_->Dispatch(SystemEvent::REQUEST_X,now);break;
   case R3RemoteEvent::EMERGENCY:supervisor_->Dispatch(SystemEvent::REQUEST_B,now);break;
   default:break;
  }
  if(event!=R3RemoteEvent::NONE)last_event_=event;
  return event==R3RemoteEvent::CONTROLLED_ABORT||event==R3RemoteEvent::EMERGENCY;
 }
 /**
  * @brief Require coordinator readiness and an age-admitted navigation command.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The result of `inputs_.navigation_ready&&navigation_gate_->FreshCommand(now)`.
  */
 bool NavigationFresh(SafetyTime now) const {return inputs_.navigation_ready&&navigation_gate_->FreshCommand(now);}
 /**
  * @brief Compute absolute per-motor errors from the configured stand pose.
  * @return Current `errors` value.
  */
 std::array<float,12> StandErrors() const {
  std::array<float,12> errors{};
  for(int i=0;i<12;++i)errors[i]=std::abs(inputs_.measured_q[i]-supervisor_->profile().stand[i]);
  return errors;
 }
 // Called under mutex_; log changes, never every 2ms output tick.
 /**
  * @brief Called under mutex_; log changes, never every 2ms output tick.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  */
 void TraceState(SafetyTime now) {
  const auto state=supervisor_->phase();const auto& fault=supervisor_->last_fault();
  if(traced_state_&&*traced_state_==state&&traced_fault_==fault&&traced_latched_==supervisor_->fault_latched())return;
  traced_state_=state;traced_fault_=fault;traced_latched_=supervisor_->fault_latched();
  const auto errors=StandErrors();const auto worst=std::max_element(errors.begin(),errors.end());
  TransitionEvent event;event.fault=traced_latched_;
  event.data.Add("state",SystemStateName(supervisor_->system_state()));
  event.data.Add("phase",SystemPhaseName(state));
  event.data.Add("legacy_state",R3StateName(supervisor_->state()));
  event.data.Add("fault",fault);
  event.data.Add("fault_latched",traced_latched_);
  event.data.Add("sent_packets",sent_);
  event.data.Add("stand_error_max_rad",*worst);
  event.data.Add("stand_error_motor_index",std::distance(errors.begin(),worst));
  event.data.Add("policy_ms",last_policy_ms_);
  event.data.Add("policy_result_age_s",supervisor_->PolicyAgeSeconds(now));
  event.data.Add("policy_zero_handoff_pending",supervisor_->zero_policy_handoff_pending());
  event.data.Add("policy_inference_age_s",supervisor_->PolicyInferenceAgeSeconds(now));
  event.data.Add("policy_observation_age_s",supervisor_->PolicyObservationAgeSeconds(now));
  event.data.Add("policy_observation_timeout_s",supervisor_->profile().policy_observation_timeout_s);
  event.data.Add("lowstate_age_s",Age(now,inputs_.lowstate_stamp));
  event.data.Add("arm_feedback_age_s",Age(now,inputs_.arm_stamp));
  event.data.Add("arm_target_age_s",Age(now,inputs_.target_stamp));
  event.data.Add("sport_age_s",Age(now,inputs_.sport_stamp));
  event.data.Add("sport_state",SportModeName(inputs_.sport));
  event.data.Add("sport_query_ok",sdk_last_ok_);
  event.data.Add("sport_rpc_ms",sdk_rpc_ms_);
  event.data.Add("sport_query_failures",sdk_failures_);
  event.data.Add("sport_query_detail",sdk_detail_);
  event.data.Add("perception_graph_age_s",Age(now,graph_stamp_));
  event.data.Add("perception_mission_age_s",Age(now,mission_readiness_stamp_));
  event.data.Add("perception_mission_reported_ready",mission_perception_ready_);
  event.data.Add("perception_cancel_service_ready",manipulation_cancel_available_);
  event.data.Add("blockers",supervisor_->Blockers(now));
  transitions_.Push(std::move(event));
 }
 /**
  * @brief Replace the configured output.
  * @param[in] enable Whether enable is selected for this operation.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The `R3Reply` result computed from the accepted input values.
  */
 R3Reply SetOutput(bool enable,SafetyTime now) {
  if(enable&&!memory_lock_.allows_control())return {false,"MEMORY_LOCK_NOT_READY: output disabled"};
  if(enable&&policy_rt_&&!policy_rt_->Ready())return {false,"policy RT registration pending"};
  if(compute_probe&&enable)return {false,"compute probe has no actuator output"};
  if(enable&&sdk_release_pending_)return {false,"SDK release still pending"};
  if(enable&&read_only_)return {false,"read_only=true: physical output not available"};
  if(enable&&count_publishers("/lowcmd")!=0)return {false,"existing LowCmd publisher"};
  if(enable&&!lease_){lease_=std::make_unique<OutputLease>(output_lock_);if(!lease_->acquired()){lease_.reset();return {false,"output lease unavailable"};}}
  const auto result=supervisor_->Dispatch(enable?SystemEvent::ENABLE_OUTPUT:SystemEvent::DISABLE_OUTPUT,now);
  if(enable&&result.success){output_=create_publisher<unitree_go::msg::LowCmd>("/lowcmd",rclcpp::QoS(1));}
  else if(!enable)StopPublisher();
  else if(!sdk_release_pending_)lease_.reset();
  return result;
 }
 /**
  * @brief Consume completed asynchronous Sport queries while preserving genuine evidence timestamps
  *   and failure counts.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  */
 void SdkTick(SafetyTime now) {
  if(auto completed=sdk_worker_->Take()) {
   const auto result=std::move(*completed);const bool released_request=sdk_release_pending_;sdk_release_pending_=false;
   sdk_detail_=result.detail;
   sdk_last_ok_=result.ok;
   sdk_rpc_ms_=result.completed_ns>0?(result.completed_ns-result.started_ns)/1.e6:-1;
   // A timeout is not evidence that Sport became active. Keep the last genuine
   // observation, without renewing its timestamp. Startup-only admission is latched.
   if(result.ok) {
    inputs_.sport=ParseSportMode(result.state);inputs_.sport_stamp=TimeNs(result.started_ns);
    sdk_failures_=0;
   } else ++sdk_failures_;
   if(released_request&&!result.ok)supervisor_->Fault("sdk_release_failed: "+result.detail,now);
   if(!supervisor_->remote_sequence_active()&&!output_)lease_.reset();
   sdk_query_schedule_->Completed(now);
  }
  if(!network_interface_.empty()&&sdk_query_schedule_->Due(now,sdk_worker_->busy()))StartSdk(false,now);
 }
 /**
  * @brief Start sdk.
  * @param[in] release Whether release is selected for this operation.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  */
 void StartSdk(bool release,SafetyTime now) {
  if(sdk_worker_->busy()||network_interface_.empty()||(release&&read_only_))return;
  if(release&&supervisor_->output_enabled())return; // release belongs only to initial handover
  if(sdk_worker_->Submit(release,release?supervisor_->profile().sdk_release_timeout_ms:supervisor_->profile().sdk_query_timeout_ms)){
   if(!release){sdk_query_schedule_->Submitted();++sdk_status_queries_;}else ++sdk_release_requests_;
   sdk_release_pending_=release;sdk_started_=now;
  }
 }
 /**
  * @brief Advance admitted takeover and discovery settling outside the actuator-output callback.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  */
 void SequenceTick(SafetyTime now) {
  if(!supervisor_->remote_sequence_active()||output_)lowcmd_wait_->Reset();
  if(read_only_||!automatic_sequence_||sdk_release_pending_||!memory_lock_.allows_control()||(policy_rt_&&!policy_rt_->Ready()))return;
  // A pending read-only query must finish before the single release request.
  if(sdk_worker_->busy()&&!output_)return;
  // Start/advance DDS settling even while coordinator readiness is recovering.
  auto discovery=LowCmdWaitResult::WAITING;
  const bool released=supervisor_->SportReleased(now);
  if(supervisor_->remote_sequence_active()&&!output_&&(released||lowcmd_wait_->active())){
   discovery=lowcmd_wait_->Update(now,released,count_publishers("/lowcmd"));
   if(discovery==LowCmdWaitResult::TIMEOUT){
    sequence_message_="LowCmd discovery timeout after Sport release";
    supervisor_->Fault("remote_sequence_failed: "+sequence_message_,now);lowcmd_wait_->Reset();return;
   }
  }
  const auto action=supervisor_->RemoteSequenceNext(now);R3Reply result{true,""};
  if(supervisor_->preoutput_readiness_waiting())sequence_message_="waiting up to 2s for NAV/mission readiness; output disabled";
  switch(action) {
   case R3SequenceAction::RELEASE_SPORT:
    if(network_interface_.empty()){result={false,"SDK interface missing"};break;}
    if(!lease_)lease_=std::make_unique<OutputLease>(output_lock_);
    if(!lease_->acquired()){lease_.reset();result={false,"output lease busy before release"};break;}
    StartSdk(true,now);break;
   case R3SequenceAction::ENABLE_OUTPUT: {
    if(discovery!=LowCmdWaitResult::CLEAR){sequence_message_="waiting for fresh Sport release and no LowCmd publishers";break;}
    result=SetOutput(true,now);
    if(result.success){lowcmd_wait_->Reset();sequence_message_="LowCmd discovery clear; output enabled";}
    break;
   }
   case R3SequenceAction::STAND:result=supervisor_->Dispatch(SystemEvent::REQUEST_STAND,now);break;
   case R3SequenceAction::RL:result=supervisor_->Dispatch(SystemEvent::REQUEST_RL,now);break;
   default:break;
  }
  if(!result.success){lowcmd_wait_->Reset();sequence_message_=result.message;supervisor_->Fault("remote_sequence_failed: "+result.message,now);}
  if(!supervisor_->remote_sequence_active())lowcmd_wait_->Reset();
 }
 /**
  * @brief Register a commissioning Trigger service that gives an observed operator stop priority
  *   over its request.
  * @param[in] name Name text used by this operation.
  * @param[in] request Request carrying the caller input and the identity needed for admission.
  */
 void Trigger(const std::string& name,std::function<R3Reply(SafetyTime)> request) {
  services_.push_back(create_service<std_srvs::srv::Trigger>("/go2/commissioning/"+name,[this,request,name](std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr res){
   ControlLock lock(mutex_,control_latency_.get(),__LINE__);auto now=SafetyClock::now();
   const bool stopped=HandleRemote(now);
   if(stopped&&name!="controlled_abort"&&name!="emergency_damp") {
    res->success=false;res->message="operator stop takes priority over control request";return;
   }
   auto r=request(now);res->success=r.success;res->message=r.message;
  }));
 }
 // DDS discovery and startup SDK orchestration belong to the existing
 // service worker, never to the periodic inference worker. Preserve the
 // original policy-period polling and graph lease; a stalled poll expires.
 /**
  * @brief DDS discovery and startup SDK orchestration belong to the existing service worker, never
  *   to the periodic inference worker.
  *
  * @details DDS discovery and startup SDK orchestration belong to the existing service worker,
  *   never to the periodic inference worker. Preserve the original policy-period polling and graph
  *   lease; a stalled poll expires.
  */
 void PollInfrastructure() {
  const auto started=SafetyClock::now();
  if(last_infrastructure_poll_!=SafetyTime{} &&
     (started-last_infrastructure_poll_).count()<policy_period_ns_)return;
  last_infrastructure_poll_=started;
  size_t publishers;bool nav_unique,nav_cancel,manipulation_cancel,christmas_unique=false;
  try {
   publishers=count_publishers("/lowcmd");
   if(supervisor_->operation_profile()==OperationProfile::CHRISTMAS)christmas_unique=count_publishers("/go2/mission/health")==1;
   nav_unique=count_publishers(navigation_readiness_topic_)==1;
   nav_cancel=nav_cancel_client_->service_is_ready();
   manipulation_cancel=manipulation_cancel_client_->service_is_ready();
  } catch(const std::exception&) {
   if(!rclcpp::ok())return;
   throw;
  }
  ControlLock lock(mutex_,control_latency_.get(),__LINE__);const auto now=SafetyClock::now();
  cached_publisher_count_=publishers;graph_stamp_=started;
  christmas_health_unique_=christmas_unique;
  nav_input_unique_=nav_unique;nav_cancel_available_=nav_cancel;
  manipulation_cancel_available_=manipulation_cancel;
  infrastructure_poll_s_=Age(now,started);
  SdkTick(now);HandleRemote(now);SequenceTick(now);
 }
 /**
  * @brief Consume supervisor orchestration requests and progress arm/navigation service work
  *   outside the output callback.
  */
 void PortTick() {
  PollInfrastructure();
  if constexpr(compute_probe)return; // No arm/NAV service requests from a shadow executor.
  ControlLock lock(mutex_,control_latency_.get(),__LINE__);const auto requests=supervisor_->ConsumePortRequests();
  const auto generation=supervisor_->orchestration_generation();
  if(requests.cancel_navigation){navigation_gate_->Invalidate();nav_cancel_pending_=true;nav_cancel_status_="pending";}
  if(requests.cancel_manipulation){manipulation_cancel_pending_=true;manipulation_cancel_status_="pending";}
  if(requests.arm_return_home){home_pending_=true;home_port_status_="pending";}
  if(requests.arm_planned_disable){planned_disable_pending_=true;planned_disable_port_status_="pending";}
  if(supervisor_->failed_arm_stop())home_pending_=false;
  if(supervisor_->phase()!=SystemPhase::ARM_DISABLE)planned_disable_pending_=false;
  if(requests.arm_emergency){home_pending_=false;emergency_pending_=true;emergency_port_status_="pending";}
  if(supervisor_->system_state()!=SystemState::CONTROLLED_STOP)home_pending_=false;
  if(home_pending_){
   if(!arm_home_client_->service_is_ready())home_port_status_="unavailable";
   else {home_pending_=false;home_port_status_="request_sent";
    arm_home_client_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>(),[this,generation](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future){
     ControlLock lock(mutex_,control_latency_.get(),__LINE__);if(generation!=supervisor_->orchestration_generation())return;
     try{const auto result=future.get();home_port_status_=result->success?"accepted_waiting_measured_home":"rejected: "+result->message;supervisor_->ArmHomeRequestAccepted(result->success,SafetyClock::now());}
     catch(const std::exception& e){home_port_status_=e.what();supervisor_->ArmHomeRequestAccepted(false,SafetyClock::now());}
    });
   }
  }
  if(planned_disable_pending_&&!planned_disable_inflight_){
   if(!arm_planned_disable_client_->service_is_ready())planned_disable_port_status_="unavailable; PD hold retained";
   else {
    planned_disable_pending_=false;planned_disable_inflight_=true;planned_disable_port_status_="request_sent";
    arm_planned_disable_client_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>(),[this,generation](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future){
     ControlLock lock(mutex_,control_latency_.get(),__LINE__);planned_disable_inflight_=false;
     if(generation!=supervisor_->orchestration_generation()||supervisor_->phase()!=SystemPhase::ARM_DISABLE)return;
     try{const auto result=future.get();planned_disable_port_status_=result->message;
      if(!result->success&&result->message=="WAIT_R3_PD_HOLD_CONFIRMED_ARM_DISABLE")planned_disable_pending_=true;
      else supervisor_->ArmPlannedDisableResult(result->success,SafetyClock::now());
     }catch(const std::exception& e){planned_disable_port_status_=e.what();supervisor_->ArmPlannedDisableResult(false,SafetyClock::now());}
    });
   }
  }
  if(emergency_pending_){
   if(!arm_emergency_client_->service_is_ready())emergency_port_status_="unavailable";
   else {emergency_pending_=false;emergency_port_status_="request_sent";
    arm_emergency_client_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>(),[this,generation](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future){
     ControlLock lock(mutex_,control_latency_.get(),__LINE__);if(generation!=supervisor_->orchestration_generation())return;
     try{const auto result=future.get();emergency_port_status_=(result->success?"accepted_not_physically_confirmed: ":"rejected: ")+result->message;supervisor_->ArmEmergencyResult(result->success,emergency_port_status_);}
     catch(const std::exception& e){emergency_port_status_=e.what();supervisor_->ArmEmergencyResult(false,emergency_port_status_);}
    });
   }
  }
  CancelPort(nav_cancel_pending_,nav_cancel_status_,nav_cancel_client_,generation,true);
  CancelPort(manipulation_cancel_pending_,manipulation_cancel_status_,manipulation_cancel_client_,generation,false);
 }
 /**
  * @brief Dispatch a pending task-cancel service request and admit its result only for the current
  *   orchestration generation.
  * @param[in,out] pending Whether pending is selected for this operation.
  * @param[in,out] status Status text used by this operation.
  * @param[in] client Client exposing `service_is_ready`, `async_send_request`.
  * @param[in] generation Operation generation used to reject work started before the current
  *   authority decision.
  * @param[in] navigation Whether navigation is selected for this operation.
  */
 void CancelPort(bool& pending,std::string& status,rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr client,uint64_t generation,bool navigation) {
  if(!pending)return;
  if(!client->service_is_ready()){status="unavailable; velocity/mission gate closed";return;}
  pending=false;status="request_sent";
  client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>(),[this,generation,navigation](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future){
   ControlLock lock(mutex_,control_latency_.get(),__LINE__);if(generation!=supervisor_->orchestration_generation())return;
   auto& status=navigation?nav_cancel_status_:manipulation_cancel_status_;
   try{const auto result=future.get();status=(result->success?"accepted: ":"rejected: ")+result->message;}catch(const std::exception& e){status=e.what();}
  });
 }
 // Called only with mutex_ held. Bounded work; no producer lock, no freshening
 // of buffered observations. Intermediate errors/releases survive a later frame.
 /**
  * @brief Called only with mutex_ held.
  *
  * @details Called only with mutex_ held. Bounded work; no producer lock, no freshening of buffered
  *   observations. Intermediate errors/releases survive a later frame.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  */
 void ConsumeLowState(SafetyTime now) {
  lowstate_control_->Apply(*lowstate_channel_,lowstate_,inputs_,*supervisor_,now);
 }
 /**
  * @brief Refresh the control-side input snapshot before evaluating the next output decision.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @param[in] consume_lowstate Whether consume lowstate is selected for this operation.
  */
 void Refresh(SafetyTime now,bool consume_lowstate=true) {
  // HandleRemote already read the latest state and polled: do not admit another frame
  // between that stop decision and the IO packet derived from these inputs.
  if(consume_lowstate)ConsumeLowState(now);
  inputs_.ready.lowstate_fresh=lowstate_.Fresh(now);inputs_.ready.remote_fresh=lowstate_control_->status().remote_valid;
  const bool mission_fresh=!mission_session_.empty()&&Age(now,mission_readiness_stamp_)>=0&&Age(now,mission_readiness_stamp_)<=supervisor_->profile().mission_timeout_s;
  const bool graph_fresh=graph_stamp_!=SafetyTime{}&&Age(now,graph_stamp_)>=0&&Age(now,graph_stamp_)<=supervisor_->profile().graph_timeout_s;
  inputs_.navigation_ready=graph_fresh&&navigation_gate_->Ready(now)&&nav_cancel_available_&&nav_input_unique_;
  inputs_.perception_ready=graph_fresh&&mission_fresh&&mission_perception_ready_&&manipulation_cancel_available_;
  inputs_.own_output_healthy=output_&&lease_&&lease_->acquired()&&cached_publisher_count_==1&&Age(now,graph_stamp_)>=0&&Age(now,graph_stamp_)<=supervisor_->profile().graph_timeout_s;
  supervisor_->Observe(inputs_,now);supervisor_->ConfirmStockObserved(now);
 }
 /**
  * @brief Revoke the owned leg publisher through its bounded output-stop path.
  */
 void StopPublisher(){supervisor_->Dispatch(SystemEvent::DISABLE_OUTPUT,SafetyClock::now());output_.reset();if(!sdk_release_pending_)lease_.reset();if(!output_&&!lease_)supervisor_->Dispatch(SystemEvent::OUTPUT_STOPPED,SafetyClock::now());}
 /**
  * @brief Accumulate command-send timing and append a rate-limited motion-trace snapshot.
  * @param[in] packet Packet exposing `motor_cmd`.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  */
 void TraceMotionIo(const unitree_go::msg::LowCmd& packet,SafetyTime now) {
  const double interval=last_trace_io_==SafetyTime{}?0:Age(now,last_trace_io_);last_trace_io_=now;
  if(interval>0){trace_io_min_=std::min(trace_io_min_,interval);trace_io_max_=std::max(trace_io_max_,interval);}
  if(last_trace_row_!=SafetyTime{}&&Age(now,last_trace_row_)<supervisor_->profile().trace_io_period_s)return;
  MotionTraceSample sample;sample.stamp_ns=std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count();
  sample.phase=int(supervisor_->phase());sample.packets=sent_;sample.interval_s=interval;
  sample.io_min_s=std::isfinite(trace_io_min_)?trace_io_min_:0;sample.io_max_s=trace_io_max_;
  sample.low_age_s=Age(now,inputs_.lowstate_stamp);sample.remote_age_s=Age(now,inputs_.remote_stamp);
  sample.arm_age_s=Age(now,inputs_.arm_stamp);sample.target_age_s=Age(now,inputs_.target_stamp);
  sample.result_age_s=supervisor_->PolicyAgeSeconds(now);
  const auto& remote=lowstate_control_->status();sample.sticks={remote.ly,-remote.rx,-remote.lx};
  sample.requested=control_mode_=="full_navigation_mission"?navigation_gate_->Get(now):remote_rl_requested_;sample.command=supervisor_->command();
  const auto& low=lowstate_.snapshot();sample.q=low.motor_q;sample.dq=low.motor_dq;sample.quat=low.quaternion_xyzw;
  for(int i=0;i<3;++i)sample.gyro[i]=low.gyro[i];
  for(int i=0;i<12;++i){sample.target[i]=packet.motor_cmd[i].q;sample.kp[i]=packet.motor_cmd[i].kp;sample.kd[i]=packet.motor_cmd[i].kd;}
  motion_trace_->Submit(sample);last_trace_row_=now;trace_io_min_=std::numeric_limits<double>::infinity();trace_io_max_=0;
 }
 public:
 /**
  * @brief Initialize inference state before enabling the policy worker.
  */
 void InitializePolicyWorker() {
  const auto& settings=InitializePolicyThread();
  thread_local bool prepared=false;
  if(!prepared) {
   // The constructor warms the JIT; this warms thread-local allocator/workspace
   // and stack on the worker that will actually run the periodic policy.
   if(memory_lock_.required()) {
    PrefaultControlStack();
    const auto warm=[this] {
     torch::InferenceMode inference;
     auto& agent=core_.agent();agent.ResetPolicyState();
     for(int i=0;i<20;++i) {
      const auto q=agent.Act();
      if(q.numel()!=12||!torch::isfinite(q).all().item<bool>())
       throw std::runtime_error("Policy worker warm-up returned invalid targets");
     }
     agent.ResetPolicyState();
    };
    warm();memory_lock_.Activate();PrefaultControlStack();warm();
    memory_lock_.VerifyAndPublish();
    const auto evidence=memory_lock_.evidence();
    RCLCPP_INFO(get_logger(),"MEMORY_LOCK_READY VmSize_kib=%llu VmRSS_kib=%llu VmLck_kib=%llu VmSwap_kib=%llu limit_bytes=%llu; worker warm-up complete; output disabled",
     (unsigned long long)evidence.virtual_kib,(unsigned long long)evidence.resident_kib,
     (unsigned long long)evidence.locked_kib,(unsigned long long)evidence.swap_kib,(unsigned long long)evidence.limit_bytes);
   }
   prepared=true;
  }
  if(policy_rt_)policy_rt_->Enter(memory_lock_);
  thread_local bool logged=false;
  if(!logged){RCLCPP_INFO(get_logger(),"Policy worker effective OpenMP max=%d interop=%d (thread initialized)",settings.openmp_max,settings.interop);logged=true;}
 }
 private:
 /**
  * @brief Run one policy evaluation for the accepted current observation.
  * @param[in] expected Expected value in the representation given by `int64_t expected`.
  * @param[in] actual Actual value in the representation given by `int64_t actual`.
  * @throws std::runtime_error when its explicit validation or runtime guard fails.
  * @throws std::runtime_error when its explicit validation or runtime guard fails.
  * @throws std::runtime_error when its explicit validation or runtime guard fails.
  */
 void PolicyTick(int64_t expected,int64_t actual) {
  // Fallback covers the diagnostic shared executor, whose workers are owned
  // by rclcpp. Normal execution initializes once before policy_executor.spin.
  InitializePolicyWorker();
  if(worker_self_test_frames_) {
   torch::InferenceMode inference;
   if(worker_self_test_done_==0)core_.agent().ResetPolicyState();
   if(omp_get_max_threads()!=1)throw std::runtime_error("OpenMP changed in policy worker");
   const auto action=core_.agent().Act();
   if(action.numel()!=12||!torch::isfinite(action).all().item<bool>()||omp_get_max_threads()!=1)
    throw std::runtime_error("Read-only worker self test failed");
   ++worker_self_test_done_;
   if(worker_self_test_done_==1||worker_self_test_done_==worker_self_test_frames_) {
    int actual_team=0;
    #pragma omp parallel reduction(max:actual_team)
    {actual_team=omp_get_num_threads();}
    if(actual_team!=1)throw std::runtime_error("Policy worker OpenMP team oversubscribed");
    RCLCPP_INFO(get_logger(),"Read-only production worker self test frame=%d actual diagnostic team=%d; targets discarded",worker_self_test_done_,actual_team);
   }
   if(worker_self_test_done_>=worker_self_test_frames_)rclcpp::shutdown();
   return;
  }
  std::array<float,6> armq,armdq,target;LowStateSnapshot low;std::array<double,3> cmd{};bool infer=false,reset=false;
  std::optional<PolicyTicket> ticket;
  std::optional<MotionTraceSample> trace;
  SafetyTime trace_remote_stamp{};
  const auto callback_started=SafetyClock::now();
  const auto graph_observed=callback_started; // No DDS discovery on the policy worker.
  {
   ControlLock lock(mutex_,control_latency_.get(),__LINE__);auto now=SafetyClock::now();
   if(!supervisor_->fault_latched()) {
    policy_release_delay_s_=std::max(0.,double(actual-expected)/1.e9);
    policy_input_wait_s_=Age(now,callback_started);
    policy_start_gap_s_=last_policy_start_==SafetyTime{}?0.:Age(now,last_policy_start_);
    last_policy_start_=now;
   }
   Refresh(now);
   remote_rl_requested_=RemoteStickCommand(lowstate_control_->status(),supervisor_->profile());
   if(!read_only_&&supervisor_->system_state()==SystemState::ACTIVE&&supervisor_->NeedsPolicy()) {
    std::array<double,3> selected{};
    if(motion_commands_enabled_) {
     if(control_mode_=="remote_rl") {
      selected=remote_rl_requested_;
      if(supervisor_->operation_profile()==OperationProfile::CHRISTMAS)
       selected=christmas_gate_.Select(now.time_since_epoch().count(),christmas_health_unique_&&inputs_.navigation_ready&&inputs_.perception_ready&&inputs_.ready.arm_feedback_ready&&inputs_.ready.arm_target_ready,arm_q_,selected);
     }
     else if(NavigationFresh(now))selected=navigation_gate_->Get(now);
    }
    const auto result=control_mode_=="full_navigation_mission"?supervisor_->NavigationCommand(selected,now):supervisor_->RemoteTestCommand(selected,now);
    if(result.success)last_deadman_=now;
   }
   reset=supervisor_->ConsumePolicyReset();ticket=supervisor_->BeginPolicy(now);infer=ticket.has_value();low=lowstate_.snapshot();
   armq=arm_q_;armdq=arm_dq_;target=arm_target_;cmd=supervisor_->command();
   if constexpr(compute_probe) {
    const bool fresh=lowstate_.Fresh(now)&&inputs_.ready.arm_feedback_ready&&inputs_.ready.arm_target_ready&&
     Age(now,inputs_.arm_stamp)>=0&&Age(now,inputs_.arm_stamp)<=supervisor_->profile().arm_timeout_s&&
     Age(now,inputs_.target_stamp)>=0&&Age(now,inputs_.target_stamp)<=supervisor_->profile().arm_timeout_s;
    if(fresh) {
     ticket=PolicyTicket{++probe_jobs_,0,now,inputs_.lowstate_stamp,inputs_.arm_stamp,inputs_.target_stamp};
     infer=true;reset=probe_reset_;probe_reset_=false;cmd={};
    }else probe_reset_=true;
   }
   if(infer&&motion_trace_&&motion_trace_->enabled()) {
    trace.emplace();trace->kind=compute_probe?3:1;trace->phase=int(supervisor_->phase());
    trace->graph_ms=Age(graph_observed,callback_started)*1000.;
    trace->callback_lock_wait_ms=Age(now,graph_observed)*1000.;
    trace_remote_stamp=inputs_.remote_stamp;
    trace->interval_s=last_trace_policy_==SafetyTime{}?0:Age(now,last_trace_policy_);last_trace_policy_=now;
    const auto& remote=lowstate_control_->status();trace->sticks={remote.ly,-remote.rx,-remote.lx};
    trace->requested=control_mode_=="full_navigation_mission"?navigation_gate_->Get(now):remote_rl_requested_;trace->command=cmd;trace->q=low.motor_q;trace->dq=low.motor_dq;trace->quat=low.quaternion_xyzw;
    for(int i=0;i<3;++i)trace->gyro[i]=low.gyro[i];
    trace->callback_lock_hold_ms=Age(SafetyClock::now(),now)*1000.;
   }
   // Serial/SDK remain exclusively in the RARS owner; leg node uses async ports.
   supervisor_->ConsumeArmHoldRequest();
  }
  if(infer) {
   try{
    // Thread-local: constructor guard does not carry into executor worker callbacks.
    // Cover reset/history/previous-action as well as module.forward to prevent graph retention.
    torch::InferenceMode inference;
    auto& a=core_.agent();core_.SetMeasuredLegs(low.motor_q,low.motor_dq);
    CopyPolicyInput(a.obs.base_quat,low.quaternion_xyzw);
    CopyPolicyInput(a.obs.ang_vel,low.gyro);
    CopyPolicyInput(a.obs.arm_pos,armq);CopyPolicyInput(a.obs.arm_vel,armdq);CopyPolicyInput(a.obs.arm_target,target);
    CopyPolicyInput(a.obs.command,std::array<float,3>{float(cmd[0]),float(cmd[1]),float(cmd[2])});
    if(reset){CopyPolicyInput(a.obs.command,std::array<float,3>{});a.ResetPolicyState();}
    PolicyStateTransaction policy_state(a);
    rusage usage_before{},usage_after{};
    const bool have_usage_before=getrusage(RUSAGE_THREAD,&usage_before)==0;
    const auto began=SafetyClock::now();const auto cpu_began=ThreadCpuNs();
    auto action=a.Act();const auto* action_data=PolicyOutputData(action);
    std::array<float,12> q;for(int i=0;i<12;++i)q[i]=action_data[io_motor_to_policy[i]];
    const auto cpu_ended=ThreadCpuNs();
    const auto ended=SafetyClock::now();const double elapsed=std::chrono::duration<double,std::milli>(ended-began).count();
    const bool have_usage=have_usage_before&&getrusage(RUSAGE_THREAD,&usage_after)==0;
    if(trace) {
     trace->prepare_ms=Age(began,ticket->started)*1000.;
     trace->compute_cpu_ms=cpu_began>=0&&cpu_ended>=cpu_began?(cpu_ended-cpu_began)/1.e6:-1;
     try{const auto* raw_action=PolicyOutputData(a.obs.action);for(int i=0;i<12;++i)trace->action[i]=raw_action[io_motor_to_policy[i]];}
     catch(...){trace.reset();motion_trace_->Stop();}
    }
    const auto result_wait_started=SafetyClock::now();
    ControlLock lock(mutex_,control_latency_.get(),__LINE__);const auto completed=SafetyClock::now();
    policy_compute_cpu_ms_=cpu_began>=0&&cpu_ended>=cpu_began?(cpu_ended-cpu_began)/1.e6:-1;
    policy_minor_faults_=have_usage?usage_after.ru_minflt-usage_before.ru_minflt:-1;
    policy_major_faults_=have_usage?usage_after.ru_majflt-usage_before.ru_majflt:-1;
    if(!supervisor_->fault_latched()) {
     policy_result_wait_s_=Age(completed,result_wait_started);
     policy_prepare_s_=Age(began,ticket->started);
    }
    bool accepted;
    if constexpr(compute_probe) {
     // Diagnostic only: no supervisor state changes or target delivery. The
     // same worker/observations/locks run; only timing validity is recorded.
     accepted=Age(completed,ticket->started)<=supervisor_->profile().policy_inference_timeout_s&&Age(completed,ticket->observation_stamp)<=supervisor_->profile().policy_observation_timeout_s&&
      Age(completed,ticket->arm_stamp)<=supervisor_->profile().arm_timeout_s&&
      Age(completed,ticket->target_stamp)<=supervisor_->profile().arm_timeout_s;
     if(!accepted)++probe_misses_;
     if(accepted)probe_result_stamp_=completed;
    }else accepted=supervisor_->PolicyResult(*ticket,q,elapsed,completed);
    last_policy_ms_=elapsed;
    if(accepted)policy_state.Commit();
    if(trace&&motion_trace_->enabled()) {
     trace->postprocess_ms=Age(result_wait_started,ended)*1000.;
     trace->result_lock_wait_ms=Age(completed,result_wait_started)*1000.;
     trace->stamp_ns=std::chrono::duration_cast<std::chrono::nanoseconds>(completed.time_since_epoch()).count();
     trace->accepted=accepted;trace->target=q;trace->compute_ms=elapsed;trace->packets=sent_;
     trace->job_age_s=Age(completed,ticket->started);trace->low_age_s=Age(completed,ticket->observation_stamp);
     trace->remote_age_s=Age(completed,trace_remote_stamp);trace->arm_age_s=Age(completed,ticket->arm_stamp);trace->target_age_s=Age(completed,ticket->target_stamp);
     trace->result_age_s=supervisor_->PolicyAgeSeconds(completed);
     if(compute_probe)trace->result_age_s=probe_result_stamp_==SafetyTime{}?-1:Age(completed,probe_result_stamp_);
     try{motion_trace_->Submit(*trace);}catch(...){motion_trace_->Stop();}
    }
    if(!accepted)RCLCPP_WARN(get_logger(),"Policy result rejected: compute_ms=%g cpu_ms=%g minor_faults=%ld major_faults=%ld job_age_s=%g observation_age_s=%g captured_arm_age_s=%g captured_target_age_s=%g state=%s fault=%s",elapsed,policy_compute_cpu_ms_,policy_minor_faults_,policy_major_faults_,Age(completed,ticket->started),Age(completed,ticket->observation_stamp),Age(completed,ticket->arm_stamp),Age(completed,ticket->target_stamp),R3StateName(supervisor_->state()),supervisor_->last_fault().c_str());
   }catch(const std::exception& e){ControlLock lock(mutex_,control_latency_.get(),__LINE__);if(compute_probe){++probe_exceptions_;probe_reset_=true;probe_error_=e.what();}else supervisor_->PolicyFailed(*ticket,std::string("policy_exception: ")+e.what(),SafetyClock::now());}
  }
  ControlLock lock(mutex_,control_latency_.get(),__LINE__);TraceState(SafetyClock::now());
 }
 /**
  * @brief Capture the current supervisor diagnostics for publication outside the control decision.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return Current `snapshot` value.
  */
 ControlDiagnostics CaptureStatus(SafetyTime now) {
  const auto stand_errors=StandErrors();const auto worst_stand=std::max_element(stand_errors.begin(),stand_errors.end());
  const auto remote_bounds=supervisor_->profile().RemoteBounds();
  auto blockers=supervisor_->Blockers(now);ControlDiagnostics snapshot;
  snapshot.Add("policy_rt_registered",policy_rt_&&policy_rt_->ready.load());
  snapshot.Add("policy_rt_ready",policy_rt_&&policy_rt_->Ready());
  const auto memory=memory_lock_.evidence();
  snapshot.Add("memory_lock_required",memory_lock_.required());
  snapshot.Add("memory_locked",memory_lock_.ready());
  snapshot.Add("memory_locked_kib",memory.locked_kib);
  snapshot.Add("memory_resident_kib",memory.resident_kib);
  snapshot.Add("memory_virtual_kib",memory.virtual_kib);
  snapshot.Add("memory_lock_limit_bytes",memory.limit_bytes);
  if(!memory_lock_.allows_control())blockers.push_back("memory_lock_not_ready");
  snapshot.Add("observed_ns",std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count());
  snapshot.Add("lowstate_receive_gap_max_ms",lowstate_timing_.ReceiveGapMaxMs());
  snapshot.Add("lowstate_age_at_io_max_ms",lowstate_timing_.IoAgeMaxMs());
  snapshot.Add("controller_session_id",controller_session_id_);
  snapshot.Add("state", SystemStateName(supervisor_->system_state()));
  snapshot.Add("phase", SystemPhaseName(supervisor_->phase()));
  snapshot.Add("legacy_state", R3StateName(supervisor_->state()));
  snapshot.Add("read_only", read_only_);
  snapshot.Add("output_enabled", supervisor_->output_enabled());
  snapshot.Add("custom_leg_output", (output_&&supervisor_->output_enabled()?"ON":"OFF"));
  snapshot.Add("lowcmd_lease_present", bool(lease_));
  snapshot.Add("output_stop_confirmed", supervisor_->output_stopped());
  snapshot.Add("passive_command_sent", (supervisor_->passive_packets_sent()>0));
  snapshot.Add("passive_packets_sent", supervisor_->passive_packets_sent());
  snapshot.Add("passive_packet_limit", supervisor_->profile().passive_packet_limit);
  snapshot.Add("control_mutex", "PTHREAD_PRIO_INHERIT");
  snapshot.Add("policy_execution",direct_policy_?"monotonic_thread":"ros_executor");
  snapshot.Add("control_latency_enabled",control_latency_&&control_latency_->enabled());
  snapshot.Add("transition_diagnostic_dropped",transitions_.dropped());
  snapshot.Add("control_latency_dropped",control_latency_?control_latency_->dropped():0);
  snapshot.Add("passive_timeout_s", supervisor_->profile().passive_timeout_s);
  snapshot.Add("passive_sequence_complete", supervisor_->passive_sequence_complete());
  snapshot.Add("last_commanded_leg_mode", supervisor_->last_commanded_leg_mode());
  snapshot.Add("motor_power_off_confirmed", false);
  snapshot.Add("lowcmd_publisher_present", bool(output_));
  snapshot.Add("sent_packets", sent_);
  snapshot.Add("sport_state", SportModeName(inputs_.sport));
  snapshot.Add("sport_age_s", Age(now,inputs_.sport_stamp));
  snapshot.Add("sport_monitor", (network_interface_.empty()?"external":"persistent_sdk_session"));
  snapshot.Add("sport_query_ok", sdk_last_ok_);
  snapshot.Add("sport_startup_only", supervisor_->profile().sport_startup_only);
  snapshot.Add("sport_startup_checked", supervisor_->sport_startup_checked());
  snapshot.Add("sport_release_verified", supervisor_->sport_release_verified());
  snapshot.Add("sport_runtime_monitoring", !supervisor_->profile().sport_startup_only);
  snapshot.Add("sport_status_requests", sdk_status_queries_);
  snapshot.Add("sport_release_requests", sdk_release_requests_);
  snapshot.Add("sport_rpc_ms", sdk_rpc_ms_);
  snapshot.Add("sport_query_failures", sdk_failures_);
  snapshot.Add("sport_query_inflight", sdk_worker_->busy());
  snapshot.Add("sport_query_age_s", (sdk_worker_->busy()?Age(now,sdk_started_):-1));
  snapshot.Add("sport_query_detail", sdk_detail_);
  snapshot.Add("lowstate_age_s", lowstate_.AgeMs(now)/1000);
  snapshot.Add("remote_age_s", lowstate_control_->status().remote_age_ms/1000);
  snapshot.Add("remote_mask", lowstate_control_->status().button_mask);
  snapshot.Add("remote_buttons", lowstate_control_->status().decoded_buttons);
  snapshot.Add("remote_event", int(last_event_));
  snapshot.Add("lowstate_transport", "latest_state_with_preserved_decisions");
  const auto rejection=lowstate_control_->rejection();
  snapshot.Add("lowstate_rejection", rejection?LowStateRejectionName(rejection->reason):"");
  snapshot.Add("lowstate_rejection_first_ns", rejection?rejection->first_time.time_since_epoch().count():0);
  snapshot.Add("arm_feedback_age_s", Age(now,inputs_.arm_stamp));
  snapshot.Add("control_mode", control_mode_);
  snapshot.Add("christmas_manual_armed",christmas_gate_.armed());
  snapshot.Add("motion_commands_enabled", motion_commands_enabled_);
  snapshot.Add("navigation_command_enabled", (inputs_.navigation_ready&&navigation_gate_->Enabled(now)));
  snapshot.Add("navigation_session_id", navigation_gate_->session());
  snapshot.Add("navigation_command_fresh", NavigationFresh(now));
  snapshot.Add("navigation_requested_command", std::array<double,3>{navigation_gate_->Get(now)[0],navigation_gate_->Get(now)[1],navigation_gate_->Get(now)[2]});
  snapshot.Add("stand_completion", "time");
  snapshot.Add("remote_rl_mode", remote_rl_mode_);
  snapshot.Add("remote_command_limits", remote_bounds);
  snapshot.Add("navigation_command_limits", supervisor_->profile().NavigationBounds());
  snapshot.Add("remote_rl_requested_command", remote_rl_requested_);
  snapshot.Add("motion_command", supervisor_->command());
  snapshot.Add("arm_target_age_s", Age(now,inputs_.target_stamp));
  snapshot.Add("arm_ready", (inputs_.arm_home_ready&&inputs_.ready.arm_feedback_ready&&inputs_.ready.arm_target_ready&&Age(now,inputs_.arm_stamp)<=supervisor_->profile().arm_timeout_s&&Age(now,inputs_.target_stamp)<=supervisor_->profile().arm_timeout_s));
  snapshot.Add("arm_home_ready", (inputs_.arm_home_ready&&Age(now,inputs_.arm_stamp)>=0&&Age(now,inputs_.arm_stamp)<=supervisor_->profile().arm_timeout_s&&Age(now,inputs_.target_stamp)>=0&&Age(now,inputs_.target_stamp)<=supervisor_->profile().arm_timeout_s));
  snapshot.Add("arm_control_ready", (inputs_.arm_control_ready&&Age(now,inputs_.arm_stamp)>=0&&Age(now,inputs_.arm_stamp)<=supervisor_->profile().arm_timeout_s&&Age(now,inputs_.target_stamp)>=0&&Age(now,inputs_.target_stamp)<=supervisor_->profile().arm_timeout_s));
  snapshot.Add("operation_profile", OperationProfileName(supervisor_->operation_profile()));
  snapshot.Add("command_source", CommandSourceName(supervisor_->capabilities().command_source));
  snapshot.Add("capabilities", supervisor_->capabilities());
  snapshot.Add("own_output_healthy", inputs_.own_output_healthy);
  snapshot.Add("navigation_ready", inputs_.navigation_ready);
  snapshot.Add("perception_ready", inputs_.perception_ready);
  snapshot.Add("perception_graph_fresh", graph_stamp_!=SafetyTime{}&&Age(now,graph_stamp_)>=0&&Age(now,graph_stamp_)<=supervisor_->profile().graph_timeout_s);
  snapshot.Add("perception_mission_age_s", Age(now,mission_readiness_stamp_));
  snapshot.Add("perception_mission_reported_ready", mission_perception_ready_);
  snapshot.Add("perception_cancel_service_ready", manipulation_cancel_available_);
  snapshot.Add("preoutput_readiness_waiting", supervisor_->preoutput_readiness_waiting());
  snapshot.Add("preoutput_readiness_wait_age_s", supervisor_->preoutput_readiness_wait_age_s(now));
  snapshot.Add("arm_emergency_validated", inputs_.arm_emergency_validated);
  snapshot.Add("stop_home_deadline_ns", supervisor_->stop_home_deadline_ns());
  snapshot.Add("stop_blocker", supervisor_->stop_blocker());
  snapshot.Add("arm_home_port", home_port_status_);
  snapshot.Add("arm_emergency_port", emergency_port_status_);
  snapshot.Add("arm_planned_disable_port", planned_disable_port_status_);
  snapshot.Add("failed_arm_stop", supervisor_->failed_arm_stop());
  snapshot.Add("pd_hold_confirmed", supervisor_->pd_hold_confirmed());
  snapshot.Add("navigation_cancel_port", nav_cancel_status_);
  snapshot.Add("manipulation_cancel_port", manipulation_cancel_status_);
  snapshot.Add("orchestration_generation", supervisor_->orchestration_generation());
  snapshot.Add("fixed_target_motor_q", supervisor_->fixed_target());
  snapshot.Add("lie_down_target_approved", supervisor_->LieDownTargetApproved());
  snapshot.Add("controlled_stop_lie_down_trial", supervisor_->profile().controlled_stop_lie_down_trial);
  snapshot.Add("lie_down_commissioning_active", (supervisor_->profile().controlled_stop_lie_down_trial&&!supervisor_->profile().lie_down_validated&&supervisor_->system_state()==SystemState::CONTROLLED_STOP&&!supervisor_->NeedsPolicy()));
  snapshot.Add("lie_down_dynamics_validated", supervisor_->profile().lie_down_validated);
  snapshot.Add("critical_control_fault", (supervisor_->fault_latched()&&supervisor_->last_fault()!="operator_emergency"));
  snapshot.Add("arm_error", arm_error_);
  snapshot.Add("measured_motor_q", inputs_.measured_q);
  snapshot.Add("stand_target_motor_q", supervisor_->profile().stand);
  snapshot.Add("stand_error_rad", stand_errors);
  snapshot.Add("stand_error_max_rad", *worst_stand);
  snapshot.Add("stand_error_motor_index", std::distance(stand_errors.begin(),worst_stand));
  snapshot.Add("remote_auto_sequence", automatic_sequence_);
  snapshot.Add("remote_sequence_active", supervisor_->remote_sequence_active());
  snapshot.Add("remote_sequence_message", sequence_message_);
  snapshot.Add("remote_sequence_blockers", supervisor_->RemoteSequenceBlockers(now));
  snapshot.Add("sdk_release_pending", sdk_release_pending_);
  snapshot.Add("lowcmd_discovery_waiting", lowcmd_wait_->active());
  snapshot.Add("lowcmd_discovery_wait_age_s", lowcmd_wait_->AgeSeconds(now));
  snapshot.Add("lowcmd_publisher_count", cached_publisher_count_);
  snapshot.Add("motion_diagnostics_active", (motion_trace_&&motion_trace_->enabled()));
  snapshot.Add("motion_diagnostics_dropped", (motion_trace_?motion_trace_->dropped():0));
  snapshot.Add("model_loaded", core_.loaded());
  snapshot.Add("policy_ms", last_policy_ms_);
  snapshot.Add("policy_compute_cpu_ms",policy_compute_cpu_ms_);
  snapshot.Add("policy_minor_faults",policy_minor_faults_);
  snapshot.Add("policy_major_faults",policy_major_faults_);
  snapshot.Add("policy_release_delay_s",policy_release_delay_s_);
  snapshot.Add("policy_input_wait_s",policy_input_wait_s_);
  snapshot.Add("policy_start_gap_s",policy_start_gap_s_);
  snapshot.Add("policy_result_wait_s",policy_result_wait_s_);
  snapshot.Add("policy_prepare_s",policy_prepare_s_);
  snapshot.Add("infrastructure_poll_s",infrastructure_poll_s_);
  snapshot.Add("infrastructure_age_s",Age(now,graph_stamp_));
  snapshot.Add("policy_result_age_s", supervisor_->PolicyAgeSeconds(now));
  snapshot.Add("policy_zero_handoff_pending", supervisor_->zero_policy_handoff_pending());
  snapshot.Add("policy_inference_age_s", supervisor_->PolicyInferenceAgeSeconds(now));
  snapshot.Add("policy_observation_age_s", supervisor_->PolicyObservationAgeSeconds(now));
  snapshot.Add("policy_observation_timeout_s", supervisor_->profile().policy_observation_timeout_s);
  snapshot.Add("policy_result_timeout_s", supervisor_->profile().policy_result_timeout_s);
  snapshot.Add("policy_inference_timeout_s", supervisor_->profile().policy_inference_timeout_s);
  snapshot.Add("zero_policy_handoff_timeout_s", supervisor_->profile().zero_policy_handoff_timeout_s);
  snapshot.Add("pd_handoff_lowstate_timeout_s", supervisor_->profile().pd_handoff_lowstate_timeout_s);
  snapshot.Add("mission_timeout_s", supervisor_->profile().mission_timeout_s);
  snapshot.Add("graph_timeout_s", supervisor_->profile().graph_timeout_s);
  snapshot.Add("policy_period_ms", supervisor_->profile().policy_period_ms);
  snapshot.Add("port_period_ms", supervisor_->profile().port_period_ms);
  snapshot.Add("status_period_ms", supervisor_->profile().status_period_ms);
  snapshot.Add("sdk_query_period_ms", supervisor_->profile().sdk_query_period_ms);
  snapshot.Add("sdk_query_timeout_ms", supervisor_->profile().sdk_query_timeout_ms);
  snapshot.Add("sdk_release_timeout_ms", supervisor_->profile().sdk_release_timeout_ms);
  snapshot.Add("trace_io_period_s", supervisor_->profile().trace_io_period_s);

  snapshot.Add("policy_inflight", supervisor_->policy_inflight());
  snapshot.Add("rejected_policy_results", supervisor_->rejected_policy_results());
  snapshot.Add("deadline_misses", supervisor_->deadline_misses());
  snapshot.Add("fault_latched", supervisor_->fault_latched());
  snapshot.Add("fault", supervisor_->last_fault());
  snapshot.Add("fault_phase", SystemPhaseName(supervisor_->fault_phase()));
  snapshot.Add("fault_blockers", supervisor_->fault_blockers());
  const auto ns=[](SafetyTime value){return std::chrono::duration_cast<std::chrono::nanoseconds>(value.time_since_epoch()).count();};
  snapshot.Add("fault_observed_ns", ns(supervisor_->fault_time()));
  snapshot.Add("fault_lowstate_source_ns", ns(supervisor_->fault_inputs().lowstate_stamp));
  snapshot.Add("fault_arm_source_ns", ns(supervisor_->fault_inputs().arm_stamp));
  snapshot.Add("fault_target_source_ns", ns(supervisor_->fault_inputs().target_stamp));
  snapshot.Add("phase_warnings", supervisor_->PhaseWarnings(now));
  snapshot.Add("blockers", std::move(blockers));
  if(compute_probe||(motion_trace_&&motion_trace_->enabled()))snapshot.Add("runtime_io_interval_max_ms",io_interval_max_ms_);
  if constexpr(compute_probe) {
   snapshot.Add("compute_probe",true);snapshot.Add("live_robot_inputs",live_shadow);snapshot.Add("probe_jobs",probe_jobs_);
   snapshot.Add("probe_misses",probe_misses_);snapshot.Add("probe_exceptions",probe_exceptions_);
   snapshot.Add("probe_error",probe_error_);
  }
  return snapshot;
 }
 /**
  * @brief Drain bounded transition diagnostics outside the control lock and report overflow.
  */
 void FlushTransitions() {
  auto emit=[this](const TransitionEvent& event){
   const auto text=event.data.Serialize();
   if(event.fault)RCLCPP_ERROR(get_logger(),"R3 transition %s",text.c_str());
   else RCLCPP_INFO(get_logger(),"R3 transition %s",text.c_str());
  };
  for(size_t i=0;i<TransitionEvents<>::capacity;++i){
   std::optional<TransitionEvent> event;
   {ControlLock lock(mutex_,control_latency_.get(),__LINE__);event=transitions_.Pop();}
   if(!event)break;
   emit(*event);
  }
  std::optional<TransitionEvent> overflow;size_t dropped;
  {ControlLock lock(mutex_,control_latency_.get(),__LINE__);overflow=transitions_.TakeOverflowFault();dropped=transitions_.dropped();}
  if(dropped!=reported_transition_drops_){
   RCLCPP_ERROR(get_logger(),"Transition diagnostic queue overflow: %zu events; latest fault retained",dropped);
   reported_transition_drops_=dropped;
  }
  if(overflow)emit(*overflow);
 }
 /**
  * @brief Publish the current status snapshot without refreshing underlying sensor receipt times.
  */
 void StatusTick() {
  try {
   FlushTransitions();
   ControlDiagnostics snapshot;
   {ControlLock lock(mutex_,control_latency_.get(),__LINE__);snapshot=CaptureStatus(SafetyClock::now());}
   std_msgs::msg::String status;status.data=snapshot.Serialize();status_->publish(status);
  }catch(const std::exception& e){RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),1000,"Status formatting failed: %s",e.what());}
 }

 ProcessMemoryLock memory_lock_;
 std::unique_ptr<PolicyRtRegistration> policy_rt_;
 std::unique_ptr<ControlLatency> control_latency_;
 PriorityMutex mutex_;RealControllerCore core_;LowStateReader lowstate_;
 std::unique_ptr<LatestLowStateChannel> lowstate_channel_;
 LowStateTiming lowstate_timing_;
 TransitionEvents<> transitions_;size_t reported_transition_drops_=0;
 std::optional<SystemPhase> traced_state_;std::string traced_fault_;bool traced_latched_=false;
 std::unique_ptr<R3Supervisor> supervisor_;std::unique_ptr<LatestLowStateControl> lowstate_control_;R3Inputs inputs_;
 std::shared_ptr<ModeSessionProcess> sdk_session_;
 std::unique_ptr<AsyncModeWorker> sdk_worker_;
 bool sdk_last_ok_=false;double sdk_rpc_ms_=-1;size_t sdk_failures_=0;SafetyTime sdk_started_{};
 std::unique_ptr<SportQuerySchedule> sdk_query_schedule_;size_t sdk_status_queries_=0,sdk_release_requests_=0;
 bool sdk_release_pending_=false,automatic_sequence_=true;std::string network_interface_,sdk_helper_,sdk_detail_,sequence_message_;
 std::unique_ptr<LowCmdDiscoveryWait> lowcmd_wait_;
 std::string controller_session_id_=std::to_string(std::chrono::duration_cast<std::chrono::nanoseconds>(SafetyClock::now().time_since_epoch()).count());
 bool read_only_=true,remote_rl_mode_=false,motion_commands_enabled_=false;std::string control_mode_;std::string output_lock_,arm_error_;
 std::array<double,3> remote_rl_requested_{};
 std::unique_ptr<MotionTrace> motion_trace_;
 SafetyTime last_trace_io_{},last_trace_row_{},last_trace_policy_{};
 double trace_io_min_=std::numeric_limits<double>::infinity(),trace_io_max_=0;
 SafetyTime last_io_tick_{},probe_result_stamp_{};double io_interval_max_ms_=0;
 size_t probe_jobs_=0,probe_misses_=0,probe_exceptions_=0;
 bool probe_reset_=true,probe_shared_executor_=false;std::string probe_error_;
 bool direct_policy_=true;int64_t policy_period_ns_=0;
 int worker_self_test_frames_=0,worker_self_test_done_=0;
 /**
  * @brief Receive trace state and value representation used by this component.
  */
 struct ReceiveTrace {uint32_t sequence;int64_t callback,receive,real,clock_end,dds_source,dds_receive,cpu,end,wait;};
 std::string receiver_trace_path_,io_trace_path_;
 std::vector<ReceiveTrace> receiver_trace_;std::vector<int64_t> io_trace_;
 size_t receiver_trace_dropped_=0,io_trace_dropped_=0;
 rclcpp::TimerBase::SharedPtr probe_stop_;
 std::unique_ptr<OutputLease> lease_;std::array<float,6> arm_q_{},arm_dq_{},arm_target_{};
 std::string navigation_readiness_topic_="/go2/mission/readiness";
 rclcpp::Subscription<go2_navigation_interfaces::msg::NavigationReadiness>::SharedPtr typed_readiness_sub_;
 rclcpp::Subscription<rars01_state_interfaces::msg::ArmFastState>::SharedPtr arm_fast_sub_;
 bool nav_input_unique_=false;
 std::unique_ptr<NavigationRequestGate> navigation_gate_;double last_policy_ms_=0,home_tolerance_=.15;size_t sent_=0;
 double policy_compute_cpu_ms_=-1;long policy_minor_faults_=-1,policy_major_faults_=-1;
 SafetyTime last_deadman_{};R3RemoteEvent last_event_=R3RemoteEvent::NONE;
 rclcpp::Publisher<unitree_go::msg::LowCmd>::SharedPtr output_;
 rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
 rclcpp::Subscription<unitree_go::msg::LowState>::SharedPtr low_sub_;
 rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sport_sub_,arm_sub_,mission_readiness_sub_;
 size_t cached_publisher_count_=0;SafetyTime graph_stamp_{};
 SafetyTime last_infrastructure_poll_{},last_policy_start_{};
 double policy_release_delay_s_=0,policy_input_wait_s_=0,policy_start_gap_s_=0;
 double policy_result_wait_s_=0,policy_prepare_s_=0,infrastructure_poll_s_=0;
 bool nav_cancel_available_=false,manipulation_cancel_available_=false;
 ChristmasManualGate christmas_gate_;bool christmas_health_unique_=false;
 rclcpp::Subscription<std_msgs::msg::String>::SharedPtr christmas_health_sub_;
 bool mission_perception_ready_=false;SafetyTime mission_readiness_stamp_{};std::string mission_session_;

 rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_;
 std::vector<rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr> services_;
 rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr arm_home_client_,arm_emergency_client_,arm_planned_disable_client_,nav_cancel_client_,manipulation_cancel_client_;
 bool planned_disable_pending_=false,planned_disable_inflight_=false;
 std::string planned_disable_port_status_="idle";
 bool home_pending_=false,emergency_pending_=false,nav_cancel_pending_=false,manipulation_cancel_pending_=false;
 std::string home_port_status_="idle",emergency_port_status_="idle",nav_cancel_status_="idle",manipulation_cancel_status_="idle";
 rclcpp::TimerBase::SharedPtr port_timer_;rclcpp::CallbackGroup::SharedPtr port_group_;
 rclcpp::TimerBase::SharedPtr io_timer_,policy_timer_,status_timer_;rclcpp::CallbackGroup::SharedPtr io_group_,policy_group_,status_group_,state_group_,lowstate_group_;
};
/**
 * @brief Initialize this executable and run the R3Node component with its configured interfaces.
 * @param[in] argc Number of command-line arguments, including the executable name.
 * @param argv Command-line argument vector; mode and configuration choices are parsed by this
 *   executable.
 * @return Process exit status: zero for normal completion, otherwise the implemented failure code.
 */
int main(int argc,char** argv){try{InitializePolicyProcess(argv);}catch(const std::exception& e){std::cerr<<"Startup failed closed: "<<e.what()<<'\n';return 1;}rclcpp::init(argc,argv);try{auto node=std::make_shared<R3Node>();
 std::function<void(int64_t,int64_t)> tick;
 if(node->DirectPolicy())tick=[&](int64_t expected,int64_t actual){node->PolicyCycle(expected,actual);};
 SpinControlExecutors(node,node->IoGroup(),node->PolicyGroup(),node->SharedProbeExecutor(),[&]{node->InitializePolicyWorker();},tick,node->PolicyPeriodNs(),node->LowStateGroup());}
 catch(const std::exception& e){RCLCPP_ERROR(rclcpp::get_logger("r3"),"Startup failed closed: %s",e.what());rclcpp::shutdown();return 1;}rclcpp::shutdown();}
