/**
 * @file system_profile_gates_test.cpp
 * @brief System profile gates test assertion fixtures and regression contracts.
 */
#include "r3_commissioning.hpp"
#include <cassert>
using namespace sim2real;
/**
 * @brief Create a mechanically specified offline profile with explicit verified prerequisites.
 * @return Current `p` value.
 */
R3Profile fixture(){R3Profile p;p.remote_deadband=.01;p.remote_stick_bounds=std::array<double,3>{.2,.1,.1};p.navigation_bounds=std::array<double,3>{.2,.1,.1};p.kp.fill(40);p.kd.fill(1);p.rl_kp.fill(25);p.rl_kd.fill(1);p.emergency_kd=std::array<float,12>{};p.emergency_kd->fill(3);p.emergency_evidence="mock";p.gate0_verified=p.mapping_verified=p.robot_supported=p.remote_chords_verified=p.emergency_validated=p.policy_timing_reviewed=true;return p;}
/**
 * @brief Create ready arm and released-Sport fixture inputs for profile-admission checks.
 * @return Current `i` value.
 */
R3Inputs facts(){R3Inputs i;i.ready={true,true,true,true,true,true,true,true,false,true};i.arm_static_hold=i.arm_home_ready=i.arm_control_ready=true;i.sport=SportMode::RELEASED;return i;}
/**
 * @brief Run the assertions and fixtures for system profile gates contracts.
 * @return Process exit status: zero for normal completion, otherwise the implemented failure code.
 */
int main(){for(auto op:{OperationProfile::READ_ONLY,OperationProfile::REMOTE_RL,OperationProfile::FULL_NAVIGATION_MISSION}){
 auto p=fixture();R3Supervisor s(p,op);auto i=facts();s.Observe(i,{});auto a=s.StartRemoteSequence({});
 const auto c=s.capabilities();assert(a.success==(c.physical_leg_output&&!c.require_navigation_ready));
 s.Takeover({});s.Observe(i,{});auto output=s.EnableOutput(true,{});
 assert(output.success==(c.physical_leg_output&&!c.require_navigation_ready));
 if(c.physical_leg_output&&!output.success){i.navigation_ready=i.perception_ready=i.arm_emergency_validated=true;s.Observe(i,{});output=s.EnableOutput(true,{});assert(output.success);}
 if(output.success){s.Tick({});assert(s.RequestStand({}).success==c.allow_rl);}
 assert(!s.RequestRl({}).success); // no service skips stand/hold
 assert(!s.RemoteTestCommand({.1,0,0},{}).success);
 assert(!s.NavigationCommand({.1,0,0},{}).success);
 }
 // Even a correctly staged ACTIVE session cannot bypass source/zero capabilities.
 for(auto op:{OperationProfile::REMOTE_RL,OperationProfile::FULL_NAVIGATION_MISSION}){
  auto p=fixture();R3Supervisor active(p,op);auto i=facts();i.navigation_ready=i.perception_ready=i.arm_emergency_validated=true;
  active.Observe(i,{});assert(active.Takeover({}).success);active.Observe(i,{});assert(active.Dispatch(SystemEvent::ENABLE_OUTPUT,{}).success);
  active.Tick({});assert(active.Dispatch(SystemEvent::REQUEST_STAND,{}).success);
  const auto done=SafetyTime{}+std::chrono::seconds(8);i.sport_stamp=i.lowstate_stamp=i.remote_stamp=i.arm_stamp=i.target_stamp=done;active.Observe(i,done);active.Tick(done);
  assert(active.Dispatch(SystemEvent::REQUEST_RL,done).success&&active.ConsumePolicyReset());
  auto work=active.BeginPolicy(done);assert(work&&active.PolicyResult(*work,p.stand,2,done));
  assert(active.RemoteTestCommand({.1,0,0},done).success==(op==OperationProfile::REMOTE_RL));
  assert(active.NavigationCommand({.1,0,0},done).success==(op==OperationProfile::FULL_NAVIGATION_MISSION));
  if(op==OperationProfile::FULL_NAVIGATION_MISSION){
   i.navigation_ready=false;active.Observe(i,done);
   assert(active.NavigationCommand({.1,0,0},done).success);
   assert((active.command()==std::array<double,3>{}));
   assert(active.system_state()==SystemState::ACTIVE&&!active.fault_latched()&&active.NeedsPolicy());
  }
 }
 // Smooth NAV updates during inference keep the bounded snapshot valid.
 {
  auto p=fixture();R3Supervisor f(p,OperationProfile::FULL_NAVIGATION_MISSION);auto i=facts();i.navigation_ready=i.perception_ready=true;
  f.Observe(i,{});assert(f.Takeover({}).success);f.Observe(i,{});assert(f.EnableOutput(true,{}).success);
  f.Tick({});assert(f.RequestStand({}).success);
  const auto now=SafetyTime{}+std::chrono::seconds(8);
  i.sport_stamp=i.lowstate_stamp=i.remote_stamp=i.arm_stamp=i.target_stamp=now;f.Observe(i,now);f.Tick(now);
  assert(f.RequestRl(now).success&&f.ConsumePolicyReset());auto zero=f.BeginPolicy(now);assert(zero&&f.PolicyResult(*zero,p.stand,2,now));
  for(int step=0;step<8;++step){
   auto t=now+std::chrono::milliseconds(step*10);
   i.sport_stamp=i.lowstate_stamp=i.remote_stamp=i.arm_stamp=i.target_stamp=t;f.Observe(i,t);
   assert(f.NavigationCommand({.1+step*.001,0,0},t).success);
   auto job=f.BeginPolicy(t);assert(job);
   assert(f.NavigationCommand({.101+step*.001,0,0},t+std::chrono::milliseconds(2)).success);
   assert(f.PolicyResult(*job,p.stand,4,t+std::chrono::milliseconds(4)));
   assert(f.Tick(t+std::chrono::milliseconds(4))&&!f.fault_latched());
  }
 }
 // Localization loss after output capture cannot turn stand-up into emergency.
 {
  auto p=fixture();R3Supervisor f(p,OperationProfile::FULL_NAVIGATION_MISSION);auto i=facts();i.navigation_ready=i.perception_ready=true;
  f.Observe(i,{});assert(f.StartRemoteSequence({}).success);f.Observe(i,{});assert(f.EnableOutput(true,{}).success);f.Tick({});
  const auto now=SafetyTime{}+std::chrono::milliseconds(30);
  i.navigation_ready=false;i.sport_stamp=i.lowstate_stamp=i.remote_stamp=i.arm_stamp=i.target_stamp=now;
  f.Observe(i,now);assert(!f.fault_latched()&&f.output_enabled());
  assert(f.RemoteSequenceNext(now)==R3SequenceAction::NONE);
  const auto later=now+std::chrono::milliseconds(30);
  i.sport_stamp=i.lowstate_stamp=i.remote_stamp=i.arm_stamp=i.target_stamp=later;f.Observe(i,later);
  assert(f.RemoteSequenceNext(later)==R3SequenceAction::STAND);
  assert(f.RequestStand(later).success&&f.Tick(later)&&!f.fault_latched());
 }
 R3Supervisor nav(fixture(),OperationProfile::FULL_NAVIGATION_MISSION);auto i=facts();i.navigation_ready=i.perception_ready=true;nav.Observe(i,{});assert(nav.StartRemoteSequence({}).success);
}
