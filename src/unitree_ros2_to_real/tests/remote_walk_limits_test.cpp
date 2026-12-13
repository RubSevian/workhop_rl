/**
 * @file remote_walk_limits_test.cpp
 * @brief Remote walk limits test assertion fixtures and regression contracts.
 */
#include "system_fsm_fixture.hpp"
#include <limits>
#include <iostream>
/**
 * @brief Run the assertions and fixtures for remote walk limits contracts.
 * @return Process exit status: zero for normal completion, otherwise the implemented failure code.
 */
int main(){auto p=system_fixture();p.remote_stick_bounds=std::array<double,3>{.5,.5,.5};
 RemoteStatus remote;remote.remote_valid=true;remote.ly=1;remote.rx=-1;remote.lx=-1;
 assert((RemoteStickCommand(remote,p)==std::array<double,3>{.5,.5,.5}));
 remote.ly=-2;remote.rx=2;remote.lx=2;assert((RemoteStickCommand(remote,p)==std::array<double,3>{-.5,-.5,-.5}));
 remote.ly=remote.rx=remote.lx=0;assert((RemoteStickCommand(remote,p)==std::array<double,3>{}));
 R3Supervisor f(p,OperationProfile::REMOTE_RL);enter_active(f);
 assert(f.RemoteTestCommand({.5,-.5,.5},time_at(6)).success);
 for(auto c:{std::array<double,3>{.501,0,0},{0,.501,0},{0,0,.501}})assert(!f.RemoteTestCommand(c,time_at(6)).success);
 assert(!f.NavigationCommand({.1,0,0},time_at(6)).success);
 assert(f.ControlledAbort(time_at(6)).success&&!f.RemoteTestCommand({.5,0,0},time_at(6)).success);
 R3Supervisor zero(p,OperationProfile::READ_ONLY);assert(!zero.RemoteTestCommand({.5,0,0},time_at(6)).success&&!zero.output_enabled());
 p.navigation_bounds=std::array<double,3>{.35,.35,.35};
 auto fact=system_facts(0);fact.navigation_ready=fact.perception_ready=true;R3Supervisor nav(p,OperationProfile::FULL_NAVIGATION_MISSION);nav.Observe(fact,time_at(0));
 assert(nav.Takeover(time_at(0)).success);nav.Observe(fact,time_at(0));assert(nav.EnableOutput(true,time_at(0)).success);nav.Tick(time_at(0));assert(nav.RequestStand(time_at(0)).success);
 fact=system_facts(6);fact.navigation_ready=fact.perception_ready=true;nav.Observe(fact,time_at(6));nav.Tick(time_at(6));assert(nav.RequestRl(time_at(6)).success);nav.ConsumePolicyReset();auto job=nav.BeginPolicy(time_at(6));assert(job&&nav.PolicyResult(*job,p.stand,2,time_at(6)));
 assert(nav.NavigationCommand({.35,.35,.35},time_at(6)).success);
 for(auto c:{std::array<double,3>{.351,0,0},{0,.351,0},{0,0,.351}})assert(!nav.NavigationCommand(c,time_at(6)).success);
 assert(nav.NavigationCommand({0,0,0},time_at(6)).success);
 for(auto bad_bounds:{std::array<double,3>{0.,.1,.1},{.35,-1.,.1},{.35,.1,INFINITY},{NAN,.1,.1}}){
  auto badp=p;badp.navigation_bounds=bad_bounds;try{R3Supervisor bad(badp);assert(false);}catch(const std::invalid_argument&){}
 }
 p.remote_stick_bounds=std::array<double,3>{1.,.5,.5};
 R3Supervisor offline(p,OperationProfile::REMOTE_RL);
 remote.ly=1;remote.rx=-1;remote.lx=-1;
 assert((RemoteStickCommand(remote,p)==std::array<double,3>{1.,.5,.5}));
 p.remote_stick_bounds=std::array<double,3>{1.2,.6,.7};
 R3Supervisor configured(p,OperationProfile::REMOTE_RL);enter_active(configured);
 assert(configured.RemoteTestCommand({1.2,.6,.7},time_at(6)).success);
 assert(!configured.RemoteTestCommand({1.21,0,0},time_at(6)).success);
 p.navigation_bounds=std::array<double,3>{.4,.4,.45};R3Supervisor nav_configured(p,OperationProfile::FULL_NAVIGATION_MISSION);
 auto absent=p;absent.remote_stick_bounds.reset();try{R3Supervisor missing(absent);assert(false);}catch(const std::invalid_argument&){}
 std::cout<<"PASS remote +/-0.5 sticks/clamp/deadband/profile/X gates; NAV +/-0.35/0.35/0.35; single configured source, no secondary speed ceiling\n";
}
