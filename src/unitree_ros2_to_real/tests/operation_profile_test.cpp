/**
 * @file operation_profile_test.cpp
 * @brief Operation profile test assertion fixtures and regression contracts.
 */
#include "operation_profile.hpp"
#include <cassert>
#include <iostream>
#include <stdexcept>
using namespace sim2real;
/**
 * @brief Run the assertions and fixtures for operation profile contracts.
 * @return Process exit status: zero for normal completion, otherwise the implemented failure code.
 */
int main(){
 for(auto p:{OperationProfile::REMOTE_RL,OperationProfile::FULL_NAVIGATION_MISSION}){
  assert(ParseOperationProfile(OperationProfileName(p))==p);const auto c=ResolveOperationCapabilities(p);
  assert(c.physical_leg_output&&c.allow_rl&&c.allow_nonzero_velocity);
  const bool full=p==OperationProfile::FULL_NAVIGATION_MISSION;
  assert(c.allow_arm_motion==full&&c.require_perception_ready==full&&c.require_navigation_ready==full);
  assert(c.command_source==(full?CommandSource::NAVIGATION:CommandSource::REMOTE));
 }
 const auto inspect=ResolveOperationCapabilities(OperationProfile::READ_ONLY);
 assert(!inspect.physical_leg_output&&!inspect.allow_nonzero_velocity&&!inspect.allow_arm_motion);
 for(auto s:{"","unknown","read_only","arm_test","leg_safety_test","rl_zero_test","nav_test","remote_test","full_mission"}){
  bool rejected=false;try{ParseOperationProfile(s);}catch(const std::invalid_argument&){rejected=true;}assert(rejected);
 }
 std::cout<<"PASS two operational profiles and passive inspection permissions; obsolete profiles rejected\n";
}
