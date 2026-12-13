/**
 * @file system_readiness_test.cpp
 * @brief System readiness test assertion fixtures and regression contracts.
 */
#include "system_readiness.hpp"
#include <cassert>
#include <algorithm>
using namespace sim2real;
/**
 * @brief Run the assertions and fixtures for system readiness contracts.
 * @return Process exit status: zero for normal completion, otherwise the implemented failure code.
 */
int main(){
 SystemReadiness r;auto remote=ResolveOperationCapabilities(OperationProfile::REMOTE_RL);
 assert(r.TakeoverBlockers(remote).size()==2);r.arm_control_ready=true;
 assert(r.RuntimeBlockers().empty()&&r.TakeoverBlockers(remote).size()==1);
 r.arm_home_ready=true;assert(r.TakeoverBlockers(remote).empty());
 r.arm_home_ready=false;assert(r.RuntimeBlockers().empty()); // active manipulation is permitted
 r.arm_control_ready=false;assert(!r.RuntimeBlockers().empty());
 r.arm_control_ready=r.arm_home_ready=true;
 auto full=ResolveOperationCapabilities(OperationProfile::FULL_NAVIGATION_MISSION);
 assert(r.TakeoverBlockers(full)==(std::vector<std::string>{"navigation_not_ready","perception_not_ready"}));
 r.navigation_ready=r.perception_ready=true;
 assert(!r.arm_emergency_validated); // historical qualification is not admission
 assert(r.TakeoverBlockers(full).empty());
 auto nav=ResolveOperationCapabilities(OperationProfile::FULL_NAVIGATION_MISSION);r.navigation_ready=false;
 assert(r.TakeoverBlockers(nav)==std::vector<std::string>{"navigation_not_ready"});
}
