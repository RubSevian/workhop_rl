/**
 * @file mission_health_freshness_test.cpp
 * @brief Mission health freshness test assertion fixtures and regression contracts.
 */
#include "mission_health_freshness.hpp"
#include <cassert>
#include <limits>
#include <string>
/**
 * @brief Run the assertions and fixtures for mission health freshness contracts.
 * @return Process exit status: zero for normal completion, otherwise the implemented failure code.
 */
int main(){
 assert(!MissionFreshnessFailure(.02,.02,.5,.016,.25,.5,.1,.5));
 assert(std::string(MissionFreshnessFailure(.02,.02,.501,.016,.25,.5,.1,.5))=="MISSION_HEALTH_STALE");
 assert(std::string(MissionFreshnessFailure(.02,.501,.1,.016,.25,.5,.1,.5))=="NAV_READINESS_STALE");
 assert(std::string(MissionFreshnessFailure(.251,.02,.1,.016,.25,.5,.1,.5))=="R3_STATUS_STALE");
 assert(std::string(MissionFreshnessFailure(.02,.02,.1,.101,.25,.5,.1,.5))=="ARM_FEEDBACK_STALE");
 assert(MissionSourcesFresh(.5,.5,.5,.1,.5,.5,.1,.5));
 assert(!MissionSourcesFresh(.500001,.1,.1,.01,.5,.5,.1,.5));
 assert(!MissionSourcesFresh(.1,.1,.1,.100001,.5,.5,.1,.5));
 assert(MissionSourcesFresh(.051664,.256350,.026986,.011,.25,.5,.1,.5));
 assert(MissionSourcesFresh(.02,.5,.1,.01,.25,.5,.1,.5));
 assert(!MissionSourcesFresh(.02,.500001,.1,.01,.25,.5,.1,.5));
 assert(!MissionSourcesFresh(.251,.1,.1,.01,.25,.5,.1,.5));
 assert(!MissionSourcesFresh(.02,-.1,.1,.01,.25,.5,.1,.5));
 assert(!MissionSourcesFresh(.02,std::numeric_limits<double>::quiet_NaN(),.1,.01,.25,.5,.1,.5));
 // Replay the measured failure: only the Mission heartbeat was late.
 assert(!MissionSourcesFresh(.031247,.026371,.257844,.016,.25,.25,.1));
 assert(MissionSourcesFresh(.031247,.026371,.257844,.016,.25,.5,.1));
 assert(!MissionSourcesFresh(.251,.02,.1,.016,.25,.5,.1));
 assert(!MissionSourcesFresh(.02,.251,.1,.016,.25,.5,.1));
 assert(!MissionSourcesFresh(.02,.02,.501,.016,.25,.5,.1));
 assert(!MissionSourcesFresh(.02,.02,.1,.101,.25,.5,.1));
 assert(!MissionSourcesFresh(.02,.02,-1,.016,.25,.5,.1));
 assert(!MissionSourcesFresh(.02,.02,std::numeric_limits<double>::quiet_NaN(),.016,.25,.5,.1));
}
