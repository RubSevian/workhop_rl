#pragma once
#include <cmath>
inline const char* MissionFreshnessFailure(double r3_age,double nav_age,double health_age,
                                          double feedback_age,double r3_ttl,double health_ttl,
                                          double feedback_ttl,double nav_ttl){
 const auto fresh=[](double age,double ttl){return std::isfinite(age)&&age>=0&&age<=ttl;};
 if(!fresh(r3_age,r3_ttl))return "R3_STATUS_STALE";
 if(!fresh(nav_age,nav_ttl))return "NAV_READINESS_STALE";
 if(!fresh(health_age,health_ttl))return "MISSION_HEALTH_STALE";
 if(!fresh(feedback_age,feedback_ttl))return "ARM_FEEDBACK_STALE";
 return nullptr;
}
// Independent NAV lease; R3 and actuator feedback retain their strict budgets.
inline bool MissionSourcesFresh(double r3_age,double nav_age,double health_age,
                                double feedback_age,double source_ttl,double health_ttl,double feedback_ttl,
                                double nav_ttl = -1.){
 return MissionFreshnessFailure(r3_age,nav_age,health_age,feedback_age,
   source_ttl,health_ttl,feedback_ttl,nav_ttl < 0 ? source_ttl : nav_ttl)==nullptr;
}
