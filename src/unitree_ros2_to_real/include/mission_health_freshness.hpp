/**
 * @file mission_health_freshness.hpp
 * @brief Mission health freshness interfaces, state and value helpers.
 */
#pragma once
#include <cmath>
/**
 * @brief Return the first expired mission source required by the current phase.
 * @param[in] r3_age R3 age value in the representation given by `double r3_age`.
 * @param[in] nav_age Nav age value in the representation given by `double nav_age`.
 * @param[in] health_age Health age value in the representation given by `double health_age`.
 * @param[in] feedback_age Feedback age value in the representation given by `double feedback_age`.
 * @param[in] r3_ttl R3 ttl value in the representation given by `double r3_ttl`.
 * @param[in] health_ttl Health ttl value in the representation given by `double health_ttl`.
 * @param[in] feedback_ttl Feedback ttl value in the representation given by `double feedback_ttl`.
 * @param[in] nav_ttl Nav ttl value in the representation given by `double nav_ttl`.
 * @return The formatted or selected text value defined by this operation.
 */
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
/**
 * @brief Independent NAV lease; R3 and actuator feedback retain their strict budgets.
 * @param[in] r3_age R3 age value in the representation given by `double r3_age`.
 * @param[in] nav_age Nav age value in the representation given by `double nav_age`.
 * @param[in] health_age Health age value in the representation given by `double health_age`.
 * @param[in] feedback_age Feedback age value in the representation given by `double feedback_age`.
 * @param[in] source_ttl Source ttl value in the representation given by `double source_ttl`.
 * @param[in] health_ttl Health ttl value in the representation given by `double health_ttl`.
 * @param[in] feedback_ttl Feedback ttl value in the representation given by `double feedback_ttl`.
 * @param[in] nav_ttl Nav ttl value in the representation given by `double nav_ttl`.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
inline bool MissionSourcesFresh(double r3_age,double nav_age,double health_age,
                                double feedback_age,double source_ttl,double health_ttl,double feedback_ttl,
                                double nav_ttl = -1.){
 return MissionFreshnessFailure(r3_age,nav_age,health_age,feedback_age,
   source_ttl,health_ttl,feedback_ttl,nav_ttl < 0 ? source_ttl : nav_ttl)==nullptr;
}
