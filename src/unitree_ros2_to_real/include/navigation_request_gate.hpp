/**
 * @file navigation_request_gate.hpp
 * @brief Navigation request gate interfaces, state and value helpers.
 */
#pragma once
#include "safety_io.hpp"
#include <array>
#include <algorithm>
#include <cmath>
#include <string>
namespace sim2real {
// Input freshness/cancellation gate only; locomotion remains in R3Supervisor.
/**
 * @brief Navigation request identity, authority and freshness checks before command use.
 */
class NavigationRequestGate {
 public:
 /**
  * @brief Construct NavigationRequestGate from the supplied dependencies and initial configuration.
  * @param[in] bounds Per-axis velocity bounds retained for navigation command admission.
  *   Initializes `bounds_`.
  * @param[in] timeout Command freshness timeout retained by the navigation gate. Initializes
  *   `timeout_`.
  * @param[in] readiness_timeout Readiness freshness timeout retained by the navigation gate.
  *   Initializes `readiness_timeout_`.
  */
 NavigationRequestGate(std::array<double,3> bounds,double timeout=.25,double readiness_timeout=.5)
 :bounds_(bounds),timeout_(timeout),readiness_timeout_(readiness_timeout){}
 /**
  * @brief Update cached input evidence without granting authority from an old receipt.
  * @param[in] session Session identity used to bind requests and results to one owner episode.
  * @param[in] ready Whether ready is selected for this operation.
  * @param[in] enabled Whether the caller requests the feature or output path to be enabled.
  * @param[in] observed Observed value checked against `observed_`.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 bool Observe(const std::string& session,bool ready,bool enabled,SafetyTime observed,SafetyTime now) {
  // A delayed duplicate from the same owner neither revokes nor renews its
  // existing lease. Different owners and invalid new envelopes fail closed.
  if(seen_&&session==session_&&observed<=observed_)return false;
  if(session.empty()||session.size()>128||!Fresh(now,observed,readiness_timeout_)||
     (seen_&&session!=session_&&Fresh(now,observed_,readiness_timeout_))){Invalidate();return false;}
  if(session!=session_||!ready||!enabled||!ready_||!enabled_)valid_=false;
  session_=session;observed_=observed;ready_=ready;enabled_=enabled;seen_=true;return true;
 }
 /**
  * @brief Revoke the current cached evidence and preserve a diagnostic reason.
  */
 void Invalidate(){ready_=enabled_=valid_=false;}
 /**
  * @brief Evaluate the prerequisites required by this interface before accepting work.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The result of `seen_&&ready_&&Fresh(now,observed_,readiness_timeout_)`.
  */
 bool Ready(SafetyTime now) const {return seen_&&ready_&&Fresh(now,observed_,readiness_timeout_);}
 /**
  * @brief Require fresh identity/readiness admission and the retained navigation-enable flag.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The result of `Ready(now)&&enabled_`.
  */
 bool Enabled(SafetyTime now) const {return Ready(now)&&enabled_;}
 /**
  * @brief Validate a new request before replacing the current accepted command or episode.
  * @param[in] session Session identity used to bind requests and results to one owner episode.
  * @param[in] value Value elements in the ordering required by the declared container type.
  * @param[in] header_age Header age value checked against `timeout_`.
  * @param[in] observed Observed value checked against `observed_`.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return True when the documented check or admission condition holds; false otherwise.
  */
 bool Accept(const std::string& session,const std::array<double,3>& value,double header_age,SafetyTime observed,SafetyTime now) {
  valid_=false;
  if(session!=session_||observed!=observed_||!Enabled(now)||
     !std::isfinite(header_age)||header_age<0)return false;
  header_age+=std::chrono::duration<double>(now-observed).count();
  if(header_age>timeout_)return false;
  for(double v:value)if(!std::isfinite(v))return false;
  for(int i=0;i<3;++i)command_[i]=std::clamp(value[i],-bounds_[i],bounds_[i]);
  received_=now;header_age_=header_age;valid_=true;return true;
 }
 /**
  * @brief Require a valid enabled command whose combined header and receipt age remains within
  *   timeout.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The result of `valid_&&Enabled(now)&&age>=0&&age+header_age_<=timeout_`.
  */
 bool FreshCommand(SafetyTime now) const {
  const double age=std::chrono::duration<double>(now-received_).count();
  return valid_&&Enabled(now)&&age>=0&&age+header_age_<=timeout_;
 }
 /**
  * @brief Read the currently retained value through this interface without renewing its timestamp.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The computed values in the declared result-container order.
  */
 std::array<double,3> Get(SafetyTime now) const {return FreshCommand(now)?command_:std::array<double,3>{};}
 /**
  * @brief Read session from the current stored state.
  * @return Current `session_` value.
  */
 const std::string& session() const {return session_;}
 private:
 /**
  * @brief Check that the accepted measurement remains within its configured age limit.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @param[in] stamp Stamp value in the representation given by `SafetyTime stamp`.
  * @param[in] limit Limit value in the representation given by `double limit`.
  * @return The result of `age>=0&&age<=limit`.
  */
 static bool Fresh(SafetyTime now,SafetyTime stamp,double limit){double age=std::chrono::duration<double>(now-stamp).count();return age>=0&&age<=limit;}
 std::array<double,3> bounds_,command_{};double timeout_,readiness_timeout_,header_age_=0;
 bool seen_=false,ready_=false,enabled_=false,valid_=false;std::string session_;
 SafetyTime observed_{},received_{};
};
}
