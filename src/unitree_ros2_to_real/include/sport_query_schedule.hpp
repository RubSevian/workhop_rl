/**
 * @file sport_query_schedule.hpp
 * @brief Sport query schedule interfaces, state and value helpers.
 */
#pragma once
#include "safety_io.hpp"

namespace sim2real {
// Process-local STATUS plan; RELEASE confirmation is a separate pre-output
// operation. Failed startup STATUS never silently retries in startup-only mode.
/**
 * @brief Explicit cadence and in-flight bookkeeping for stock-controller status requests.
 */
class SportQuerySchedule {
 public:
 /**
  * @brief Construct SportQuerySchedule from the supplied dependencies and initial configuration.
  * @param[in] startup_only Whether Sport queries are restricted to startup. Initializes
  *   `startup_only_`.
  * @param[in] period_ms Query period in milliseconds retained by the schedule. Initializes
  *   `period_`.
  */
 SportQuerySchedule(bool startup_only,int period_ms):startup_only_(startup_only),period_(period_ms){}
 /**
  * @brief Check whether no request is busy and the startup/periodic query schedule permits
  *   submission.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @param[in] busy Whether busy is selected for this operation.
  * @return The result of `!busy&&(!submitted_||(!startup_only_&&now>=next_))`.
  */
 bool Due(SafetyTime now,bool busy) const {return !busy&&(!submitted_||(!startup_only_&&now>=next_));}
 /**
  * @brief Latch that the initial Sport query has been submitted.
  */
 void Submitted(){submitted_=true;}
 /**
  * @brief Schedule the next Sport query relative to this completion time.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  */
 void Completed(SafetyTime now){next_=now+period_;}
 private:
 bool startup_only_,submitted_=false;
 std::chrono::milliseconds period_;
 SafetyTime next_{};
};
}
