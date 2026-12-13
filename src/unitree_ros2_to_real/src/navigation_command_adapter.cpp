/**
 * @file navigation_command_adapter.cpp
 * @brief Navigation command adapter component implementation and executable support.
 */
#include "navigation_command_adapter.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

/**
 * @brief Construct NavigationCommandAdapter from the supplied dependencies and initial
 *   configuration.
 * @param[in] timeout_sec Timeout sec value in the representation given by `double timeout_sec`.
 * @param[in] limits Limits elements in the ordering required by the declared container type.
 */
NavigationCommandAdapter::NavigationCommandAdapter(double timeout_sec, const std::array<float,3>& limits) {
  SetTimeout(timeout_sec);SetLimits(limits);
}

/**
 * @brief Replace the configured timeout.
 * @param[in] timeout_sec Timeout sec value in the representation given by `double timeout_sec`.
 * @throws std::invalid_argument when its explicit validation or runtime guard fails.
 */
void NavigationCommandAdapter::SetTimeout(double timeout_sec) {
  std::lock_guard<std::mutex> lock(mutex_);
  if(!std::isfinite(timeout_sec)||timeout_sec<=0)throw std::invalid_argument("Invalid configured command timeout");
  timeout_sec_=timeout_sec;timeout_configured_=true;
}

/**
 * @brief Replace the configured limits.
 * @param[in] limits Limits elements in the ordering required by the declared container type.
 * @throws std::invalid_argument when its explicit validation or runtime guard fails.
 */
void NavigationCommandAdapter::SetLimits(const std::array<float,3>& limits) {
 for(float v:limits)if(!std::isfinite(v)||v<=0)throw std::invalid_argument("Invalid configured navigation limits");
 std::lock_guard<std::mutex> lock(mutex_);limits_=limits;limits_configured_=true;
 has_valid_command_=false;raw_command_={};
}

/**
 * @brief Replace the configured navigation active.
 * @param[in] active Whether the supplied operation or ownership evidence is currently active.
 */
void NavigationCommandAdapter::SetNavigationActive(bool active) {
  std::lock_guard<std::mutex> lock(mutex_);
  navigation_active_ = active;
}

/**
 * @brief Validate a new request before replacing the current accepted command or episode.
 * @param[in] vx Vx value in the representation given by `float vx`.
 * @param[in] vy Vy value in the representation given by `float vy`.
 * @param[in] wz Wz value in the representation given by `float wz`.
 * @param[in] receive_time Receive time geometry in the coordinate system of the other supplied
 *   geometry values.
 * @return True when the documented check or admission condition holds; false otherwise.
 */
bool NavigationCommandAdapter::Accept(float vx, float vy, float wz, TimePoint receive_time) {
  if (!std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(wz)) return false;

  std::lock_guard<std::mutex> lock(mutex_);
  if(!timeout_configured_||!limits_configured_)return false;
  raw_command_ = {{Clamp(vx, -limits_[0], limits_[0]), Clamp(vy, -limits_[1], limits_[1]), Clamp(wz, -limits_[2], limits_[2])}};
  last_valid_receive_time_ = receive_time;
  has_valid_command_ = true;
  return true;
}

/**
 * @brief Return a bounded movement command only while navigation permission and age checks pass.
 * @param[in] now Current control time; use the same monotonic clock domain as the retained
 *   timestamps.
 * @return Current `result` value.
 */
NavigationCommandAdapter::SafeCommand NavigationCommandAdapter::GetSafeCommand(TimePoint now) const {
  std::lock_guard<std::mutex> lock(mutex_);
  SafeCommand result;
  result.navigation_active = navigation_active_;
  result.has_valid_command = has_valid_command_;
  if (has_valid_command_) {
    result.age_sec = std::max(0.0, std::chrono::duration<double>(now - last_valid_receive_time_).count());
  }
  result.stale = !has_valid_command_ || result.age_sec > timeout_sec_;
  if (result.navigation_active && !result.stale) result.value = raw_command_;
  return result;
}

/**
 * @brief Restrict a scalar to the supplied inclusive lower and upper bounds.
 * @param[in] value Value value in the representation given by `float value`.
 * @param[in] lower Lower value in the representation given by `float lower`.
 * @param[in] upper Upper value in the representation given by `float upper`.
 * @return The result of `std::max(lower, std::min(upper, value))`.
 */
float NavigationCommandAdapter::Clamp(float value, float lower, float upper) {
  return std::max(lower, std::min(upper, value));
}
