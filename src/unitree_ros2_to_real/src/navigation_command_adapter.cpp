#include "navigation_command_adapter.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

NavigationCommandAdapter::NavigationCommandAdapter(double timeout_sec, const std::array<float,3>& limits) {
  SetTimeout(timeout_sec);SetLimits(limits);
}

void NavigationCommandAdapter::SetTimeout(double timeout_sec) {
  std::lock_guard<std::mutex> lock(mutex_);
  if(!std::isfinite(timeout_sec)||timeout_sec<=0)throw std::invalid_argument("Invalid configured command timeout");
  timeout_sec_=timeout_sec;timeout_configured_=true;
}

void NavigationCommandAdapter::SetLimits(const std::array<float,3>& limits) {
 for(float v:limits)if(!std::isfinite(v)||v<=0)throw std::invalid_argument("Invalid configured navigation limits");
 std::lock_guard<std::mutex> lock(mutex_);limits_=limits;limits_configured_=true;
 has_valid_command_=false;raw_command_={};
}

void NavigationCommandAdapter::SetNavigationActive(bool active) {
  std::lock_guard<std::mutex> lock(mutex_);
  navigation_active_ = active;
}

bool NavigationCommandAdapter::Accept(float vx, float vy, float wz, TimePoint receive_time) {
  if (!std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(wz)) return false;

  std::lock_guard<std::mutex> lock(mutex_);
  if(!timeout_configured_||!limits_configured_)return false;
  raw_command_ = {{Clamp(vx, -limits_[0], limits_[0]), Clamp(vy, -limits_[1], limits_[1]), Clamp(wz, -limits_[2], limits_[2])}};
  last_valid_receive_time_ = receive_time;
  has_valid_command_ = true;
  return true;
}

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

float NavigationCommandAdapter::Clamp(float value, float lower, float upper) {
  return std::max(lower, std::min(upper, value));
}
