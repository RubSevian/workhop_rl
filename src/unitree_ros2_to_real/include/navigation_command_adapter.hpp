/**
 * @file navigation_command_adapter.hpp
 * @brief Navigation command adapter interfaces, state and value helpers.
 */
#pragma once

#include <array>
#include <chrono>
#include <mutex>

// Keeps navigation commands in physical units until Agent applies its normal
// command scaling.  This class deliberately has no ROS dependency so its
// safety behaviour can be tested without a running ROS graph.
/**
 * @brief Age-checked navigation velocity adapter with explicit activation and configured limits.
 */
class NavigationCommandAdapter {
public:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;

  /**
   * @brief Safe command state and value representation used by this component.
   */
  struct SafeCommand {
    std::array<float, 3> value{{0.0F, 0.0F, 0.0F}};  // vx [m/s], vy [m/s], wz [rad/s]
    bool navigation_active = false;
    bool has_valid_command = false;
    bool stale = true;
    double age_sec = 0.0;
  };

  NavigationCommandAdapter() = default;
  /**
   * @brief Construct NavigationCommandAdapter from the supplied dependencies and initial
   *   configuration.
   * @param[in] timeout_sec Timeout sec value in the representation given by `double timeout_sec`.
   * @param[in] limits Limits elements in the ordering required by the declared container type.
   */
  NavigationCommandAdapter(double timeout_sec, const std::array<float,3>& limits);
  /**
   * @brief Replace the configured limits.
   * @param[in] limits Limits elements in the ordering required by the declared container type.
   */
  void SetLimits(const std::array<float,3>& limits);

  /**
   * @brief Replace the configured timeout.
   * @param[in] timeout_sec Timeout sec value in the representation given by `double timeout_sec`.
   */
  void SetTimeout(double timeout_sec);
  /**
   * @brief Replace the configured navigation active.
   * @param[in] active Whether the supplied operation or ownership evidence is currently active.
   */
  void SetNavigationActive(bool active);

  // Returns false for a non-finite packet.  In that case neither the stored
  // command nor its receive timestamp changes.
  /**
   * @brief Returns false for a non-finite packet.
   *
   * @details Returns false for a non-finite packet.  In that case neither the stored command nor
   *   its receive timestamp changes.
   * @param[in] vx Vx value in the representation given by `float vx`.
   * @param[in] vy Vy value in the representation given by `float vy`.
   * @param[in] wz Wz value in the representation given by `float wz`.
   * @param[in] receive_time Receive time geometry in the coordinate system of the other supplied
   *   geometry values.
   * @return True when the documented check or admission condition holds; false otherwise.
   */
  bool Accept(float vx, float vy, float wz, TimePoint receive_time);
  /**
   * @brief Return a bounded movement command only while navigation permission and age checks pass.
   * @param[in] now Current control time; use the same monotonic clock domain as the retained
   *   timestamps.
   * @return Current `result` value.
   */
  SafeCommand GetSafeCommand(TimePoint now) const;

private:
  /**
   * @brief Restrict a scalar to the supplied inclusive lower and upper bounds.
   * @param[in] value Value value in the representation given by `float value`.
   * @param[in] lower Lower value in the representation given by `float lower`.
   * @param[in] upper Upper value in the representation given by `float upper`.
   * @return The result of `std::max(lower, std::min(upper, value))`.
   */
  static float Clamp(float value, float lower, float upper);

  mutable std::mutex mutex_;
  std::array<float, 3> raw_command_{{0.0F, 0.0F, 0.0F}};
  bool navigation_active_ = false;
  bool has_valid_command_ = false;
  TimePoint last_valid_receive_time_{};
  double timeout_sec_ = 0.;
  std::array<float,3> limits_{};
  bool timeout_configured_=false, limits_configured_=false;
};
