/**
 * @file system_readiness.hpp
 * @brief System readiness interfaces, state and value helpers.
 */
#pragma once
#include "operation_profile.hpp"
#include <string>
#include <vector>
namespace sim2real {
// Facts, not state: supplied by measured/status adapters; never grants ownership.
/**
 * @brief Profile-specific takeover and runtime prerequisite evaluation.
 */
struct SystemReadiness {
 bool arm_control_ready=false,arm_home_ready=false;
 bool navigation_ready=false,perception_ready=false,arm_emergency_validated=false;
 bool own_output_healthy=false;
 /**
  * @brief Collect prerequisites that prevent ownership takeover before enabling output.
  * @param[in] capabilities Capabilities exposing `require_arm_home_for_takeover`,
  *   `require_navigation_ready`, `require_perception_ready`, `require_emergency_arm_validation`.
  * @return Current `b` value.
  */
 std::vector<std::string> TakeoverBlockers(const OperationCapabilities& capabilities) const;
 /**
  * @brief Collect live conditions that require revoking an already running operation.
  * @return The formatted or selected text value defined by this operation.
  */
 std::vector<std::string> RuntimeBlockers() const;
};
} // namespace sim2real
