/**
 * @file operation_profile.hpp
 * @brief Operation profile interfaces, state and value helpers.
 */
#pragma once
#include <string_view>
namespace sim2real {
/**
 * @brief Operation profile states and diagnostic values.
 */
enum class OperationProfile { READ_ONLY, REMOTE_RL, FULL_NAVIGATION_MISSION, CHRISTMAS, MAP_NAVIGATION };
/**
 * @brief Command source states and diagnostic values.
 */
enum class CommandSource { NONE, REMOTE, NAVIGATION };
/**
 * @brief Takeover limit states and diagnostic values.
 */
enum class TakeoverLimit { NONE, HOLD_CURRENT, RL };
/**
 * @brief Operation capabilities state and value representation used by this component.
 */
struct OperationCapabilities {
 bool physical_leg_output=false,allow_sport_release=false,allow_rl=false,allow_nonzero_velocity=false;
 bool allow_arm_motion=false,allow_arm_home_lifecycle=false,allow_arm_emergency=false;
 bool require_arm_home_for_takeover=false,require_navigation_ready=false,allow_navigation_commands=false;
 bool require_emergency_arm_validation=false,require_perception_ready=false;
 CommandSource command_source=CommandSource::NONE;TakeoverLimit takeover_limit=TakeoverLimit::NONE;
};
/**
 * @brief Parse operation profile.
 * @param[in] name Name text used by this operation.
 * @return The `OperationProfile` result computed from the accepted input values.
 */
OperationProfile ParseOperationProfile(std::string_view name);
/**
 * @brief Return the stable profile label, rejecting an out-of-range profile enum.
 * @param[in] profile Profile value in the representation given by `OperationProfile profile`.
 * @return The result of `names[i]`.
 */
const char* OperationProfileName(OperationProfile profile);
/**
 * @brief Return the configured command-source label, rejecting unknown enum values.
 * @param[in] source Source value in the representation given by `CommandSource source`.
 * @return The formatted or selected text value defined by this operation.
 */
const char* CommandSourceName(CommandSource source);
/**
 * @brief Derive the operations permitted by the selected control profile.
 * @param[in] profile Profile exposing `c`.
 * @return Current `c` value.
 */
OperationCapabilities ResolveOperationCapabilities(OperationProfile profile);
} // namespace sim2real
