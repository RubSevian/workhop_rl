/**
 * @file operation_profile.cpp
 * @brief Operation profile component implementation and executable support.
 */
#include "operation_profile.hpp"
#include <array>
#include <stdexcept>
namespace sim2real {
namespace {constexpr std::array<const char*,5> names{"read_only","remote_rl","full_navigation_mission","christmas","map_navigation"};}
/**
 * @brief Return the stable profile label, rejecting an out-of-range profile enum.
 * @param[in] p P value in the representation given by `OperationProfile p`.
 * @return The result of `names[i]`.
 * @throws std::invalid_argument when its explicit validation or runtime guard fails.
 */
const char* OperationProfileName(OperationProfile p){auto i=static_cast<unsigned>(p);if(i>=names.size())throw std::invalid_argument("Invalid OperationProfile enum");return names[i];}
/**
 * @brief Parse operation profile.
 * @param[in] s S text used by this operation.
 * @return The `OperationProfile` result computed from the accepted input values.
 * @throws std::invalid_argument when its explicit validation or runtime guard fails.
 */
OperationProfile ParseOperationProfile(std::string_view s){
 if(s=="remote_rl")return OperationProfile::REMOTE_RL;
 if(s=="full_navigation_mission")return OperationProfile::FULL_NAVIGATION_MISSION;
 if(s=="christmas")return OperationProfile::CHRISTMAS;
 if(s=="map_navigation")return OperationProfile::MAP_NAVIGATION;
 throw std::invalid_argument("Expected remote_rl, full_navigation_mission, map_navigation or christmas: "+std::string(s));
}
/**
 * @brief Return the configured command-source label, rejecting unknown enum values.
 * @param[in] s S value in the representation given by `CommandSource s`.
 * @return The formatted or selected text value defined by this operation.
 * @throws std::invalid_argument when its explicit validation or runtime guard fails.
 */
const char* CommandSourceName(CommandSource s){switch(s){case CommandSource::NONE:return "NONE";case CommandSource::REMOTE:return "REMOTE";case CommandSource::NAVIGATION:return "NAVIGATION";}throw std::invalid_argument("Invalid command source");}
/**
 * @brief Derive the operations permitted by the selected control profile.
 * @param[in] p P value checked against `OperationProfile`.
 * @return Current `c` value.
 */
OperationCapabilities ResolveOperationCapabilities(OperationProfile p){OperationProfileName(p);OperationCapabilities c;
 if(p==OperationProfile::READ_ONLY)return c; // Passive inspection permission, never an operational profile.
 c.physical_leg_output=c.allow_sport_release=c.require_arm_home_for_takeover=true;
 c.allow_arm_home_lifecycle=c.allow_arm_emergency=c.allow_rl=c.allow_nonzero_velocity=true;
 c.takeover_limit=TakeoverLimit::RL;
 if(p==OperationProfile::REMOTE_RL){c.command_source=CommandSource::REMOTE;return c;}
 if(p==OperationProfile::CHRISTMAS){
  c.command_source=CommandSource::REMOTE;
  c.allow_arm_motion=c.require_perception_ready=c.require_navigation_ready=true;
  return c;
 }
 c.command_source=CommandSource::NAVIGATION;
 if(p==OperationProfile::MAP_NAVIGATION){
  c.allow_navigation_commands=c.require_navigation_ready=true;
  return c;
 }
 c.allow_navigation_commands=c.require_navigation_ready=c.allow_arm_motion=c.require_perception_ready=true;
 return c;
}
}
