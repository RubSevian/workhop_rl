#include "operation_profile.hpp"
#include <array>
#include <stdexcept>
namespace sim2real {
namespace {constexpr std::array<const char*,3> names{"read_only","remote_rl","full_navigation_mission"};}
const char* OperationProfileName(OperationProfile p){auto i=static_cast<unsigned>(p);if(i>=names.size())throw std::invalid_argument("Invalid OperationProfile enum");return names[i];}
OperationProfile ParseOperationProfile(std::string_view s){
 if(s=="remote_rl")return OperationProfile::REMOTE_RL;
 if(s=="full_navigation_mission")return OperationProfile::FULL_NAVIGATION_MISSION;
 throw std::invalid_argument("Expected remote_rl or full_navigation_mission: "+std::string(s));
}
const char* CommandSourceName(CommandSource s){switch(s){case CommandSource::NONE:return "NONE";case CommandSource::REMOTE:return "REMOTE";case CommandSource::NAVIGATION:return "NAVIGATION";}throw std::invalid_argument("Invalid command source");}
OperationCapabilities ResolveOperationCapabilities(OperationProfile p){OperationProfileName(p);OperationCapabilities c;
 if(p==OperationProfile::READ_ONLY)return c; // Passive inspection permission, never an operational profile.
 c.physical_leg_output=c.allow_sport_release=c.require_arm_home_for_takeover=true;
 c.allow_arm_home_lifecycle=c.allow_arm_emergency=c.allow_rl=c.allow_nonzero_velocity=true;
 c.takeover_limit=TakeoverLimit::RL;
 if(p==OperationProfile::REMOTE_RL){c.command_source=CommandSource::REMOTE;return c;}
 c.command_source=CommandSource::NAVIGATION;
 c.allow_navigation_commands=c.require_navigation_ready=c.allow_arm_motion=c.require_perception_ready=true;
 return c;
}
}
