/**
 * @file rars_sdk_readonly.cpp
 * @brief Rars sdk readonly component implementation and executable support.
 */
#include "rars_bridge.hpp"
#include <cmath>
#include <stdexcept>
namespace sim2real {
/**
 * @brief Construct SdkRarsReadOnlyTransport from the supplied dependencies and initial
 *   configuration.
 * @param owner Owner value in the representation given by `rars_arm::RarsArm& owner`.
 * @param[in] lease Lease value in the representation given by `const SerialOwnerLease& lease`.
 * @throws std::invalid_argument when its explicit validation or runtime guard fails.
 */
SdkRarsReadOnlyTransport::SdkRarsReadOnlyTransport(rars_arm::RarsArm& owner,const SerialOwnerLease& lease)
 :owner_(owner),lease_(lease) {
 if(!lease_.acquired())throw std::invalid_argument("Serial owner must hold the shared device lease");
}
/**
 * @brief Read the current accepted data through this transport or snapshot interface.
 * @param[in] now Current control time; use the same monotonic clock domain as the retained
 *   timestamps.
 * @return The available value, or an empty optional when the required result is not available.
 */
std::optional<RarsFrame> SdkRarsReadOnlyTransport::Read(SafetyTime now) {
 if(!lease_.acquired())return std::nullopt;
 RarsFrame frame;
 if(!owner_.tryReadJointState(frame.joints))return std::nullopt;
 frame.communication=owner_.communicationStatus();frame.received=now;return frame;
}
/**
 * @brief Record accepted target.
 * @param[in] q Joint or motor position values in radians, in the order and coordinates declared by
 *   the interface.
 * @param[in] when When value in the representation given by `SafetyTime when`.
 * @throws std::invalid_argument when its explicit validation or runtime guard fails.
 */
void SdkRarsReadOnlyTransport::RecordAcceptedTarget(const std::array<float,6>& q,SafetyTime when) {
 for(float v:q)if(!std::isfinite(v))throw std::invalid_argument("Nonfinite accepted arm target");
 accepted_=AcceptedArmTarget{q,when,true};
}
} // namespace sim2real
