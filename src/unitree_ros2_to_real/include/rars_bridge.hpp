/**
 * @file rars_bridge.hpp
 * @brief Rars bridge interfaces, state and value helpers.
 */
#pragma once
#include "safety_io.hpp"
#include "rars_arm.hpp"
#include <memory>
#include <deque>
#include <limits>
namespace sim2real {
/**
 * @brief Rars frame state and value representation used by this component.
 */
struct RarsFrame {
 rars_arm::JointState joints; // Already converted by SDK, never convert twice.
 rars_arm::CommunicationStatus communication;
 SafetyTime received{};
};
/**
 * @brief Accepted arm target state and value representation used by this component.
 */
struct AcceptedArmTarget {
 std::array<float,6> q{};
 SafetyTime accepted{};
 bool valid=false;
};
/**
 * @brief Rars transport state and value representation used by this component.
 */
class RarsTransport {
 public:
 virtual ~RarsTransport()=default;
 /**
  * @brief Read the current accepted data through this transport or snapshot interface.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The available value, or an empty optional when the required result is not available.
  */
 virtual std::optional<RarsFrame> Read(SafetyTime now)=0;
 // The serial owner records a target ONLY after its control path accepted it.
 /**
  * @brief The serial owner records a target ONLY after its control path accepted it.
  * @return The available value, or an empty optional when the required result is not available.
  */
 virtual std::optional<AcceptedArmTarget> LastAcceptedTarget() const=0;
 /**
  * @brief Borrow the transport-owned motor direction, zero-offset and mechanical configuration.
  * @return The `rars_arm::ArmConfiguration` result computed from the accepted input values.
  */
 virtual const rars_arm::ArmConfiguration& Configuration() const=0;
};
/**
 * @brief Mock rars transport state and value representation used by this component.
 */
class MockRarsTransport final : public RarsTransport {
 public:
 /**
  * @brief Construct MockRarsTransport from the supplied dependencies and initial configuration.
  * @param[in] config Arm configuration moved into the synthetic transport. Initializes `config_`.
  */
 explicit MockRarsTransport(rars_arm::ArmConfiguration config):config_(std::move(config)){}
 std::deque<RarsFrame> frames;
 std::optional<AcceptedArmTarget> target;
 /**
  * @brief Read the current accepted data through this transport or snapshot interface.
  * @return The available value, or an empty optional when the required result is not available.
  */
 std::optional<RarsFrame> Read(SafetyTime) override {
  if(frames.empty())return std::nullopt;
  auto f=frames.front();frames.pop_front();return f;
 }
 /**
  * @brief Read last accepted target from the current stored state.
  * @return Current `target` value.
  */
 std::optional<AcceptedArmTarget> LastAcceptedTarget() const override {return target;}
 /**
  * @brief Borrow the transport-owned motor direction, zero-offset and mechanical configuration.
  * @return Current `config_` value.
  */
 const rars_arm::ArmConfiguration& Configuration() const override {return config_;}
 private:
 rars_arm::ArmConfiguration config_;
};
// An externally owned, already configured SDK instance is borrowed read-only.
// This adapter cannot open, enable, zero, or command the serial device.
/**
 * @brief Process-scoped exclusive ownership of the selected arm serial device.
 */
class SerialOwnerLease;
/**
 * @brief Sdk rars read only transport state and value representation used by this component.
 */
class SdkRarsReadOnlyTransport final : public RarsTransport {
 public:
 /**
  * @brief Construct SdkRarsReadOnlyTransport from the supplied dependencies and initial
  *   configuration.
  * @param owner Owner value in the representation given by `rars_arm::RarsArm& owner`.
  * @param[in] lease Lease value in the representation given by `const SerialOwnerLease& lease`.
  */
 SdkRarsReadOnlyTransport(rars_arm::RarsArm& owner, const SerialOwnerLease& lease);
 /**
  * @brief Read the current accepted data through this transport or snapshot interface.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return The available value, or an empty optional when the required result is not available.
  */
 std::optional<RarsFrame> Read(SafetyTime now) override;
 /**
  * @brief Read last accepted target from the current stored state.
  * @return Current `accepted_` value.
  */
 std::optional<AcceptedArmTarget> LastAcceptedTarget() const override { return accepted_; }
 /**
  * @brief Read configuration from the current stored state.
  * @return The result of `owner_.configuration()`.
  */
 const rars_arm::ArmConfiguration& Configuration() const override { return owner_.configuration(); }
 // Called by the SAME serial owner, after successful acceptance, never by a
 // desired-target subscription. Rejected requests must not refresh this record.
 /**
  * @brief Called by the SAME serial owner, after successful acceptance, never by a desired-target
  *   subscription.
  *
  * @details Called by the SAME serial owner, after successful acceptance, never by a desired-target
  *   subscription. Rejected requests must not refresh this record.
  * @param[in] q Joint or motor position values in radians, in the order and coordinates declared by
  *   the interface.
  * @param[in] accepted Accepted value in the representation given by `SafetyTime accepted`.
  */
 void RecordAcceptedTarget(const std::array<float,6>& q,SafetyTime accepted);
 private:
 rars_arm::RarsArm& owner_;
 const SerialOwnerLease& lease_;
 std::optional<AcceptedArmTarget> accepted_;
};
/**
 * @brief Arm snapshot state and value representation used by this component.
 */
struct ArmSnapshot {
 /**
  * @brief Construct ArmSnapshot from the supplied dependencies and initial configuration.
  */
 ArmSnapshot() { q.fill(std::numeric_limits<float>::quiet_NaN()); dq.fill(std::numeric_limits<float>::quiet_NaN()); }
 std::array<float,6> q{},dq{};
 std::array<bool,6> valid{};
 SafetyTime received{};
 double feedback_age_ms=-1;
 bool feedback_ready=false,target_ready=false;
 bool per_joint_freshness_proven=false;
 bool zero_calibration_operator_verified=true;
 std::string zero_calibration_source="SDK_GUI_OPERATOR_SAVED";
 std::optional<AcceptedArmTarget> target;
 std::string rejection;
};
/**
 * @brief Rars bridge state and value representation used by this component.
 */
class RarsBridge {
 public:
 /**
  * @brief Construct RarsBridge from the supplied dependencies and initial configuration.
  * @param transport Transport interface retained by reference for bridge operations. Initializes
  *   `transport_`.
  * @param[in] feedback_timeout_s Time value in seconds used for feedback timeout.
  * @param[in] target_timeout_s Time value in seconds used for target timeout.
  */
 RarsBridge(RarsTransport& transport,double feedback_timeout_s=.25,double target_timeout_s=.25);
 /**
  * @brief Refresh arm measurements while retaining original feedback age and independent
  *   target/fault validation.
  * @param[in] now Current control time; use the same monotonic clock domain as the retained
  *   timestamps.
  * @return Current `snapshot_` value.
  */
 const ArmSnapshot& Poll(SafetyTime now);
 /**
  * @brief Copy the latest synchronized shadow-input evidence and report mutex acquisition time.
  * @return Current `snapshot_` value.
  */
 const ArmSnapshot& snapshot() const {return snapshot_;}
 /**
  * @brief Describe loaded SDK direction/offset calibration and the limits of its host-side
  *   verification.
  * @return The result of `s.str()`.
  */
 std::string CalibrationDiagnostic() const;
 private:
 RarsTransport& transport_;
 double feedback_timeout_s_,target_timeout_s_;
 std::optional<RarsFrame> frame_;
 ArmSnapshot snapshot_;
};
// Advisory flock per serial device. All SDK/GraspNet/helpers must share this
// lease; non-cooperating processes are outside this software guarantee.
// Acquiring the lease never opens the serial device.
/**
 * @brief Process-scoped exclusive ownership of the selected arm serial device.
 */
class SerialOwnerLease {
 public:
 /**
  * @brief Construct SerialOwnerLease from the supplied dependencies and initial configuration.
  * @param[in] lock_directory Lock directory text used by this operation.
  * @param[in] device Device text used by this operation.
  */
 SerialOwnerLease(const std::string& lock_directory,const std::string& device);
 /**
  * @brief Release the resources owned by this SerialOwnerLease instance.
  */
 ~SerialOwnerLease();
 SerialOwnerLease(const SerialOwnerLease&)=delete;
 SerialOwnerLease& operator=(const SerialOwnerLease&)=delete;
 /**
  * @brief Read acquired from the current stored state.
  * @return The result of `fd_>=0`.
  */
 bool acquired() const {return fd_>=0;}
 private:
 int fd_=-1;
};
} // namespace sim2real
