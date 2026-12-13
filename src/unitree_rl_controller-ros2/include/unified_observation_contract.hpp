/**
 * @file unified_observation_contract.hpp
 * @brief Unified observation contract interfaces, state and value helpers.
 */
#pragma once

#include <torch/torch.h>

#include <array>
#include <string>
#include <vector>

namespace go2_rars01 {

/**
 * @brief Dimensions state and value representation used by this component.
 */
struct Dimensions {
  static constexpr int BaseAngVel = 3;
  static constexpr int Gravity = 3;
  static constexpr int Command = 3;
  static constexpr int LegPos = 12;
  static constexpr int LegVel = 12;
  static constexpr int PreviousAction = 12;
  static constexpr int ArmPos = 6;
  static constexpr int ArmVel = 6;
  static constexpr int ArmTarget = 6;
  static constexpr int ActorFrame = 63;
  static constexpr int History = 5;
  static constexpr int ActorInput = ActorFrame * History;
  static constexpr int ActorOutput = 12;
};

// Policy order is deliberately independent from simulator joint indexing.
static const std::array<std::string, Dimensions::LegPos> kLegJointNames = {{
    "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
    "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
    "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
    "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint"}};

static const std::array<std::string, Dimensions::ArmPos> kArmJointNames = {{
    "joint1", "joint2", "joint3", "joint4", "joint5", "joint6"}};

/**
 * @brief Resolve a named leg joint into the configured policy order.
 * @param[in] joint_name Joint name text used by this operation.
 * @return The `int` result computed from the accepted input values.
 */
inline int LegPolicyIndex(const std::string& joint_name) {
  for (std::size_t index = 0; index < kLegJointNames.size(); ++index) {
    if (kLegJointNames[index] == joint_name) return static_cast<int>(index);
  }
  return -1;
}

/**
 * @brief Resolve a named arm joint into the configured unified-observation order.
 * @param[in] joint_name Joint name text used by this operation.
 * @return The `int` result computed from the accepted input values.
 */
inline int ArmPolicyIndex(const std::string& joint_name) {
  for (std::size_t index = 0; index < kArmJointNames.size(); ++index) {
    if (kArmJointNames[index] == joint_name) return static_cast<int>(index);
  }
  return -1;
}

/**
 * @brief Unified observation state state and value representation used by this component.
 */
struct UnifiedObservationState {
  torch::Tensor ang_vel;
  torch::Tensor command;
  torch::Tensor base_quat;  // ROS/MuJoCo convention: [x, y, z, w].
  torch::Tensor leg_pos;
  torch::Tensor leg_vel;
  torch::Tensor previous_action;
  torch::Tensor arm_pos;
  torch::Tensor arm_vel;
  torch::Tensor arm_target;
};

/**
 * @brief Unified observation scales state and value representation used by this component.
 */
struct UnifiedObservationScales {
  float ang_vel = 0.25F;
  float dof_pos = 1.0F;
  float dof_vel = 0.05F;
  std::array<float, Dimensions::Command> command = {{2.0F, 2.0F, 0.25F}};
  float clip_observations = 100.0F;
};

/**
 * @brief Shared Go2/RARS policy observation layout and scaling contract.
 */
class UnifiedObservationContract {
 public:
  /**
   * @brief Construct UnifiedObservationContract from the supplied dependencies and initial
   *   configuration.
   */
  UnifiedObservationContract();
  /**
   * @brief Construct UnifiedObservationContract from the supplied dependencies and initial
   *   configuration.
   * @param[in] default_leg_pos Default leg pos value in the representation given by `const
   *   torch::Tensor& default_leg_pos`.
   * @param[in] scales Scales value in the representation given by `const UnifiedObservationScales&
   *   scales`.
   */
  explicit UnifiedObservationContract(const torch::Tensor& default_leg_pos,
                                      const UnifiedObservationScales& scales = {});

  /**
   * @brief Validate and retain the policy default pose and observation scaling settings.
   * @param[in] default_leg_pos Default leg pos exposing `to`.
   * @param[in] scales Scales exposing `ang_vel`, `dof_pos`, `dof_vel`, `clip_observations`,
   *   `command`.
   */
  void Configure(const torch::Tensor& default_leg_pos,
                 const UnifiedObservationScales& scales = {});
  /**
   * @brief Build frame.
   * @param[in] state State snapshot consumed or populated by this operation; ownership is
   *   determined by the parameter qualifiers.
   * @return The `torch::Tensor` result computed from the accepted input values.
   */
  torch::Tensor BuildFrame(const UnifiedObservationState& state) const;
  /**
   * @brief Clear the current episode state so previous observations cannot complete a new episode.
   * @param[in] first_frame First frame exposing `to`.
   */
  void Reset(const torch::Tensor& first_frame);
  /**
   * @brief Append an observation frame to the bounded policy history.
   * @param[in] frame Frame exposing `to`.
   */
  void Insert(const torch::Tensor& frame);
  /**
   * @brief Read initialized from the current stored state.
   * @return Current `initialized_` value.
   */
  bool initialized() const;
  /**
   * @brief Read the retained observation-history tensor in policy input order.
   * @return The `torch::Tensor` result computed from the accepted input values.
   */
  torch::Tensor History() const;
  /**
   * @brief Reset from state.
   * @param[in] state State snapshot consumed or populated by this operation; ownership is
   *   determined by the parameter qualifiers.
   */
  void ResetFromState(const UnifiedObservationState& state);
  /**
   * @brief Append the current unified observation and return the resulting policy history.
   * @param[in] state State snapshot consumed or populated by this operation; ownership is
   *   determined by the parameter qualifiers.
   * @return The result of `History()`.
   */
  torch::Tensor InsertAndGetHistory(const UnifiedObservationState& state);

 private:
  /**
   * @brief Reject a tensor that does not match the required CPU vector shape and representation.
   * @param[in] value Value exposing `defined`, `dim`, `numel`, `data_ptr`.
   * @param[in] size Size value in the representation given by `int size`.
   * @param[in] name Name text used by this operation.
   */
  static void RequireVector(const torch::Tensor& value, int size, const char* name);
  /**
   * @brief Normalize an x,y,z,w quaternion and project the world gravity direction into body
   *   coordinates.
   * @param[in] quaternion Quaternion exposing `to`.
   * @return The `torch::Tensor` result computed from the accepted input values.
   */
  static torch::Tensor ProjectedGravity(const torch::Tensor& quaternion);
  /**
   * @brief Reject an observation frame that violates the configured policy frame contract.
   * @param[in] frame Frame value in the representation given by `const torch::Tensor& frame`.
   */
  void RequireFrame(const torch::Tensor& frame) const;

  torch::Tensor default_leg_pos_;
  UnifiedObservationScales scales_;
  // Fixed five-frame contract: checkpoint/rollback copies handles, with no
  // vector allocation for every policy transaction.
  std::array<torch::Tensor, Dimensions::History> frames_{};
  bool initialized_ = false;
};

}  // namespace go2_rars01
