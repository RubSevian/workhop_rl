/**
 * @file rl_agent.h
 * @brief Rl agent interfaces, state and value helpers.
 */
#include <torch/torch.h>
#include <torch/script.h>
#include <iostream>
#include <memory>
#include <map>
#include <filesystem>
#include "std_msgs/msg/string.hpp"
#include <yaml-cpp/yaml.h>
#include "observation_buffer.hpp"
#include "unified_observation_contract.hpp"
#include <algorithm> 

/**
 * @brief Observations state and value representation used by this component.
 */
struct Observations
{
    torch::Tensor ang_vel;
    torch::Tensor lin_vel;
    torch::Tensor command;
    torch::Tensor gravity_vec;
    torch::Tensor base_quat;
    torch::Tensor dof_pos;
    torch::Tensor dof_vel;
    torch::Tensor action;
    torch::Tensor sin;
    torch::Tensor cos;
    torch::Tensor height_map;
    torch::Tensor arm_pos;
    torch::Tensor arm_vel;
    torch::Tensor arm_target;
};

/**
 * @brief Model params state and value representation used by this component.
 */
struct ModelParams
{
    std::string model_name;
    std::string observation_layout = "legacy";
    float action_scale;
    float lin_vel_scale;
    int decimation;
    float frequency;
    float ang_vel_scale;
    float dof_pos_scale;
    float dof_vel_scale;
    float clip_obs;
    float clip_actions;
    std::vector<int> observations_history;
    std::string observations_history_priority;
    torch::Tensor rl_kp;     // [12] для моментов
    torch::Tensor rl_kd;     // [12] для моментов
    torch::Tensor torque_limits; // [12] пределы моментов
    torch::Tensor fixed_kp;  // [12] для начальной фазы
    torch::Tensor fixed_kd;  // [12] для начальной фазы
    torch::Tensor default_dof_pos;
    torch::Tensor command_scale;
    float cycle_time;
    std::vector<std::string> obs_model;
    std::vector<std::string> joint_names;
    std::vector<std::string> arm_joint_names;
};

/**
 * @brief Agent state and value representation used by this component.
 */
class Agent
{
    private:
        torch::Tensor output_dof_pos = torch::zeros({12});
        torch::Tensor output_dof_tau= torch::zeros({12}); // [12] для моментов
        torch::jit::script::Module module;
        /**
         * @brief Compute observation.
         * @return The `torch::Tensor` result computed from the accepted input values.
         */
        torch::Tensor ComputeObservation();
        /**
         * @brief Read compute go2 rars01 actor frame from the current stored state.
         * @return The result of `unified_observation_.BuildFrame(UnifiedState())`.
         */
        torch::Tensor ComputeGo2Rars01ActorFrame();
        /**
         * @brief Return the current state in the shared Go2/RARS observation representation.
         * @return The `go2_rars01::UnifiedObservationState` result computed from the accepted input
         *   values.
         */
        go2_rars01::UnifiedObservationState UnifiedState() const;
        /**
         * @brief Check whether the loaded policy uses the declared unified observation layout.
         * @return The result of `params.observation_layout == "go2_rars01_unified_v1"`.
         */
        bool UsesGo2Rars01UnifiedLayout() const;
        /**
         * @brief Initialize observations.
         */
        void InitObservations();
        /**
         * @brief Compute position.
         * @param actions Actions value in the representation given by `torch::Tensor &actions`.
         * @return The result of `actions_scaled + this->params.default_dof_pos`.
         */
        torch::Tensor ComputePosition(torch::Tensor &actions);
        /**
         * @brief Compute torque.
         * @param[in] actions_scaled Actions scaled value in the representation given by `const
         *   torch::Tensor &actions_scaled`.
         * @return Current `output_dof_tau` value.
         */
        torch::Tensor ComputeTorque(const torch::Tensor &actions_scaled);
        /**
         * @brief Evaluate the loaded policy with the currently prepared input tensor.
         * @return The `torch::Tensor` result computed from the accepted input values.
         */
        torch::Tensor Forward();
        /**
         * @brief Rotate the supplied vectors by the inverse of the supplied quaternion rotations.
         * @param[in] q Quaternion orientation in the ordering declared by its type.
         * @param[in] v V exposing `view`.
         * @return The result of `a - b + c`.
         */
        torch::Tensor QuatRotateInverse(torch::Tensor q, torch::Tensor v);
        // history state
        ObservationBuffer history_obs_buf;
        std::vector<int> obs_dims;      // dims каждого терма наблюдений (как в RL SDK)
        bool use_obs_history = false;
        bool history_initialized = false;
        go2_rars01::UnifiedObservationContract unified_observation_;
    public:
        ModelParams params;
        Observations obs;
        /**
         * @brief Construct Agent from the supplied dependencies and initial configuration.
         */
        Agent();
        /**
         * @brief Initialize rl.
         */
        void InitRL();
        // Reset only policy state; current robot and arm measurements are retained.
        /**
         * @brief Reset only policy state; current robot and arm measurements are retained.
         */
        void ResetPolicyState();
        /**
         * @brief Policy state state and value representation used by this component.
         */
        struct PolicyState {
            go2_rars01::UnifiedObservationContract history;
            torch::Tensor action;
        };
        /**
         * @brief Capture policy state.
         * @return The `PolicyState` result computed from the accepted input values.
         */
        PolicyState CapturePolicyState() const;
        /**
         * @brief Restore the saved recurrent or history state after the guarded policy transaction.
         * @param[in] state State snapshot consumed or populated by this operation; ownership is
         *   determined by the parameter qualifiers.
         */
        void RestorePolicyState(PolicyState state) noexcept;
        // Read-only diagnostic for lifecycle tests and runtime instrumentation.
        /**
         * @brief Read-only diagnostic for lifecycle tests and runtime instrumentation.
         * @return The result of `unified_observation_.History()`.
         */
        torch::Tensor UnifiedActorHistory() const;
        /**
         * @brief Load model.
         * @param[in] model_path Model path text used by this operation.
         * @return True when the documented check or admission condition holds; false otherwise.
         */
        bool Load_Model(const std::string &model_path);
        /**
         * @brief Build the current observation, run policy inference and map the accepted action.
         * @return Current `clamped_output` value.
         */
        torch::Tensor Act();
        /**
         * @brief Read yaml.
         * @param[in] robot_name Robot name text used by this operation.
         * @param[in] config_path Config path text used by this operation.
         */
        void ReadYaml(const std::string &robot_name,const std::string &config_path);
        /**
         * @brief Update phase.
         * @param[in] time Time value in the representation given by `float time`.
         */
        void UpdatePhase(float time);

};

// Worker-local transaction. Frames are immutable tensors, so the checkpoint
// retains only five tensor handles and the previous action (no tensor clones).
// Rejected/exceptional jobs cannot enter the next actor history.
/**
 * @brief Policy state transaction state and value representation used by this component.
 */
class PolicyStateTransaction {
 public:
    /**
     * @brief Construct PolicyStateTransaction from the supplied dependencies and initial
     *   configuration.
     * @param agent Agent whose policy state is retained by this transaction. Initializes
     *   `agent_`, `before_`.
     */
    explicit PolicyStateTransaction(Agent& agent)
        : agent_(agent), before_(agent.CapturePolicyState()) {}
    /**
     * @brief Release the resources owned by this PolicyStateTransaction instance.
     */
    ~PolicyStateTransaction() noexcept {
        if (!committed_) agent_.RestorePolicyState(std::move(before_));
    }
    PolicyStateTransaction(const PolicyStateTransaction&) = delete;
    PolicyStateTransaction& operator=(const PolicyStateTransaction&) = delete;
    /**
     * @brief Commit the current guarded policy-state transaction.
     */
    void Commit() noexcept { committed_ = true; }
 private:
    Agent& agent_;
    Agent::PolicyState before_;
    bool committed_ = false;
};
