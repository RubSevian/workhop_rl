/**
 * @file mujoco_sim.cpp
 * @brief Mujoco sim component implementation and executable support.
 */
/**
 * This example demonstrates how to use ROS2 to send low-level motor commands of unitree go2 robot
 **/
// Это комментарий, описывающий основную цель программы: продемонстрировать, как отправлять команды моторам Unitree Go2 с использованием ROS2.

#include "mujoco_sim.hpp"

#include <algorithm>
#include <cmath>
// Create a low_level_cmd_sender class for low state receive
// Это комментарий, указывающий на цель создания класса `low_level_cmd_sender`.

#define INFO_IMU 0   // Set 1 to info IMU states - Если установлено в 1, программа будет выводить информацию о состоянии IMU.
#define INFO_MOTOR 1 // Set 1 to info motor states - Если установлено в 1, программа будет выводить информацию о состоянии моторов.
#define HIGH_FREQ 1  // Set 1 to subscribe to low states with high frequencies (500Hz) - Не используется в коде.  Предположительно, указывает на необходимость подписки на сообщения с высокой частотой.
using std::placeholders::_1; //Для использования placeholders в лямбда-функциях (например, для std::bind)

/**
 * @brief Construct RobotController from the supplied dependencies and initial configuration.
 */
RobotController::RobotController():
    init_count(0),motiontime(0),runing_time(0.0),control_mode(MODE_IDEL),
    policy_dt(0.02),Go2_NUM_MOTOR(12),ROBOT_NAME("go2"),
    rl_inited_(false) ,
    net2joint_indexes({3, 4, 5, 0, 1, 2, 9, 10, 11, 6, 7, 8}) {
    std::fill(std::begin(qInit), std::end(qInit), 0.0f);
    std::fill(std::begin(qDes), std::end(qDes), 0.0f);
    }
/**
 * @brief Read get model name from the current stored state.
 * @return The result of `std::string(agent.params.model_name)`.
 */
std::string RobotController::get_model_name() const {
    return std::string(agent.params.model_name);
}
/**
 * @brief Read get robot name from the current stored state.
 * @return Current `ROBOT_NAME` value.
 */
std::string RobotController::get_robot_name() const {
    return ROBOT_NAME;
}

/**
 * @brief Replace the configured command.
 * @param[in] x X value in the representation given by `float x`.
 * @param[in] y Y value in the representation given by `float y`.
 * @param[in] z Z value in the representation given by `float z`.
 */
void RobotController::set_command(float x, float y, float z) {
    // Phase-3 manual command safety envelope; navigation is intentionally not
    // connected in this phase.
    x = std::max(-1.0f, std::min(1.0f, x));
    y = std::max(-0.5f, std::min(0.5f, y));
    z = std::max(-0.5f, std::min(0.5f, z));
    agent.obs.command = torch::tensor({x, y, z});
}

/**
 * @brief Replace the configured arm target.
 * @param[in] target Target value or geometry evaluated by this operation; frame and ordering follow
 *   the declared type.
 */
void RobotController::set_arm_target(const std::array<float, 6>& target) {
    for (size_t i = 0; i < target.size(); ++i) {
        agent.obs.arm_target.index({static_cast<int64_t>(i)}) = target[i];
    }
}

/**
 * @brief Initialize rl.
 * @param[in] config_path Config path text used by this operation.
 * @param[in] model_path Model path text used by this operation.
 * @throws std::runtime_error when its explicit validation or runtime guard fails.
 */
void RobotController::initializeRL(const std::string& config_path, const std::string& model_path) {
    try {
        if (!config_path.empty()) {
            agent.ReadYaml(ROBOT_NAME, config_path);
        }
        if (!model_path.empty()) {
            if (!agent.Load_Model(model_path)) {
                throw std::runtime_error("Failed to load model from " + model_path);
            }
        }
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        throw;
    }
}
/**
 * @brief Select the legacy simulation control mode and reset stand-up or policy history when
 *   required.
 * @param[in] m M value checked against `MODE_STANDUP`, `MODE_DAMPING`, `MODE_RL`.
 */
void RobotController::change_mode(ControlMode m)
{

    if (m == MODE_STANDUP) {
        standup_done = false;
        motiontime  = 0;
        control_mode = MODE_STANDUP;
        return;
    }


    if (m == MODE_DAMPING) {
        control_mode = MODE_DAMPING;
        return;
    }


    if (m == MODE_RL) {
        rl_history_needs_reset_ = true;
        control_mode = standup_done ? MODE_RL : MODE_DAMPING;
        return;
    }

    control_mode = MODE_IDEL;
}

/**
 * @brief Update the retained state from the supplied measurement.
 * @param[in] state State snapshot consumed or populated by this operation; ownership is determined
 *   by the parameter qualifiers.
 * @return Current `cmd` value.
 */
unitree_go::msg::LowCmd RobotController::update(const unitree_go::msg::LowState& state)
{
    unitree_go::msg::LowCmd cmd;

    initial_positions(state.motor_state);
    update_dof_state(state.motor_state);

    agent.obs.ang_vel.index({0}) = state.imu_state.gyroscope[0];
    agent.obs.ang_vel.index({1}) = state.imu_state.gyroscope[1];
    agent.obs.ang_vel.index({2}) = state.imu_state.gyroscope[2];

    agent.obs.base_quat.index({0}) = state.imu_state.quaternion[1];
    agent.obs.base_quat.index({1}) = state.imu_state.quaternion[2];
    agent.obs.base_quat.index({2}) = state.imu_state.quaternion[3];
    agent.obs.base_quat.index({3}) = state.imu_state.quaternion[0];

    if (!rl_inited_) {
        agent.InitRL();
        // если у тебя есть reset history buf и т.п. — оставь как было
        rl_inited_ = true;
    }

    // Safety: do not enter RL before the manual stand-up is complete.
    if (control_mode == MODE_RL && !standup_done) {
        control_mode = MODE_DAMPING;
    }

    // The policy was trained with a chronological history (oldest -> newest).
    // Refill it from the standing state when switching from the manual stand-up
    // controller, instead of mixing it with samples from the initial pose.
    if (control_mode == MODE_RL && rl_history_needs_reset_) {
        agent.InitRL();
        rl_history_needs_reset_ = false;
    }

    // -------- MODE_IDEL --------
    if (control_mode == MODE_IDEL) {
        for (int i = 0; i < Go2_NUM_MOTOR; i++) {
            cmd.motor_cmd[i].mode = 0x01;
            cmd.motor_cmd[i].q   = state.motor_state[i].q;
            cmd.motor_cmd[i].dq  = 0.0f;
            cmd.motor_cmd[i].kp  = 0.0f;
            cmd.motor_cmd[i].kd  = 0.0f;
            cmd.motor_cmd[i].tau = 0.0f;
        }
        return cmd;
    }

    // -------- MODE_STANDUP --------
    if (control_mode == MODE_STANDUP) {
    float rate = motiontime / 300.0f;

    for (int i = 0; i < Go2_NUM_MOTOR; i++) {
        qDes[i] = jointLinearInterpolation(qInit[i],agent.params.default_dof_pos.index({i}).item<float>(),rate);
        cmd.motor_cmd[i].mode = 0x01;
        cmd.motor_cmd[i].q   = qDes[i];
        cmd.motor_cmd[i].dq  = 0.0f;
        cmd.motor_cmd[i].kp  = agent.params.fixed_kp.index({i}).item<float>();
        cmd.motor_cmd[i].kd  = agent.params.fixed_kd.index({i}).item<float>();
        cmd.motor_cmd[i].tau = 0.0f;
    }

    if (motiontime >= 500) {
            standup_done = true;
            control_mode = MODE_STANDUP;   // после подъёма удерживаем позу
        }

        motiontime++;
        runing_time += policy_dt;
        return cmd;
    }

    // -------- MODE_DAMPING --------
    if (control_mode == MODE_DAMPING) {
        for (int i = 0; i < Go2_NUM_MOTOR; i++) {
            cmd.motor_cmd[i].mode = 0x01;

            // ВАЖНО: в damping лучше держать текущие углы, а не default pose,
            // иначе при каждом входе в damping будет резкий рывок в дефолт.
            cmd.motor_cmd[i].q   = agent.params.default_dof_pos.index({i}).item<float>();

            cmd.motor_cmd[i].dq  = 0.0f;
            cmd.motor_cmd[i].kp  = 30.0f;
            cmd.motor_cmd[i].kd  = 1.0f;
            cmd.motor_cmd[i].tau = 0.0f;
        }

        runing_time += policy_dt;
        return cmd;
    }

    // -------- MODERL --------
    // сюда мы попадём только если standupdone == true (или safety переведёт в damping выше)
    agent.UpdatePhase(runing_time);
    torch::Tensor actions = agent.Act();

    for (int i = 0; i < Go2_NUM_MOTOR; i++) {
    cmd.motor_cmd[i].mode = 0x01;
    cmd.motor_cmd[i].q   = actions.index({net2joint_indexes[i]}).item<float>();
    cmd.motor_cmd[i].dq  = 0.0f;
    cmd.motor_cmd[i].kp  = agent.params.rl_kp.index({i}).item<float>();
    cmd.motor_cmd[i].kd  = agent.params.rl_kd.index({i}).item<float>();
    cmd.motor_cmd[i].tau = 0.0f;
    }

    runing_time += policy_dt;
    return cmd;
}

// unitree_go::msg::LowCmd RobotController::update(const unitree_go::msg::LowState& state) {
//     unitree_go::msg::LowCmd cmd;
//     initial_positions(state.motor_state);
//     update_dof_state(state.motor_state);

    
//     agent.obs.ang_vel.index({0}) = state.imu_state.gyroscope[0];
//     agent.obs.ang_vel.index({1}) = state.imu_state.gyroscope[1];
//     agent.obs.ang_vel.index({2}) = state.imu_state.gyroscope[2];
//     agent.obs.base_quat.index({0}) = state.imu_state.quaternion[1];
//     agent.obs.base_quat.index({1}) = state.imu_state.quaternion[2];
//     agent.obs.base_quat.index({2}) = state.imu_state.quaternion[3];
//     agent.obs.base_quat.index({3}) = state.imu_state.quaternion[0];
    

//     if (!rl_inited_) {
//         agent.InitRL();      // создаст history_obs_buf и заполнит reset(...) текущим obs [file:22]
//         rl_inited_ = true;
//     }


//     if (control_mode == MODE_IDEL) {
//         for (int i=0;i<Go2_NUM_MOTOR;i++){
//             cmd.motor_cmd[i].mode = 0x01;
//             cmd.motor_cmd[i].q   = state.motor_state[i].q;
//             cmd.motor_cmd[i].dq  = 0.0f;
//             cmd.motor_cmd[i].kp  = 0.0f;
//             cmd.motor_cmd[i].kd  = 0.0f;
//             cmd.motor_cmd[i].tau = 0.0f;
//         }
//         return cmd;
//     }

//     if (control_mode == MODE_STANDUP) {
//         float rate = motiontime / 300.0f;
//         for (int i=0;i<Go2_NUM_MOTOR;i++){
//             qDes[i] = jointLinearInterpolation(qInit[i], agent.params.default_dof_pos.index({i}).item<float>(), rate);
//             cmd.motor_cmd[i].q = qDes[i];
//             cmd.motor_cmd[i].dq = 0;
//             cmd.motor_cmd[i].kp = agent.params.fixed_kp.index({i}).item<float>();
//             cmd.motor_cmd[i].kd = agent.params.fixed_kd.index({i}).item<float>();
//             cmd.motor_cmd[i].tau = 0;
//         }
//         if (motiontime >= 500) {
//             standup_done = true;
//         }
//         motiontime++;
//         runing_time += dt;
//         return cmd;
//     }

//     if (control_mode == MODE_DAMPING) { 
//         for (int i = 0; i < Go2_NUM_MOTOR; i++) {
//             cmd.motor_cmd[i].mode = 0x01;
//             cmd.motor_cmd[i].q   = agent.params.default_dof_pos.index({i}).item<float>();   // держим текущую позу
//             cmd.motor_cmd[i].dq  = 0.0f;
//             cmd.motor_cmd[i].kp  = 40.0f;  // подстрой
//             cmd.motor_cmd[i].kd  = 1.0f;
//             cmd.motor_cmd[i].tau = 0.0f;
//         }
//         return cmd; 
//     }

//     if (control_mode == MODE_RL) {
//         // stand_done_ тут уже true по правилам выше
//         agent.UpdatePhase(runing_time);
//         torch::Tensor actions = agent.Act();
//         for (int i = 0; i < Go2_NUM_MOTOR; i++) {
//             cmd.motor_cmd[i].q = actions.index({net2joint_indexes[i]}).item<float>();
//             cmd.motor_cmd[i].dq = 0;
//             cmd.motor_cmd[i].kp = agent.params.rl_kp.index({i}).item<float>();
//             cmd.motor_cmd[i].kd = agent.params.rl_kd.index({i}).item<float>();
//             cmd.motor_cmd[i].tau = 0;
//         }
//         if (motiontime % 100 == 0) {
//             // std::stringstream ss;
//             // ss << "Actions: ";
//             // for (int i = 0; i < Go2_NUM_MOTOR; i++) {
//             //     ss << actions.index({net2joint_indexes[i]}).item<float>() << " ";
//             // }
//             // std::cout << ss.str() << std::endl;
//         }
//         return cmd;
//     }

//     motiontime++;
//     runing_time += dt;
//     return cmd;
// }   


/**
 * @brief Read get num motors from the current stored state.
 * @return Current `Go2_NUM_MOTOR` value.
 */
int RobotController::get_num_motors() const {
    return Go2_NUM_MOTOR;
}

/**
 * @brief Capture measured legacy simulation leg positions during the first ten initialization
 *   samples.
 * @param[in] motor_state Motor state elements in the ordering required by the declared container
 *   type.
 */
void RobotController::initial_positions(const std::array<unitree_go::msg::MotorState, 20>& motor_state) {
    if (init_count < 10) {
        for (int i = 0; i < Go2_NUM_MOTOR; i++) {
            qInit[i] = motor_state[i].q;
        }
        init_count++;
    }
}
/**
 * @brief Update dof state.
 * @param[in] motor_state Motor state elements in the ordering required by the declared container
 *   type.
 */
void RobotController::update_dof_state(const std::array<unitree_go::msg::MotorState, 20>& motor_state) {
    for (int i = 0; i < Go2_NUM_MOTOR; i++) {
        agent.obs.dof_pos.index({net2joint_indexes[i]}) = motor_state[i].q;
        agent.obs.dof_vel.index({net2joint_indexes[i]}) = motor_state[i].dq;
    }
    // Slots 12..17 are measured RARS01 joints. The target is set separately
    // from the active arm command before each policy update.
    for (int i = 0; i < 6; ++i) {
        agent.obs.arm_pos.index({i}) = motor_state[12 + i].q;
        agent.obs.arm_vel.index({i}) = motor_state[12 + i].dq;
    }
}
/**
 * @brief Interpolate joint position with the blend fraction clamped to [0, 1].
 * @param[in] initPos Init pos value in the representation given by `float initPos`.
 * @param[in] targetPos Target pos value in the representation given by `float targetPos`.
 * @param[in] rate Rate value in the representation given by `float rate`.
 * @return The result of `initPos * (1 - rate) + targetPos * rate`.
 */
float RobotController::jointLinearInterpolation(float initPos, float targetPos, float rate) {
    rate = std::min(std::max(rate, 0.0f), 1.0f);
    return initPos * (1 - rate) + targetPos * rate;
}
/**
 * @brief Replace the configured heightmap.
 * @param[in] hm Hm elements in the ordering required by the declared container type.
 */
void RobotController::set_heightmap(const std::array<float, 17*11>& hm)
{
  // <<<<<< ЭТО МЕСТО, ГДЕ МЫ ЗАПОЛНЯЕМ ТЕНЗОР ДЛЯ ПОЛИТИКИ
  // clone() чтобы тензор владел памятью, а не ссылался на буфер heightmap_
  agent.obs.height_map = torch::from_blob((void*)hm.data(), {17 * 11}, torch::kFloat32).clone();
}

// InterfaceRos implementation
/**
 * @brief InterfaceRos implementation.
 * @throws std::runtime_error when its explicit validation or runtime guard fails.
 */
InterfaceRos::InterfaceRos() : Node("low_level_cmd_sender"), command_adapter_() {
    const std::string arm_config_path = declare_parameter<std::string>(
        "rars01_arm_sim_config",
        std::string(CONFIG_BASE_DIR) + "/../unitree_mujoco/simulate/rars01_arm_sim.yaml");
    arm_sim_gains_ = rars01_sim::LoadArmGains(arm_config_path);
    RCLCPP_INFO(get_logger(), "RARS01 arm sim gains loaded from %s", arm_config_path.c_str());
    cmd_puber = create_publisher<unitree_go::msg::LowCmd>("lowcmd", 10);
    low_cmd_pub = create_publisher<unitree_go::msg::LowCmd>("go2/low_cmd", 10);
    imu_pub = create_publisher<sensor_msgs::msg::Imu>("go2/imu", 10);
    motor_state_pub = create_publisher<sensor_msgs::msg::JointState>("go2/motor_state", 10);
    state_sub = create_subscription<unitree_go::msg::LowState>(
        "lowstate", 10, std::bind(&InterfaceRos::LowStateHandler, this, std::placeholders::_1));
    physics_dt_sub = create_subscription<std_msgs::msg::Float64>(
        "/mujoco/physics_dt", rclcpp::QoS(1).transient_local(),
        std::bind(&InterfaceRos::PhysicsDtHandler, this, std::placeholders::_1));
    // subscribe to heightmap image from real robot node
    heightmap_sub = create_subscription<sensor_msgs::msg::Image>(
    "/height_map/image", 10, std::bind(&InterfaceRos::HeightmapImageHandler, this, _1));
    const auto motion_profile=declare_parameter<std::string>("motion_profile_path",std::string(CONFIG_BASE_DIR)+"/config/profiles/go2_rars01_commissioning.yaml");
    const auto motion_config=YAML::LoadFile(motion_profile);
    const auto motion=motion_config["motion_limits"]["full_navigation_mission"];
    const double cmd_vel_timeout_sec=motion_config["real_deployment"]["cmd_vel_timeout_sec"].as<double>();
    command_adapter_.SetLimits({motion["max_linear_speed"].as<float>(),motion["max_linear_speed"].as<float>(),motion["max_wz"].as<float>()});
    const bool initial_navigation_active = declare_parameter<bool>("initial_navigation_active", false);
    auto_start_rl_ = declare_parameter<bool>("auto_start_rl", false);
    const std::string cmd_vel_topic = declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    const std::string navigation_active_topic = declare_parameter<std::string>("navigation_active_topic", "/navigation_active");
    command_adapter_.SetTimeout(cmd_vel_timeout_sec);
    command_adapter_.SetNavigationActive(initial_navigation_active);
    cmd_vel_sub = create_subscription<geometry_msgs::msg::TwistStamped>(
        cmd_vel_topic, 10, std::bind(&InterfaceRos::CmdVelHandler, this, _1));
    navigation_active_sub = create_subscription<std_msgs::msg::Bool>(
        navigation_active_topic, rclcpp::QoS(1).transient_local(),
        std::bind(&InterfaceRos::NavigationActiveHandler, this, _1));
    const std::string arm_target_topic = declare_parameter<std::string>(
        "arm_target_topic", "/rars01/arm_target");
    arm_target_sub = create_subscription<sensor_msgs::msg::JointState>(
        arm_target_topic, 10, std::bind(&InterfaceRos::ArmTargetHandler, this, _1));
    safe_command_pub = create_publisher<geometry_msgs::msg::TwistStamped>("/rl/safe_command", 10);
    rl_ready_pub = create_publisher<std_msgs::msg::Bool>(
        "/stage4d/rl_ready", rclcpp::QoS(1).transient_local());
    rl_ready_pub->publish(std_msgs::msg::Bool().set__data(false));
    // Wall time is UI-only.  Policy inference is scheduled from sequential
    // physics LowState ticks in LowStateHandler (10 x 0.002 s = 0.020 s).
    timer_ = create_wall_timer(std::chrono::milliseconds(10), std::bind(&InterfaceRos::timer_callback_cmd, this));
    init_cmd();
    init_glfw();
    try {
        const std::string explicit_config = declare_parameter<std::string>("rl_config_path", "");
        const std::string explicit_policy = declare_parameter<std::string>("policy_path", "");
        if (!explicit_config.empty()) {
            if (explicit_policy.empty()) throw std::runtime_error("policy_path is required with rl_config_path; no legacy policy fallback");
            controller.initializeRL(explicit_config, explicit_policy);
            RCLCPP_INFO(this->get_logger(), "Unified RL config: %s", explicit_config.c_str());
            RCLCPP_INFO(this->get_logger(), "Unified policy: %s", explicit_policy.c_str());
        } else {
            std::string CONFIG_PATH = std::string(CONFIG_BASE_DIR) + "/weights/" + controller.get_robot_name() + "/config.yaml";
            controller.initializeRL(CONFIG_PATH, "");
            std::string model_path = std::string(CONFIG_BASE_DIR) + "/weights/" + controller.get_robot_name() + "/" + controller.get_model_name();
            controller.initializeRL("", model_path);
        }
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "Error initializing RL: %s", e.what());
    }
}

/**
 * @brief Release the resources owned by this InterfaceRos instance.
 */
InterfaceRos::~InterfaceRos() {
    if (window) {
        glfwDestroyWindow(window);
        glfwTerminate();
    }
}

/**
 * @brief Initialize glfw.
 * @throws std::runtime_error when its explicit validation or runtime guard fails.
 * @throws std::runtime_error when its explicit validation or runtime guard fails.
 */
void InterfaceRos::init_glfw() {
    if (!glfwInit()) {
        RCLCPP_ERROR(this->get_logger(), "Failed to initialize GLFW");
        throw std::runtime_error("GLFW initialization failed");
    }

    window = glfwCreateWindow(640, 480, "MuJoCo Simulation - Keyboard Control", NULL, NULL);
    if (!window) {
        glfwTerminate();
        RCLCPP_ERROR(this->get_logger(), "Failed to create GLFW window");
        throw std::runtime_error("GLFW window creation failed");
    }

    glfwMakeContextCurrent(window);
    glfwSetWindowUserPointer(window, &keyboard_state);
    glfwSetKeyCallback(window, key_callback);
}

/**
 * @brief Translate GLFW key edges and the held space key into simulation operator-input state.
 * @param window Window value in the representation given by `GLFWwindow* window`.
 * @param[in] key Key value checked against `GLFW_KEY_SPACE`, `GLFW_KEY_Y`, `GLFW_KEY_T`.
 * @param[in] scancode Unused by this implementation; retained by the declared interface.
 * @param[in] action Action value checked against `GLFW_PRESS`, `GLFW_REPEAT`.
 * @param[in] mods Unused by this implementation; retained by the declared interface.
 */
void InterfaceRos::key_callback(GLFWwindow* window, int key, int scancode, int action, int mods) {
    KeyboardState* state = static_cast<KeyboardState*>(glfwGetWindowUserPointer(window));
    bool pressed = (action == GLFW_PRESS || action == GLFW_REPEAT);

    if (key == GLFW_KEY_SPACE) state->space_pressed = pressed;

    if (action == GLFW_PRESS) {
        if (key == GLFW_KEY_Y) state->y_pressed = true;  // событие
        if (key == GLFW_KEY_T) state->t_pressed = true;  // событие
        if (key == GLFW_KEY_R) state->r_pressed = true;  // событие
        if (key == GLFW_KEY_O) state->o_pressed = true;  // событие 
    }
}

/**
 * @brief Handle incoming cmd vel data and update the component state used by its processing loop.
 * @param[in] msg Incoming middleware message or wire payload; fields are interpreted by this
 *   callback.
 */
void InterfaceRos::CmdVelHandler(const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
    if (!command_adapter_.Accept(static_cast<float>(msg->twist.linear.x),
                                 static_cast<float>(msg->twist.linear.y),
                                 static_cast<float>(msg->twist.angular.z),
                                 NavigationCommandAdapter::Clock::now())) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "Rejected non-finite /cmd_vel; watchdog was not refreshed");
    }
}

/**
 * @brief Handle incoming navigation active data and update the component state used by its
 *   processing loop.
 * @param[in] msg Incoming middleware message or wire payload; fields are interpreted by this
 *   callback.
 */
void InterfaceRos::NavigationActiveHandler(const std_msgs::msg::Bool::SharedPtr msg) {
    navigation_active_ = msg->data;
    command_adapter_.SetNavigationActive(msg->data);
}

/**
 * @brief Handle incoming arm target data and update the component state used by its processing
 *   loop.
 * @param[in] msg Incoming middleware message or wire payload; fields are interpreted by this
 *   callback.
 */
void InterfaceRos::ArmTargetHandler(const sensor_msgs::msg::JointState::SharedPtr msg) {
    static constexpr std::array<const char*, 8> kNames = {
        "joint1", "joint2", "joint3", "joint4", "joint5", "joint6",
        "gripper_left_joint", "gripper_right_joint"};
    if (msg->name.size() != msg->position.size()) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "Rejected arm target: JointState name/position sizes differ");
        return;
    }
    std::array<float, 8> target{};
    std::array<bool, 8> found{};
    for (size_t message_index = 0; message_index < msg->name.size(); ++message_index) {
        for (size_t joint_index = 0; joint_index < kNames.size(); ++joint_index) {
            if (msg->name[message_index] == kNames[joint_index]) {
                const double value = msg->position[message_index];
                if (!std::isfinite(value)) {
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                         "Rejected non-finite arm target");
                    return;
                }
                target[joint_index] = static_cast<float>(value);
                found[joint_index] = true;
            }
        }
    }
    if (!std::all_of(found.begin(), found.end(), [](bool value) { return value; })) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "Rejected arm target: all six arm and two gripper joints are required");
        return;
    }
    if (navigation_active_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "Rejected arm target while navigation is active");
        return;
    }
    arm_target_ = target;
    arm_target_active_ = true;
    arm_target_stamp_ = std::chrono::steady_clock::now();
}

/**
 * @brief Overlay fresh simulation arm targets or release their gains after navigation activation or
 *   watchdog expiry.
 * @param cmd Cmd exposing `motor_cmd`.
 */
void InterfaceRos::OverlayArmTarget(unitree_go::msg::LowCmd& cmd) {
    if (!arm_target_active_) return;
    const auto release_arm = [&cmd]() {
        for (size_t index = 12; index < 20; ++index) {
            auto& motor = cmd.motor_cmd[index];
            motor.kp = 0.0F;
            motor.kd = 0.0F;
            motor.tau = 0.0F;
        }
    };
    if (navigation_active_) {
        arm_target_active_ = false;
        release_arm();
        return;
    }
    const auto age = std::chrono::steady_clock::now() - arm_target_stamp_;
    if (age > std::chrono::milliseconds(250)) {
        arm_target_active_ = false;
        release_arm();
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "Arm target watchdog expired; releasing simulation-only arm command");
        return;
    }
    for (size_t index = 0; index < arm_target_.size(); ++index) {
        auto& motor = cmd.motor_cmd[12 + index];
        motor.mode = 0x01;
        motor.q = arm_target_[index];
        motor.dq = 0.0F;
        motor.kp = static_cast<float>(index < 6 ? arm_sim_gains_.position_kp[index] : rars01_sim::kGripperKp);
        motor.kd = static_cast<float>(index < 6 ? arm_sim_gains_.position_kd[index] : rars01_sim::kGripperKd);
        motor.tau = 0.0F;
    }
}

/**
 * @brief Initialize cmd.
 */
void InterfaceRos::init_cmd() {
    low_cmd.head[0] = 0xFE;
    low_cmd.head[1] = 0xEF;
    low_cmd.level_flag = 0x00;
    low_cmd.frame_reserve = 0;
    for (int i = 0; i < 20; i++) {
        low_cmd.motor_cmd[i].mode = 0x01;
        low_cmd.motor_cmd[i].q = 0.0;
        low_cmd.motor_cmd[i].dq = 0.0;
        low_cmd.motor_cmd[i].kp = 0.0;
        low_cmd.motor_cmd[i].kd = 0.0;
        low_cmd.motor_cmd[i].tau = 0.0;
    }
    low_cmd.crc = 0;
}

/**
 * @brief Handle incoming heightmap image data and update the component state used by its processing
 *   loop.
 * @param[in] msg Incoming middleware message or wire payload; fields are interpreted by this
 *   callback.
 */
void InterfaceRos::HeightmapImageHandler(const sensor_msgs::msg::Image::SharedPtr msg)
{
  if (msg->encoding != "mono8") {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                         "Heightmap encoding: %s (expected mono8)", msg->encoding.c_str());
    return;
  }

  if (msg->height != HM_NX || msg->width != HM_NY) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                         "Heightmap size: %ux%u (expected %dx%d)",
                         msg->height, msg->width, HM_NX, HM_NY);
    return;
  }

  if (msg->data.size() < static_cast<size_t>(HM_NX * HM_NY)) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                         "Heightmap data too small: %zu", msg->data.size());
    return;
  }

  float denom = (hm_max_ - hm_min_);
  if (denom <= 1e-6f) denom = 1.0f;

  for (int i = 0; i < HM_N; ++i) {
    float norm = static_cast<float>(msg->data[static_cast<size_t>(i)]) / 255.0f;
    heightmap_[static_cast<size_t>(i)] = hm_min_ + norm * denom;
  }

  heightmap_ready_ = true;

  // <<<<<< ВОТ ЗДЕСЬ МЫ ПЕРЕДАЁМ ДАННЫЕ В ПОЛИТИКУ (через controller -> agent.obs.height_map)
  controller.set_heightmap(heightmap_);

}

/**
 * @brief Handle incoming low state data and update the component state used by its processing loop.
 * @param[in] msg Incoming middleware message or wire payload; fields are interpreted by this
 *   callback.
 */
void InterfaceRos::LowStateHandler(const unitree_go::msg::LowState::SharedPtr msg) {
    latest_state = msg;
    publish_imu(msg->imu_state);
    publish_motor_state(msg->motor_state);

    if (physics_steps_per_policy_ == 0) return;
    if (!have_physics_tick_) {
        last_physics_tick_ = msg->tick;
        have_physics_tick_ = true;
        return;
    }
    const uint32_t delta = static_cast<uint32_t>(msg->tick - last_physics_tick_);
    last_physics_tick_ = msg->tick;
    if (delta == 0) return;
    // A simulator restart can leave one queued LowState from the previous
    // process generation.  Do not turn that wrap/restart into a fake policy
    // update; resume the 10:1 cadence from the new tick stream.
    if (delta > 1000U) {
        accumulated_physics_steps_ = 0;
        return;
    }
    accumulated_physics_steps_ += delta;
    if (accumulated_physics_steps_ < physics_steps_per_policy_) return;
    if (accumulated_physics_steps_ != physics_steps_per_policy_) {
        RCLCPP_WARN(get_logger(), "Physics tick gap: expected %u steps per policy, got %lu",
                    physics_steps_per_policy_, accumulated_physics_steps_);
    }
    accumulated_physics_steps_ = 0;
    RunPolicyTick(*msg);

    // if (INFO_IMU) {
    //     RCLCPP_INFO(this->get_logger(), "IMU: gyro = [%f, %f, %f], quat = [%f, %f, %f, %f]",
    //                 msg->imu_state.gyroscope[0], msg->imu_state.gyroscope[1], msg->imu_state.gyroscope[2],
    //                 msg->imu_state.quaternion[0], msg->imu_state.quaternion[1],
    //                 msg->imu_state.quaternion[2], msg->imu_state.quaternion[3]);
    // }
    // if (INFO_MOTOR) {
    //     for (int i = 0; i < controller.get_num_motors(); i++) {
    //         if(msg->motor_state[i].tau_est > 33.f){
    //             RCLCPP_INFO(this->get_logger(), "Motor state -- num: %d; q: %f; dq: %f; tau: %f",
    //                     i, msg->motor_state[i].q, msg->motor_state[i].dq, msg->motor_state[i].tau_est);
    //         }
    //     }
    // }
}

/**
 * @brief Handle incoming physics dt data and update the component state used by its processing
 *   loop.
 * @param[in] msg Incoming middleware message or wire payload; fields are interpreted by this
 *   callback.
 */
void InterfaceRos::PhysicsDtHandler(const std_msgs::msg::Float64::SharedPtr msg) {
    if (!std::isfinite(msg->data) || msg->data <= 0.0) {
        RCLCPP_ERROR(get_logger(), "Rejected invalid MuJoCo physics_dt=%g", msg->data);
        return;
    }
    const double ratio = controller.policy_dt / msg->data;
    const auto rounded = static_cast<uint32_t>(std::llround(ratio));
    if (rounded == 0 || std::abs(ratio - static_cast<double>(rounded)) > 1.0e-9) {
        RCLCPP_ERROR(get_logger(), "policy_dt=%.6f is not an integral multiple of physics_dt=%.6f",
                     controller.policy_dt, msg->data);
        return;
    }
    physics_steps_per_policy_ = rounded;
    RCLCPP_INFO(get_logger(), "Physics scheduler: physics_dt=%.6f, policy_dt=%.6f, steps/policy=%u",
                msg->data, controller.policy_dt, physics_steps_per_policy_);
}

/**
 * @brief Poll GLFW input and dispatch active simulation arm targets without running policy
 *   inference.
 */
void InterfaceRos::timer_callback_cmd() {
    // The timer must never drive policy inference: it only dispatches GLFW
    // input, which is consumed by the next physics-scheduled policy tick.
    glfwPollEvents();
    // The original RARS pose controller sends targets at 100 Hz. The same
    // rate is used here, exclusively through the MuJoCo LowCmd bridge.
    if (arm_target_active_ && latest_state) {
        OverlayArmTarget(low_cmd);
        send_command(low_cmd);
    }
}

/**
 * @brief Run policy tick.
 * @param[in] state State snapshot consumed or populated by this operation; ownership is determined
 *   by the parameter qualifiers.
 */
void InterfaceRos::RunPolicyTick(const unitree_go::msg::LowState& state) {
// Обновляем команду только при активных клавишах или сбросе
    // bool command_changed = false;
    // float x = last_command[0];
    // float y = last_command[1];
    // float z = last_command[2];

    // if (keyboard_state.w_pressed) {
    //     x = 1.0f;
    //     command_changed = true;
    // } else if (keyboard_state.s_pressed) {
    //     x = -1.0f;
    //     command_changed = true;
    // }
    // if (keyboard_state.a_pressed) {
    //     y = 1.0f;
    //     command_changed = true;
    // } else if (keyboard_state.d_pressed) {
    //     y = -1.0f;
    //     command_changed = true;
    // }
    // if (keyboard_state.space_pressed) {
    //     x = 0.0f;
    //     y = 0.0f;
    //     z = 0.0f;
    //     command_changed = true;
    // }

    // // Сохраняем команду, если она изменилась
    // if (command_changed) {
    //     last_command = {x, y, z};
    //     controller.set_command(x, y, z);
    //     RCLCPP_INFO(this->get_logger(), "Command updated: x=%f, y=%f, z=%f", x, y, z);
    // }
    if (auto_start_rl_ && !auto_standup_started_) {
        controller.change_mode(RobotController::MODE_STANDUP);
        auto_standup_started_ = true;
        RCLCPP_INFO(get_logger(), "Stage-4 auto sequence: stand-up, then RL after the safe hold is complete");
    }
    const auto safe_command = command_adapter_.GetSafeCommand(NavigationCommandAdapter::Clock::now());
    controller.set_command(safe_command.value[0], safe_command.value[1], safe_command.value[2]);
    geometry_msgs::msg::TwistStamped safe_msg;
    safe_msg.header.stamp = now();
    safe_msg.header.frame_id = "base_link";
    safe_msg.twist.linear.x = safe_command.value[0];
    safe_msg.twist.linear.y = safe_command.value[1];
    safe_msg.twist.angular.z = safe_command.value[2];
    safe_command_pub->publish(safe_msg);
    if (++command_diagnostic_tick_ >= 50) {
        command_diagnostic_tick_ = 0;
        RCLCPP_INFO(get_logger(),
                    "cmd_vel: active=%d valid=%d stale=%d age=%.3fs safe=[%.2f %.2f %.2f], policy=50Hz (physics_dt=0.002, steps/policy=10)",
                    safe_command.navigation_active, safe_command.has_valid_command, safe_command.stale,
                    safe_command.age_sec, safe_command.value[0], safe_command.value[1], safe_command.value[2]);
    }

    if (keyboard_state.space_pressed) controller.set_command(0.0F, 0.0F, 0.0F);
    if (keyboard_state.o_pressed) controller.change_mode(RobotController::MODE_IDEL);
    if (keyboard_state.y_pressed) controller.change_mode(RobotController::MODE_STANDUP);
    if (keyboard_state.t_pressed) controller.change_mode(RobotController::MODE_DAMPING);
    if (keyboard_state.r_pressed) controller.change_mode(RobotController::MODE_RL);

    keyboard_state.y_pressed = false;
    keyboard_state.t_pressed = false;
    keyboard_state.r_pressed = false;
    keyboard_state.o_pressed = false;



    // Match the policy observation to the arm command applied on this tick.
    // Without a fresh command, the simulator holds the zero-angle home target.
    std::array<float, 6> policy_arm_target{};
    if (arm_target_active_ && !navigation_active_ &&
        std::chrono::steady_clock::now() - arm_target_stamp_ <= std::chrono::milliseconds(250)) {
        std::copy_n(arm_target_.begin(), policy_arm_target.size(), policy_arm_target.begin());
    }
    controller.set_arm_target(policy_arm_target);
    low_cmd = controller.update(state);
    OverlayArmTarget(low_cmd);
    send_command(low_cmd);
    ++policy_update_count_;
    if (auto_start_rl_ && controller.standup_done && controller.control_mode == RobotController::MODE_STANDUP) {
        controller.change_mode(RobotController::MODE_RL);
        RCLCPP_INFO(get_logger(), "Stage-4 auto sequence: RL mode enabled");
    }
    // Retained signal: autonomous navigation starts only after stand-up and RL.
    std_msgs::msg::Bool rl_ready;
    rl_ready.data = controller.standup_done && controller.control_mode == RobotController::MODE_RL;
    rl_ready_pub->publish(rl_ready);

    // float x = 0.0f, y= 0.0f;
    // if (keyboard_state.w_pressed) x += 0.5f;
    // if (keyboard_state.s_pressed) x -= 0.5f;
    // if (keyboard_state.a_pressed) y += 0.5f;
    // if (keyboard_state.d_pressed) y -= 0.5f;
    // controller.set_command(x, y, 0.0f);
    // RCLCPP_INFO(this->get_logger(), "Command: x=%f, y=%f", x, y);

    // low_cmd = controller.update(*latest_state);
    // send_command(low_cmd);
    // glfwPollEvents();
}
/**
 * @brief Publish imu.
 * @param[in] imu_state Imu state exposing `quaternion`, `gyroscope`, `accelerometer`.
 */
void InterfaceRos::publish_imu(const unitree_go::msg::IMUState& imu_state) {
    sensor_msgs::msg::Imu msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = "imu_link";
    msg.orientation.x = imu_state.quaternion[1]; // x
    msg.orientation.y = imu_state.quaternion[2]; // y
    msg.orientation.z = imu_state.quaternion[3]; // z
    msg.orientation.w = imu_state.quaternion[0]; // w
    msg.angular_velocity.x = imu_state.gyroscope[0];
    msg.angular_velocity.y = imu_state.gyroscope[1];
    msg.angular_velocity.z = imu_state.gyroscope[2];
    msg.linear_acceleration.x = imu_state.accelerometer[0];
    msg.linear_acceleration.y = imu_state.accelerometer[1];
    msg.linear_acceleration.z = imu_state.accelerometer[2];
    imu_pub->publish(msg);
}

/**
 * @brief Publish motor state.
 * @param[in] motor_state Motor state elements in the ordering required by the declared container
 *   type.
 */
void InterfaceRos::publish_motor_state(const std::array<unitree_go::msg::MotorState, 20>& motor_state) {
    sensor_msgs::msg::JointState msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = "base";
    // This order is the Unitree/MuJoCo low-state order, not FL/FR visual order.
    // Keep names with their measured slots so RobotModel never has to infer them.
    static constexpr std::array<const char*, 20> motor_names = {
        "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
        "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
        "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
        "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
        "joint1", "joint2", "joint3", "joint4", "joint5", "joint6",
        "gripper_left_joint", "gripper_right_joint"};
    for (size_t i = 0; i < motor_names.size(); ++i) {
        msg.name.emplace_back(motor_names[i]);
        msg.position.push_back(motor_state[i].q);
        msg.velocity.push_back(motor_state[i].dq);
        msg.effort.push_back(motor_state[i].tau_est);
    }
    motor_state_pub->publish(msg);
}

/**
 * @brief Refresh command CRC and publish the simulation LowCmd through both configured publishers.
 * @param cmd Cmd value in the representation given by `unitree_go::msg::LowCmd& cmd`.
 */
void InterfaceRos::send_command(unitree_go::msg::LowCmd& cmd) {
    get_crc(cmd);
    cmd_puber->publish(cmd);
    low_cmd_pub->publish(cmd);
}
// Главная функция программы
/**
 * @brief Initialize this executable and run the InterfaceRos component with its configured
 *   interfaces.
 * @param[in] argc Number of command-line arguments, including the executable name.
 * @param argv Command-line argument vector; mode and configuration choices are parsed by this
 *   executable.
 * @return Process exit status: zero for normal completion, otherwise the implemented failure code.
 */
int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<InterfaceRos>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
