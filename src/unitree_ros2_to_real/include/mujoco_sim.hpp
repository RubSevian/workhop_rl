/**
 * @file mujoco_sim.hpp
 * @brief Mujoco sim interfaces, state and value helpers.
 */
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include "sensor_msgs/msg/image.hpp"
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>
#include <unitree_go/msg/low_state.hpp>
#include <unitree_go/msg/imu_state.hpp>
#include <unitree_go/msg/motor_state.hpp>
#include <unitree_go/msg/low_cmd.hpp>
#include <unitree_go/msg/motor_cmd.hpp>
#include <unitree_go/msg/bms_cmd.hpp>
#include <torch/torch.h>
#include "rl_agent.h"
#include "motor_crc.h"
#include "navigation_command_adapter.hpp"
#include "rars01_arm_sim_gains.hpp"


//keyboard

#include <GLFW/glfw3.h>

#include <array>
#include <chrono>

/**
 * @brief Legacy simulation-side robot model, policy state and commanded targets.
 */
class RobotController {
public:
    /**
     * @brief Construct RobotController from the supplied dependencies and initial configuration.
     */
    RobotController();
    /**
     * @brief Initialize rl.
     * @param[in] config_path Config path text used by this operation.
     * @param[in] model_path Model path text used by this operation.
     */
    void initializeRL(const std::string& config_path, const std::string& model_path);
    /**
     * @brief Update the retained state from the supplied measurement.
     * @param[in] state State snapshot consumed or populated by this operation; ownership is
     *   determined by the parameter qualifiers.
     * @return Current `cmd` value.
     */
    unitree_go::msg::LowCmd update(const unitree_go::msg::LowState& state);
    /**
     * @brief Capture measured legacy simulation leg positions during the first ten initialization
     *   samples.
     * @param[in] motor_state Motor state elements in the ordering required by the declared
     *   container type.
     */
    void initial_positions(const std::array<unitree_go::msg::MotorState, 20>& motor_state);
    /**
     * @brief Update dof state.
     * @param[in] motor_state Motor state elements in the ordering required by the declared
     *   container type.
     */
    void update_dof_state(const std::array<unitree_go::msg::MotorState, 20>& motor_state);
    /**
     * @brief Interpolate joint position with the blend fraction clamped to [0, 1].
     * @param[in] initPos Init pos value in the representation given by `float initPos`.
     * @param[in] targetPos Target pos value in the representation given by `float targetPos`.
     * @param[in] rate Rate value in the representation given by `float rate`.
     * @return The result of `initPos * (1 - rate) + targetPos * rate`.
     */
    float jointLinearInterpolation(float initPos, float targetPos, float rate);
    /**
     * @brief Read get model name from the current stored state.
     * @return The result of `std::string(agent.params.model_name)`.
     */
    std::string get_model_name() const;
    /**
     * @brief Read get robot name from the current stored state.
     * @return Current `ROBOT_NAME` value.
     */
    std::string get_robot_name() const;
    /**
     * @brief Read get num motors from the current stored state.
     * @return Current `Go2_NUM_MOTOR` value.
     */
    int get_num_motors() const;
    /**
     * @brief Replace the configured command.
     * @param[in] x X value in the representation given by `float x`.
     * @param[in] y Y value in the representation given by `float y`.
     * @param[in] z Z value in the representation given by `float z`.
     */
    void set_command(float x, float y, float z);
    /**
     * @brief Replace the configured arm target.
     * @param[in] target Target value or geometry evaluated by this operation; frame and ordering
     *   follow the declared type.
     */
    void set_arm_target(const std::array<float, 6>& target);
    /**
     * @brief Replace the configured heightmap.
     * @param[in] hm Hm elements in the ordering required by the declared container type.
     */
    void set_heightmap(const std::array<float, 17*11>& hm);
        // enum StateID {
    //     STATE_INIT,
    //     STATE_READY,
    //     STATE_DAMPING,
    //     MODE_RL
    // };
    /**
     * @brief Control mode states and diagnostic values.
     */
    enum ControlMode {
        MODE_IDEL    = 0,
        MODE_STANDUP = 1,  // подъём/интерполяция в default pose
        MODE_DAMPING = 2,  // демпфирование
        MODE_RL      = 3   // RL
    };
    ControlMode control_mode = MODE_IDEL;
    bool standup_done = false;
    /**
     * @brief Select the legacy simulation control mode and reset stand-up or policy history when
     *   required.
     * @param[in] m M value checked against `MODE_STANDUP`, `MODE_DAMPING`, `MODE_RL`.
     */
    void change_mode(ControlMode m) ;
    int init_count;
    int motiontime;
    float runing_time;
    // StateID robot_state;
    // Policy period; this is intentionally distinct from MuJoCo physics_dt.
    const double policy_dt;
    const int Go2_NUM_MOTOR;
    const std::string ROBOT_NAME;
    float qInit[12];
    float qDes[12];
    const std::vector<int> net2joint_indexes;
    const std::vector<float> stiffness;
    const std::vector<float> damping;
    bool rl_inited_ = false; 
    bool rl_history_needs_reset_ = false;

private:
    Agent agent;

};

/**
 * @brief Legacy simulation ROS adapter connecting observations and explicit command topics.
 */
class InterfaceRos : public rclcpp::Node {
public:
    /**
     * @brief Construct InterfaceRos from the supplied dependencies and initial configuration.
     */
    InterfaceRos();
    /**
     * @brief Release the resources owned by this InterfaceRos instance.
     */
    ~InterfaceRos();
private:
    /**
     * @brief Handle incoming low state data and update the component state used by its processing
     *   loop.
     * @param[in] msg Incoming middleware message or wire payload; fields are interpreted by this
     *   callback.
     */
    void LowStateHandler(const unitree_go::msg::LowState::SharedPtr msg);
    /**
     * @brief Poll GLFW input and dispatch active simulation arm targets without running policy
     *   inference.
     */
    void timer_callback_cmd();
    /**
     * @brief Run policy tick.
     * @param[in] state State snapshot consumed or populated by this operation; ownership is
     *   determined by the parameter qualifiers.
     */
    void RunPolicyTick(const unitree_go::msg::LowState& state);
    /**
     * @brief Handle incoming physics dt data and update the component state used by its processing
     *   loop.
     * @param[in] msg Incoming middleware message or wire payload; fields are interpreted by this
     *   callback.
     */
    void PhysicsDtHandler(const std_msgs::msg::Float64::SharedPtr msg);
    /**
     * @brief Refresh command CRC and publish the simulation LowCmd through both configured
     *   publishers.
     * @param cmd Cmd value in the representation given by `unitree_go::msg::LowCmd& cmd`.
     */
    void send_command(unitree_go::msg::LowCmd& cmd);
    /**
     * @brief Initialize cmd.
     */
    void init_cmd();
    /**
     * @brief Publish imu.
     * @param[in] imu_state Imu state exposing `quaternion`, `gyroscope`, `accelerometer`.
     */
    void publish_imu(const unitree_go::msg::IMUState& imu_state);
    /**
     * @brief Publish motor state.
     * @param[in] motor_state Motor state elements in the ordering required by the declared
     *   container type.
     */
    void publish_motor_state(const std::array<unitree_go::msg::MotorState, 20>& motor_state);
    /**
     * @brief Initialize glfw.
     */
    void init_glfw();
    /**
     * @brief Translate GLFW key edges and the held space key into simulation operator-input state.
     * @param window Window value in the representation given by `GLFWwindow* window`.
     * @param[in] key Key value checked against `GLFW_KEY_SPACE`, `GLFW_KEY_Y`, `GLFW_KEY_T`.
     * @param[in] scancode Unused by this implementation; retained by the declared interface.
     * @param[in] action Action value checked against `GLFW_PRESS`, `GLFW_REPEAT`.
     * @param[in] mods Unused by this implementation; retained by the declared interface.
     */
    static void key_callback(GLFWwindow* window , int key , int scancode, int action , int mods);
    /**
     * @brief Handle incoming cmd vel data and update the component state used by its processing
     *   loop.
     * @param[in] msg Incoming middleware message or wire payload; fields are interpreted by this
     *   callback.
     */
    void CmdVelHandler(const geometry_msgs::msg::TwistStamped::SharedPtr msg);
    /**
     * @brief Handle incoming navigation active data and update the component state used by its
     *   processing loop.
     * @param[in] msg Incoming middleware message or wire payload; fields are interpreted by this
     *   callback.
     */
    void NavigationActiveHandler(const std_msgs::msg::Bool::SharedPtr msg);
    // Simulation-only RARS01 target ingress. This node is not linked to, and
    // never opens, the real RARS serial SDK.
    /**
     * @brief Simulation-only RARS01 target ingress.
     *
     * @details Simulation-only RARS01 target ingress. This node is not linked to, and never opens,
     *   the real RARS serial SDK.
     * @param[in] msg Incoming middleware message or wire payload; fields are interpreted by this
     *   callback.
     */
    void ArmTargetHandler(const sensor_msgs::msg::JointState::SharedPtr msg);
    /**
     * @brief Overlay fresh simulation arm targets or release their gains after navigation
     *   activation or watchdog expiry.
     * @param cmd Cmd exposing `motor_cmd`.
     */
    void OverlayArmTarget(unitree_go::msg::LowCmd& cmd);
      // heightmap from real robot (published by go2_heightmap_node)
    /**
     * @brief heightmap from real robot (published by go2_heightmap_node).
     * @param[in] msg Incoming middleware message or wire payload; fields are interpreted by this
     *   callback.
     */
    void HeightmapImageHandler(const sensor_msgs::msg::Image::SharedPtr msg);

    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<unitree_go::msg::LowCmd>::SharedPtr cmd_puber;
    rclcpp::Publisher<unitree_go::msg::LowCmd>::SharedPtr low_cmd_pub;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr motor_state_pub;
    rclcpp::Subscription<unitree_go::msg::LowState>::SharedPtr state_sub;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr physics_dt_sub;
    unitree_go::msg::LowCmd low_cmd;
    unitree_go::msg::LowState::SharedPtr latest_state;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr heightmap_sub;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_sub;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr navigation_active_sub;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr arm_target_sub;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr safe_command_pub;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr rl_ready_pub;
    RobotController controller;
    rars01_sim::ArmGains arm_sim_gains_;
    NavigationCommandAdapter command_adapter_;
    uint64_t command_diagnostic_tick_ = 0;
    uint64_t last_physics_tick_ = 0;
    uint64_t accumulated_physics_steps_ = 0;
    uint64_t policy_update_count_ = 0;
    bool have_physics_tick_ = false;
    uint32_t physics_steps_per_policy_ = 0;
    bool auto_start_rl_ = false;
    bool auto_standup_started_ = false;
    bool navigation_active_ = false;
    bool arm_target_active_ = false;
    std::array<float, 8> arm_target_{};
    std::chrono::steady_clock::time_point arm_target_stamp_{};

    GLFWwindow * window ;
    /**
     * @brief Keyboard state state and value representation used by this component.
     */
    struct KeyboardState {
        bool t_pressed = false;//damping
        bool y_pressed = false;
        bool r_pressed = false;
        bool o_pressed = false;
        bool space_pressed = false; // Для сброса команды
    } keyboard_state;
    // std::array<float, 3> last_command = {0.0f, 0.0f, 0.0f}; // Храним последнюю команду


    // heightmap buffer (17x11 = 187)
    static constexpr int HM_NX = 17;
    static constexpr int HM_NY = 11;
    static constexpr int HM_N  = HM_NX * HM_NY;

    std::array<float, HM_N> heightmap_;
    bool heightmap_ready_;

    // these must match the normalization used when you created /height_map/image
    float hm_min_;
    float hm_max_;

    
};


// #include <iostream>  // Для ввода/вывода в консоль (например, std::cout)
// #include <stdio.h>   // Стандартная библиотека ввода/вывода C (например, printf)
// #include <stdint.h>  // Для определения целочисленных типов фиксированного размера (например, uint8_t, int32_t)
// #include <math.h>    // Математические функции (например, sin, cos, sqrt)
// #include <cmath>     // Дополнительные математические функции (например, std::tanh)
// #include "rclcpp/rclcpp.hpp" // Основной заголовочный файл ROS2 C++
// #include <string>
// #include <vector>

// #include <torch/torch.h> //Библиотека для работы с тензорами и нейронными сетями
// #include "rl_agent.h"    //Предположительно, кастомный класс для reinforcement learning agent

// #include "std_msgs/msg/string.hpp" //Стандартные сообщения ROS2 (строки)
// #include "sensor_msgs/msg/joint_state.hpp" //Сообщения ROS2 для информации о состоянии суставов
// #include "sensor_msgs/msg/imu.hpp"   //Сообщения ROS2 для данных с IMU (инерциальный измерительный блок)
// #include "geometry_msgs/msg/wrench_stamped.hpp" //Сообщения ROS2 для информации о силе/моменте
// #include "geometry_msgs/msg/twist.hpp"  //Сообщения ROS2 для информации о линейной и угловой скорости
// #include "std_msgs/msg/u_int8_multi_array.hpp" //Сообщения ROS2 для массивов uint8_t

// #include "unitree_go/msg/low_state.hpp" //Определения сообщений ROS2, специфичных для робота Unitree Go2
// #include "unitree_go/msg/imu_state.hpp"   //Сообщения ROS2 для состояния IMU (внутри LowState)
// #include "unitree_go/msg/motor_state.hpp" //Сообщения ROS2 для состояния моторов (внутри LowState)
// #include "unitree_go/msg/low_cmd.hpp"   //Сообщения ROS2 для команд управления низкого уровня
// #include "unitree_go/msg/motor_cmd.hpp" //Сообщения ROS2 для команд управления отдельным мотором
// #include "unitree_go/msg/bms_cmd.hpp"   //Сообщения ROS2 для команд управления BMS (Battery Management System)
// #include "motor_crc.h" //Функции для вычисления CRC (Cyclic Redundancy Check) для проверки целостности данных

// using std::placeholders::_1;
// class RobotController {
// public:
//     RobotController();
//     void initializeRL(const std::string& config_path, const std::string& model_path);
//     unitree_go::msg::LowCmd update(const unitree_go::msg::LowState& state); 
//     std::string get_model_name() const;
//     std::string get_robot_name() const;
// private:    
//     void update_dof_state(const std::array<unitree_go::msg::MotorState, 20>& motor_state);
//     float jointLinearInterpolation(float initPos, float targetPos, float rate);
//     void initial_positions(const std::array<unitree_go::msg::MotorState, 20>& motor_state);

//     Agent agent; // RL-агент
//     float qInit[12]; // Начальные позиции суставов
//     float qDes[12]; // Желаемые позиции суставов
//     float Kp[12]; // Жёсткость
//     float Kd[12]; // Демпфирование
//     int init_count; // Счётчик для записи qInit
//     int motiontime; // Счётчик итераций
//     double runing_time; // Время работы
//     int robot_state; // Состояние робота (STATE_INIT, STATE_READY)
//     const double dt; // Шаг времени (0.002 с)
//     const int Go2_NUM_MOTOR; // Количество моторов (12)
//     const std::string ROBOT_NAME; //Имя робота
//     const std::vector<int> net2joint_indexes; // Индексы для RL-агента
//     const std::vector<float> stiffness; // Жёсткость для RL
//     const std::vector<float> damping; // Демпфирование для RL

//     enum { STATE_INIT = 0, STATE_READY = 1 }; // Состояния робота

// };



// // Класс InterfaceRos: обрабатывает ROS2-топики и взаимодействует с RobotController
// class InterfaceRos: public rclcpp::Node{

// public:
//     InterfaceRos(); // Конструктор класса
// private:
//     void LowStateHandler(const unitree_go::msg::LowState::SharedPtr msg);
//     void timer_callback_cmd();
//     void publish_imu(const unitree_go::msg::IMUState& imu_state);
//     void publish_motor_state(const std::array<unitree_go::msg::MotorState, 20>& motor_state_array);
//     void send_command( unitree_go::msg::LowCmd& cmd);
//     void init_cmd();


//     RobotController controller;

//     rclcpp::TimerBase::SharedPtr timer_;
//     rclcpp::Publisher<unitree_go::msg::LowCmd>::SharedPtr cmd_puber;
//     rclcpp::Publisher<unitree_go::msg::LowCmd>::SharedPtr low_cmd_pub;
//     rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub;
//     rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr motor_state_pub;
//     rclcpp::Subscription<unitree_go::msg::LowState>::SharedPtr state_sub;
//     unitree_go::msg::LowState::SharedPtr latest_state;
//     unitree_go::msg::LowCmd low_cmd;
//     unitree_go::msg::IMUState imu;
//     unitree_go::msg::MotorState motor[12];
// };
