/**
 * @file unitree_sdk2_bridge.h
 * @brief Unitree sdk2 bridge interfaces, state and value helpers.
 */
#ifndef UNITREE_SDK2_BRIDGE_H
#define UNITREE_SDK2_BRIDGE_H

#include <iostream>
#include <chrono>
#include <cstring>
#include <array>

#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/idl/go2/SportModeState_.hpp>
#include <unitree/idl/go2/WirelessController_.hpp>
#include <unitree/idl/go2/LowState_.hpp>
#include <unitree/idl/go2/LowCmd_.hpp>
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <mujoco/mujoco.h>
#include "../joystick/joystick.h"

using namespace unitree::common;
using namespace unitree::robot;
using namespace std;

#define TOPIC_LOWSTATE "rt/lowstate"
#define TOPIC_HIGHSTATE "rt/sportmodestate"
#define TOPIC_LOWCMD "rt/lowcmd"
#define TOPIC_WIRELESS_CONTROLLER "rt/wirelesscontroller"
#define MOTOR_SENSOR_NUM 3
#define GO2_LEG_MOTOR_COUNT 12
#define NUM_MOTOR_IDL_GO 20
#define NUM_MOTOR_IDL_HG 35

typedef union
{
    struct
    {
        uint8_t R1 : 1;
        uint8_t L1 : 1;
        uint8_t start : 1;
        uint8_t select : 1;
        uint8_t R2 : 1;
        uint8_t L2 : 1;
        uint8_t F1 : 1;
        uint8_t F2 : 1;
        uint8_t A : 1;
        uint8_t B : 1;
        uint8_t X : 1;
        uint8_t Y : 1;
        uint8_t up : 1;
        uint8_t right : 1;
        uint8_t down : 1;
        uint8_t left : 1;
    } components;
    uint16_t value;
} xKeySwitchUnion;

typedef struct
{
    uint8_t head[2];
    xKeySwitchUnion btn;
    float lx;
    float rx;
    float ry;
    float L2;
    float ly;

    uint8_t idle[16];
} xRockerBtnDataStruct;

// Defaults to xbox gamepad
/**
 * @brief Joystick id state and value representation used by this component.
 */
struct JoystickId
{

    map<string, int> axis =
        {
            {"LX", 0}, // Left stick axis x
            {"LY", 1}, // Left stick axis y
            {"RX", 3}, // Right stick axis x
            {"RY", 4}, // Right stick axis y
            {"LT", 2}, // Left trigger
            {"RT", 5}, // Right trigger
            {"DX", 6}, // Directional pad x
            {"DY", 7}, // Directional pad y
    };

    map<string, int> button =
        {
            {"X", 2},
            {"Y", 3},
            {"B", 1},
            {"A", 0},
            {"LB", 4},
            {"RB", 5},
            {"SELECT", 6},
            {"START", 7},
    };
};

/**
 * @brief Unitree sdk2 bridge state and value representation used by this component.
 */
class UnitreeSdk2Bridge
{
public:
    /**
     * @brief Construct UnitreeSdk2Bridge from the supplied dependencies and initial configuration.
     * @param model MuJoCo model used by the SDK simulation bridge. Initializes `mj_model_`.
     * @param data MuJoCo state used by the SDK simulation bridge. Initializes `mj_data_`.
     */
    UnitreeSdk2Bridge(mjModel *model, mjData *data);
    /**
     * @brief Release the resources owned by this UnitreeSdk2Bridge instance.
     */
    ~UnitreeSdk2Bridge();

    /**
     * @brief Apply Go-layout DDS motor feedforward/PD commands to the resolved simulation
     *   actuators.
     * @param[in] msg Incoming middleware message or wire payload; fields are interpreted by this
     *   callback.
     */
    void LowCmdGoHandler(const void *msg);
    /**
     * @brief Apply Hg-layout DDS motor feedforward/PD commands to the resolved simulation
     *   actuators.
     * @param[in] msg Incoming middleware message or wire payload; fields are interpreted by this
     *   callback.
     */
    void LowCmdHgHandler(const void *msg);

    /**
     * @brief Publish simulated Go2 and optional RARS motor/IMU state through the Go DDS message
     *   layout.
     */
    void PublishLowStateGo();
    /**
     * @brief Publish simulated motor/IMU state through the Hg DDS message layout.
     */
    void PublishLowStateHg();
    /**
     * @brief Publish simulated base position and velocity when the required frame sensors are
     *   available.
     */
    void PublishHighState();
    /**
     * @brief Sample the mapped joystick and publish its normalized DDS remote-controller message.
     */
    void PublishWirelessController();
    /**
     * @brief Run the owned processing loop until its configured completion or stop condition.
     */
    void Run();
    /**
     * @brief Print retained model body, joint, actuator and sensor names with their indices.
     */
    void PrintSceneInformation();
    /**
     * @brief Validate named leg actuator order and resolve the combined-model motor/frame sensor
     *   contract.
     */
    void CheckSensor();
    /**
     * @brief Open the selected joystick and configure its axis/button mapping and bit-depth
     *   normalization.
     * @param[in] device Device text used by this operation.
     * @param[in] js_type Js type text used by this operation.
     * @param[in] bits Bits value in the representation given by `int bits`.
     */
    void SetupJoystick(string device, string js_type, int bits);

    ChannelSubscriberPtr<unitree_go::msg::dds_::LowCmd_> low_cmd_go_suber_;
    ChannelSubscriberPtr<unitree_hg::msg::dds_::LowCmd_> low_cmd_hg_suber_;

    unitree_go::msg::dds_::LowState_ low_state_go_{};
    unitree_hg::msg::dds_::LowState_ low_state_hg_{};
    unitree_go::msg::dds_::SportModeState_ high_state_{};
    unitree_go::msg::dds_::WirelessController_ wireless_controller_{};

    ChannelPublisherPtr<unitree_go::msg::dds_::LowState_> low_state_go_puber_;
    ChannelPublisherPtr<unitree_hg::msg::dds_::LowState_> low_state_hg_puber_;
    ChannelPublisherPtr<unitree_go::msg::dds_::SportModeState_> high_state_puber_;
    ChannelPublisherPtr<unitree_go::msg::dds_::WirelessController_> wireless_controller_puber_;

    ThreadPtr lowStatePuberThreadPtr;
    ThreadPtr HighStatePuberThreadPtr;
    ThreadPtr WirelessControllerPuberThreadPtr;

    xKeySwitchUnion dds_keys_ = {};
    xRockerBtnDataStruct wireless_remote_ = {};

    JoystickId js_id_;
    Joystick *js_ = nullptr;
    int max_value_ = (1 << 15); // 16 bits joystick

    mjData *mj_data_;
    mjModel *mj_model_;

    int num_motor_ = 0;
    int dim_motor_sensor_ = 0;

    int have_imu_ = false;
    int have_frame_sensor_ = false;
    int idl_type_ = 0; // 0: unitree_go, 1: unitree_hg

    // Resolved by semantic name.  The bridge ABI is always twelve Go2 legs,
    // even when the MuJoCo model also exposes RARS01 actuators.
    std::array<int, GO2_LEG_MOTOR_COUNT> leg_actuator_ids_{};
    std::array<int, GO2_LEG_MOTOR_COUNT> leg_pos_sensor_adr_{};
    std::array<int, GO2_LEG_MOTOR_COUNT> leg_vel_sensor_adr_{};
    std::array<int, GO2_LEG_MOTOR_COUNT> leg_force_sensor_adr_{};
    std::array<int, 8> rars01_joint_ids_{};
    int imu_quat_adr_ = -1;
    int imu_gyro_adr_ = -1;
    int imu_acc_adr_ = -1;
    int frame_pos_adr_ = -1;
    int frame_vel_adr_ = -1;

private:
    /**
     * @brief Sample the mapped joystick into the retained 40-byte Go2 remote representation.
     */
    void GetWirelessRemote();
};

#endif
