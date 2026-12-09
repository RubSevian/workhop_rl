/**
 * @file system_state.hpp
 * @brief System state interfaces, state and value helpers.
 */
#pragma once
namespace sim2real {
/**
 * @brief System state states and diagnostic values.
 */
enum class SystemState { INIT, STANDBY, TAKEOVER, ACTIVE, CONTROLLED_STOP, SYSTEM_HOLD, EMERGENCY_FAULT };
// First phases retain legacy diagnostic projection only, not a second FSM owner.
/**
 * @brief System phase states and diagnostic values.
 */
enum class SystemPhase { STOCK,DISARMED,TAKEOVER_REQUESTED,PRECHECK,SPORT_RELEASE_REQUIRED,
 SPORT_RELEASE_VERIFIED,LOW_LEVEL_ARMED,HOLD_CURRENT,STAND_TRANSITION,HOLDING,
 RL_ZERO,RL_ACTIVE,CONTROLLED_ABORT,LIE_DOWN_TRANSITION,OUTPUT_STOPPING,RETURN_TO_STOCK,
 FAULT_LATCHED,EMERGENCY_DAMP,
 ARM_RETURN_HOME,ARM_HOME_BLOCKED,ARM_HOME_SETTLE,PD_CAPTURE,LIE_DOWN,LIE_DOWN_VERIFY,LIE_DOWN_BLOCKED,LIE_DOWN_HOLD,LIE_DOWN_OUTPUT_STOPPING,LIE_DOWN_PASSIVE,
 CANCEL_TASKS,PD_HOLD_CONFIRMED,ARM_DISABLE,ARM_DISABLE_BLOCKED };
/**
 * @brief System event states and diagnostic values.
 */
enum class SystemEvent { INITIALIZE, REQUEST_A, REQUEST_X, REQUEST_B, CRITICAL_FAULT, REQUEST_HOLD, REQUEST_STAND, REQUEST_RL, REQUEST_LIE_DOWN, ENABLE_OUTPUT, DISABLE_OUTPUT, RETURN_TO_STOCK, OUTPUT_STOPPED, ADVANCE_PHASE };
/**
 * @brief Return the diagnostic label for the top-level system state.
 * @param[in] state State snapshot consumed or populated by this operation; ownership is determined
 *   by the parameter qualifiers.
 * @return The formatted or selected text value defined by this operation.
 */
const char* SystemStateName(SystemState state);
/**
 * @brief Return the diagnostic label for the detailed system phase.
 * @param[in] phase Phase value in the representation given by `SystemPhase phase`.
 * @return The formatted or selected text value defined by this operation.
 */
const char* SystemPhaseName(SystemPhase phase);
/**
 * @brief System port requests state and value representation used by this component.
 */
struct SystemPortRequests {bool cancel_navigation=false,cancel_manipulation=false,arm_return_home=false,arm_emergency=false,arm_planned_disable=false;};
} // namespace sim2real
