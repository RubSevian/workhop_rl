/**
 * @file go2_motion_mode.hpp
 * @brief Go2 motion mode interfaces, state and value helpers.
 */
#pragma once

#include <string>
#include "sport_mode_status.hpp"

// This helper intentionally uses only the Unitree SDK2 robot_state service.
// It never publishes LowCmd. Release changes robot ownership; commissioning only.
namespace go2_motion_mode {

/**
 * @brief Result state and value representation used by this component.
 */
struct Result {
  bool ok{false};
  bool sport_mode_active{false};
  std::string message;
  sim2real::SportMode state{sim2real::SportMode::UNKNOWN};
};

// Query the controller's service table.  A successful result with
// state == RELEASED proves only that service observation, not actuator readiness.
/**
 * @brief Query the controller's service table.
 *
 * @details Query the controller's service table.  A successful result with state == RELEASED proves
 *   only that service observation, not actuator readiness.
 * @param[in] network_interface Network interface text used by this operation.
 * @return The result of `QuerySportModeWithClient(client)`.
 */
Result QuerySportMode(const std::string& network_interface);

// Disable the Unitree sport_mode service when it is active, then verify the
// state by querying the service table again.  No motor command is sent.
/**
 * @brief Disable the Unitree sport_mode service when it is active, then verify the state by
 *   querying the service table again.
 *
 * @details Disable the Unitree sport_mode service when it is active, then verify the state by
 *   querying the service table again.  No motor command is sent.
 * @param[in] network_interface Network interface text used by this operation.
 * @return The `Result` result computed from the accepted input values.
 */
Result ReleaseSportMode(const std::string& network_interface);

// Caller must hold the same output lease as the LowCmd owner, after stop confirmation.
/**
 * @brief Caller must hold the same output lease as the LowCmd owner, after stop confirmation.
 * @param[in] network_interface Network interface text used by this operation.
 * @return The `Result` result computed from the accepted input values.
 */
Result EnableSportMode(const std::string& network_interface);

// SDK-only, persistent stdin/stdout session. Commands are STATUS or RELEASE;
// no motor output and no enable operation are exposed by this protocol.
/**
 * @brief SDK-only, persistent stdin/stdout session.
 *
 * @details SDK-only, persistent stdin/stdout session. Commands are STATUS or RELEASE; no motor
 *   output and no enable operation are exposed by this protocol.
 * @param[in] network_interface Network interface text used by this operation.
 * @param[in] config_path Config path text used by this operation.
 * @return The `int` result computed from the accepted input values.
 */
int RunSession(const std::string& network_interface,const std::string& config_path);

}  // namespace go2_motion_mode
