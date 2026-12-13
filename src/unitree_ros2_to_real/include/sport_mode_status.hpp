/**
 * @file sport_mode_status.hpp
 * @brief Sport mode status interfaces, state and value helpers.
 */
#pragma once
#include <cstdint>
#include <string_view>
namespace sim2real {
/**
 * @brief Sport mode states and diagnostic values.
 */
enum class SportMode { ACTIVE, RELEASED, UNKNOWN, ERROR };
/**
 * @brief Map the SDK service status fields to a stock-controller ownership state.
 * @param[in] status Status value in the representation given by `int32_t status`.
 * @return The result of
 *   `status==0?SportMode::ACTIVE:status==1?SportMode::RELEASED:SportMode::UNKNOWN`.
 */
inline SportMode InterpretSportServiceStatus(int32_t status) {
 return status==0?SportMode::ACTIVE:status==1?SportMode::RELEASED:SportMode::UNKNOWN;
}
/**
 * @brief Return the stable ACTIVE, RELEASED, ERROR or UNKNOWN Sport-evidence label.
 * @param[in] mode Mode value in the representation given by `SportMode mode`.
 * @return The formatted or selected text value defined by this operation.
 */
inline const char* SportModeName(SportMode mode) {
 switch(mode) {
 case SportMode::ACTIVE:return "SPORT_ACTIVE";
 case SportMode::RELEASED:return "SPORT_RELEASED";
 case SportMode::ERROR:return "SPORT_ERROR";
 default:return "SPORT_UNKNOWN";
 }
}
/**
 * @brief Parse a declared Sport ownership mode without issuing a mode-switch command.
 * @param[in] token Token text used by this operation.
 * @return The `SportMode` result computed from the accepted input values.
 */
inline SportMode ParseSportMode(std::string_view token) {
 if(token=="SPORT_ACTIVE")return SportMode::ACTIVE;
 if(token=="SPORT_RELEASED")return SportMode::RELEASED;
 if(token=="SPORT_ERROR")return SportMode::ERROR;
 return SportMode::UNKNOWN;
}
} // namespace sim2real
