/**
 * @file optional_yaml_scalar.hpp
 * @brief Optional yaml scalar interfaces, state and value helpers.
 */
#pragma once
#include <optional>
#include <yaml-cpp/yaml.h>

namespace sim2real {
// Emit scalar/null directly: inserting a Node into an active emitter can
// disrupt the surrounding map on the deployed yaml-cpp version.
/**
 * @brief Optional yaml scalar state and value representation used by this component.
 */
struct OptionalYamlScalar { std::optional<double> value; };
/**
 * @brief Apply the declared << operator to this value type.
 * @param out Out value in the representation given by `YAML::Emitter& out`.
 * @param[in] scalar Scalar exposing `value`.
 * @return Current `out` value.
 */
inline YAML::Emitter& operator<<(YAML::Emitter& out, const OptionalYamlScalar& scalar) {
  if (scalar.value) out << *scalar.value;
  else out << YAML::Null;
  return out;
}
}
