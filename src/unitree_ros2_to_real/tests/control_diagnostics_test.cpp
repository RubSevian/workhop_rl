/**
 * @file control_diagnostics_test.cpp
 * @brief Control diagnostics test assertion fixtures and regression contracts.
 */
#include "control_diagnostics.hpp"
#include <cassert>

/**
 * @brief Run the assertions and fixtures for control diagnostics contracts.
 * @return Process exit status: zero for normal completion, otherwise the implemented failure code.
 */
int main() {
  static_assert(sim2real::ControlDiagnostics::capacity >= 169, "full compute probe status must fit");
  sim2real::ControlDiagnostics snapshot;
  std::string fault = "quote: \"x\"\nline";
  std::array<float,12> pose{}; pose[3] = 1.25F;
  snapshot.Add("fault", fault);
  snapshot.Add("custom_leg_output", "ON");
  snapshot.Add("output_enabled", false);
  snapshot.Add("packets", uint64_t(123));
  snapshot.Add("pose", pose);
  snapshot.Add("limits", std::array<double,3>{.2,.1,.1});
  snapshot.Add("blockers", std::vector<std::string>{"one","two"});
  const std::vector<std::string> warnings = {
    "PERCEPTION_UNAVAILABLE:future_manipulation_blocked", "ON", "false", "1e-06", "quote: \"x\"\nline"};
  snapshot.Add("phase_warnings", warnings);
  auto capabilities = sim2real::OperationCapabilities{};
  capabilities.physical_leg_output = true;
  snapshot.Add("capabilities", capabilities);
  fault.clear(); pose[3] = -99; // Live data must not change a captured status.
  const auto wire = snapshot.Serialize();
  auto parsed = YAML::Load(wire);
  assert(parsed["fault"].as<std::string>() == "quote: \"x\"\nline");
  assert(parsed["custom_leg_output"].as<std::string>() == "ON");
  assert(!parsed["output_enabled"].as<bool>());
  assert(parsed["packets"].as<uint64_t>() == 123);
  assert(parsed["pose"][3].as<float>() == 1.25F);
  assert(parsed["capabilities"]["leg_output"].as<bool>());
  assert(parsed["blockers"].size() == 2);
  assert(parsed["phase_warnings"].as<std::vector<std::string>>() == warnings);
  assert(wire.find("\"PERCEPTION_UNAVAILABLE:future_manipulation_blocked\"") != std::string::npos);
  assert(wire.find("\"ON\", \"false\", \"1e-06\"") != std::string::npos);
  sim2real::ControlDiagnostics full;
  for (size_t i=0; i<sim2real::ControlDiagnostics::capacity; ++i) full.Add("x", i);
  bool bounded = false;
  try { full.Add("overflow", true); } catch (const std::length_error&) { bounded = true; }
  assert(bounded);
}
