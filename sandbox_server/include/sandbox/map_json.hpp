#pragma once
// DynamicMapSpec (docs: OSM_SANDBOX_PLAN.md) as JSON. Shared by the server and the
// QA suite, so tests read exactly what the browser sends.
#include <string>

#include "sim_core/map_import.hpp"
#include "third_party/nlohmann/json.hpp"

namespace sandbox {

// Throws sim::MapError when the document cannot be a map. Numbers are checked:
// this input comes from files and from the network.
sim::MapSpec parse_map(const nlohmann::json& doc);
nlohmann::json load_json(const std::string& path);

}  // namespace sandbox
