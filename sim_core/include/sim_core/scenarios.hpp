#pragma once
#include <memory>
#include <string>
#include <vector>

#include "sim_core/world.hpp"

namespace sim {

struct CameraView { double x, y, z, tx, ty, tz; };  // eye and target, world axes

// Scenery the renderer cannot infer from the road network.
struct Prop { std::string kind; double x = 0, y = 0, z = 0, yaw = 0, size = 0; };

struct ScenarioInfo {
    std::string id, name, blurb;
    CameraView overview, street, hero;
};

struct Scenario {
    ScenarioInfo info;
    std::unique_ptr<World> world;
    std::vector<Prop> props;
};

const std::vector<ScenarioInfo>& scenario_list();
// Throws std::invalid_argument for an unknown id.
Scenario make_scenario(const std::string& id, uint64_t seed = 1);

// Named mixes offered by the spawn-zone card.
Mix mix_preset(const std::string& name);

}  // namespace sim
