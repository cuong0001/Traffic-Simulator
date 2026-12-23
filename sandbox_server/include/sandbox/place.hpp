#pragma once
// Real places: the ready-made ones, files the player saved, and the edits that go
// with them.
#include <string>
#include <vector>

#include "sim_core/map_import.hpp"
#include "third_party/nlohmann/json.hpp"

namespace sandbox {

struct Preset { std::string id, file, name, blurb; double lat = 0, lon = 0, radius = 0; };

// The maps in <data>/osm, in the order the picker shows them. Missing files are left out.
std::vector<Preset> list_presets(const std::string& data);

// What the session shows: a world, and where it came from.
struct Place {
    sim::Scenario scene;
    nlohmann::json spec;  // null for a built-in scenario
    double side = 1;      // -1: the country drives on the left, so the world is seen mirrored
    int skipped = 0;      // saved edits that no longer fit
    std::vector<std::string> notes;  // what was built differently from the map
};

// `doc` is a DynamicMapSpec, or a file made by save_place(). Throws when it cannot be used.
Place open_place(const nlohmann::json& doc, const std::string& id = "");
// Everything needed to get back here: the map (or the scenario's name) and all edits.
nlohmann::json save_place(const Place& p);

}  // namespace sandbox
