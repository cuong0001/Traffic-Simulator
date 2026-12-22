#pragma once
// World state as the page wants it. The layout is specs/001-3d-traffic-sandbox/contracts/protocol.md.
#include <string>
#include <vector>

#include "sandbox/place.hpp"
#include "sim_core/scenarios.hpp"
#include "third_party/nlohmann/json.hpp"

namespace sandbox {

using nlohmann::json;

// `side` is -1 for a country that drives on the left. The engine only knows the
// right, so such a world is computed mirrored and turned back here: y, yaw and
// everything else that has a left and a right.
json encode_hello(const std::vector<Preset>& places);
json encode_world(const Place& p, uint32_t epoch);
// What can change about the network. `known`: ribbons below this id are already in `world`.
json encode_roads(const sim::World& w, double side, std::size_t known);
json encode_items(const sim::World& w, double side);
json encode_vehicle(const sim::World& w, const sim::Vehicle& v, double side);
// Corridors for one vehicle, or for all of them when `only` is 0.
json encode_debug(const sim::World& w, uint32_t only, double side);
json encode_signals(const sim::World& w);
json encode_crosswalks(const sim::World& w);
json encode_stats(const sim::World& w);
json encode_errands(const sim::World& w);  // rolling figures, places and rescues under way
std::string encode_snapshot(const sim::World& w, uint32_t epoch, double physics_ms, double side);

}  // namespace sandbox
