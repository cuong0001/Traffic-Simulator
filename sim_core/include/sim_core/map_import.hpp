#pragma once
// From a slice of OpenStreetMap to a road network that traffic can use.
//
// The caller has already turned the source into metres around the centre of the
// circle (x east, y north). JSON and files are not this library's business.
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

#include "sim_core/scenarios.hpp"

namespace sim {

struct MapWay {
    std::string kind, name;             // motorway ... living_street
    bool link = false, oneway = false, roundabout = false;
    int lanes = 0, fwd = 0, bwd = 0;    // 0: not mapped
    double speed = 0, width = 0;        // km/h and m, 0: not mapped
    int level = 0;                      // above or below ground
    std::vector<int64_t> nodes;         // ways that share a node are connected there
    std::vector<Vec2> pts;              // one per node
};

struct MapControl {
    enum Kind : uint8_t { Signals, Crossing, BusStop, GiveWay, Stop } kind = Signals;
    int64_t node = 0;
    Vec2 p;
    bool signals = false;  // a crossing with its own lights
};

struct MapSpec {
    std::string name;
    double radius = 350;
    bool left_hand = false;  // the country drives on the left
    std::vector<MapWay> ways;
    std::vector<MapControl> controls;
};

struct ImportReport {
    int ways = 0, streets = 0, junctions = 0, signals = 0, roundabouts = 0, crossings = 0, bus_stops = 0;
    int entries = 0, exits = 0, turning_loops = 0;
    int merged_points = 0, dropped_stubs = 0, dropped_islands = 0, dropped_oneway_traps = 0, narrowed = 0, folded_slips = 0, dropped_turns = 0;
    std::vector<std::string> notes;  // for the user: what could not be represented
};

struct MapError : std::runtime_error { using std::runtime_error::runtime_error; };

// The engine drives on the right. A left-driving map is mirrored (y -> -y) on the
// way in; whoever shows it mirrors it back. Throws MapError when no traffic could
// run on the result.
Scenario import_map(const MapSpec& spec, uint64_t seed = 1, ImportReport* report = nullptr);

}  // namespace sim
