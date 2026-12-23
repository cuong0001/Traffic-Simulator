#pragma once
// Joining the arms of a junction, whatever their number and angle. Used when a
// map is imported and again when somebody changes a road while traffic runs.
#include <vector>

#include "sim_core/network.hpp"

namespace sim {

struct Movement { int out; Turn turn; int l0, l1, m0; double angle; };

// Which lanes of `in` serve each of `outs`. Turning lanes follow from the angles.
std::vector<Movement> plan_movements(const Network& n, int in, const std::vector<int>& outs);

// Adds the paths from `in` to those of `outs` it is not joined to yet.
// Returns the new connectors.
std::vector<int> wire_approach(Network& n, int j, int in, const std::vector<int>& outs);

// Who goes first without lights: ring over entries, major over yielding approaches,
// through traffic over turns.
void set_priorities(Network& n, int j);

// Moves the stop lines of a junction back until nobody who waits there stands in
// the path of a turning vehicle. Call when all paths are known.
void set_stop_lines(Network& n, int j);

// Narrows the paths that graze oncoming traffic, so that two who meet there on
// the inside lanes can pass each other. Call when all paths are known.
void clear_oncoming(Network& n);

// Phases from the conflict table: approaches that do not cross each other share
// a green, and left turns give way within it. False when nothing conflicts, so
// lights would be pointless. Needs the conflicts to be known.
bool plan_phases(const Network& n, int j, Signal& s);

}  // namespace sim
