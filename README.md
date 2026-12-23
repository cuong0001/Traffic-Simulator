# Traffic Simulator

This project is a part of the CSC10003 - Object-Oriented Programming course at
VNUHCM - University of Science. It simulates urban traffic in real life: a
C++ backend runs a graph-based road network with routing, moving vehicles,
traffic lights and dynamic events; a browser frontend polls it and draws the
city live. Real cities can be imported straight from OpenStreetMap, complete
with their own traffic signals, and the last 24h of simulated traffic can be
scrubbed back through at any time without pausing the live simulation.

It comes as two programs in one repository:

- **The 3D sandbox**: a city you fly through, where vehicles have real width,
  share lanes, squeeze past each other and never overlap. Pick any place on
  Earth by drawing a circle on a map, or one of seven built scenarios; then
  change its roads while traffic runs and see what that does to the numbers.
- **The classic 2D simulator**: a map viewer with OpenStreetMap import, live map
  editing, 24 hours of history and the routing comparison.

Each has its own OpenStreetMap import and its own map files.

## Quick start

On Windows, one command builds and starts the 3D sandbox and opens the browser:

```
run.bat
```

| Command | What it does |
|---|---|
| `run.bat highway` | Start in a given scenario or place, such as `osm_shibuya` |
| `run.bat test` | Run the headless QA suite, about 4 minutes |
| `run.bat classic [map.geojson] [port]` | Start the classic 2D simulator |
| `run.bat rebuild` | Wipe `build\` first, then build and start |

By hand:

```
cmake -S . -B build -G Ninja
cmake --build build
build/traffic_sandbox
```

`traffic_sandbox` takes `--port N`, `--scenario id` and `--no-open`. Without a
port it uses 8080, or the next free one up to 8089.

It needs CMake 3.16 or later, a C++20 compiler and a browser with WebGL 2.
Three.js is in the repository, so building and the bundled places need no
internet. Picking other places does: see [Real places](#real-places). The sandbox
has been built and tested on Windows with MinGW-w64 only. It accepts connections
from this computer only.

# The 3D sandbox

## Controls

`H` shows this list in the program.

| | Key | Action |
|---|---|---|
| Fly | `W` `A` `S` `D` or arrows | Move where you look |
| | `Space` or `E` / `C` or `Q` | Up / down |
| | `Shift` | Three times as fast |
| | Mouse wheel | Fly speed, 3 to 80 m/s |
| | Right drag | Look around |
| | `V` or middle click | Mouse look on and off |
| Cameras | `Tab` | Free flight or tactical orbit |
| | `F` | Chase the selected vehicle |
| | `P` | Driver's seat |
| | `F1` or `Home` | Overview, then street view, then hero view |
| Tools | `1` to `7` | Drop a motorbike, car, van, bus, truck, ambulance or police car |
| | `Z` `J` | Spawn zone, destination |
| | `O` `I` `T` | Cones, barriers, breakdown |
| | `L` `U` | Road edit, emergency call |
| | `Esc` / `Del` | Back to selecting / delete the selection |
| | `Ctrl+Z` / `Ctrl+Y` | Undo / redo any change to the street |
| Time | `K` / `.` | Pause / one step of 1/60 s |
| | `[` and `]` | Slower and faster, 0.25x to 8x |
| | `R` / `X` | Restart the scenario / remove all vehicles |
| Views | `M` | Ground of a real place: drawn, photo with asphalt, photo only |
| | `B` | Buildings: solid, see-through, hidden |
| | `N` | Mini-map on and off |
| | `G` | Colour vehicles by speed |
| | `F3` | Physics debugger |

In orbit, right drag turns, left drag moves the map and the wheel zooms to the
cursor. `Ctrl` also descends, but only in full screen (`F11`): in a normal tab,
`Ctrl+W` closes the tab and a page cannot prevent it.

## Real places

**Pick Real-World Map** opens a world map. Search for a place or type coordinates,
drag a circle of 150 to 600 m, and press **Build this place**. The page then
downloads the streets and buildings from OpenStreetMap, joins an aerial photo for
the ground, and starts traffic at once. It can be cancelled at any step. If the
public map servers are busy, it tries the next of four and says so.

Three places are bundled and open without internet, on drawn ground:

| Id | Place | What to watch |
|---|---|---|
| `osm_hcmc` | Turtle Lake Roundabout, Ho Chi Minh City | A three-lane roundabout, mostly motorbikes |
| `osm_shibuya` | Shibuya Crossing, Tokyo | Signals close together; traffic keeps left |
| `osm_berlin` | Ernst-Reuter-Platz, Berlin | A wide roundabout with lights, fed by five main roads |

The save button writes the place with all your changes to one `.json` file. Load
it with the button beside it or drop it on the page.

Map data is © OpenStreetMap contributors. Aerial photos come from Esri, are loaded
when needed and are not part of this repository. The browser contacts these
services only when you use the picker or open a real place.

## Tools

Every placement tool shows its result on the road first: green fits, red does not.

- **Select**: click a vehicle for its speed, what it is reacting to and the
  distance to it; ride along, break it down, boost or delete it. Click a traffic
  light to change its times, skip to the next phase or hold a green.
- **Spawn zone**: drag along a road, then set vehicles per minute and the mix of
  types. A vehicle only appears where there is room for it.
- **Destination** (Magnet): drag along a road to paint a stadium, school, mall or
  office. A share of all trips stops there; set how many and for how long.
- **Road Edit**: click a street to turn it round, make it one-way, close lanes or
  change its limit. Click a junction to swap lights for yield signs, change green
  times or forbid turns. Traffic already there leaves normally and new traffic
  finds another way.
- **Emergency**: click a start and a destination to send an ambulance or a police
  car. The card shows time and distance until it arrives.
- **Cones and barriers**: click for one, drag for a row. Traffic steers round them.
- **Breakdown**: click a vehicle to stop it dead, click again to send it on.
- **Conditions**: day, sunset or night; dry or rain, which lengthens braking
  distances; how busy it is, the regional mix of vehicles, aggressiveness and lane
  discipline. "Hard impacts
  leave wrecks" turns a hard hit into a blocked road until a tow truck clears it.

**Pin Baseline** keeps the speed, trips per minute, delay and congestion of the last
30 seconds. Change something, and each number shows how far it has moved.

## Scenarios

| Id | Scenario | What to watch |
|---|---|---|
| `rush_hour` | Rush Hour Intersection | Three lanes a side, protected lefts, scooters gathering at the front on red |
| `highway` | Highway Zipper Merge | Three lanes into two at road works; the shockwave travels backwards |
| `roundabout` | Urban Roundabout | Two circulating lanes; entries give way |
| `boulevard` | Metropolis Boulevard | Mostly motorbikes, filtering past cars and stopping buses |
| `emergency` | Emergency Corridor | Ambulances part a queue behind a broken-down truck |
| `t_junction` | T-Junction and Crosswalk | A side road waiting for gaps, and a zebra crossing |
| `sandbox` | Open Sandbox | Nine signalled junctions with light traffic, for building your own |

## How it works

```
sim_core/          The engine: C++20, no graphics, network, files or clock.
                   The same scenario and seed always give the same result.
sandbox_server/    Runs the engine at 60 steps a second and streams it to the
                   browser over a WebSocket.
web_3d/render_3d/  Three.js scene. Every model and texture is made in code.
web_3d/player_ux/  Cameras, keys, tools, panels, map picker and mini-map.
web_3d/osm/        Download and conversion of OpenStreetMap data.
data/osm/          The bundled places, made with tools/osm_preset.mjs.
tests/qa_simulation_suite.cpp, tests/client/
specs/             Specification, plan, decisions and the network protocol.
```

- **Position is continuous.** A vehicle is somewhere along and across the road,
  not in a lane slot. Lane paint is a preference that `Lane discipline` scales.
- **Vehicles see shapes.** Each one looks along the strip of road its own body
  will sweep and reacts to the first thing in it: a queue, a crossing vehicle, a
  cone or a bus pulling out.
- **Junctions are reserved by area.** Two paths that cross cannot be granted for
  the same moment.
- **Roundabouts never wait.** Traffic on the ring does not stop for those who want
  in. Places on the ring are limited and go to whoever has waited longest. A driver
  with somebody beside them at the exit eases off and slips in behind; if that is
  not possible they go round once more, and are let out first next time. If the
  street behind the exit is jammed, they take another one.
- **Drivers keep junctions clear and sort out stand-offs.** Nobody drives into a
  junction without room for the whole vehicle beyond it. Whoever has queued longest
  goes first where there are no lights. Two who stand in each other's way notice
  within seconds: the one who is less far in rolls back, the other goes.
- **Overlap is refused, not repaired.** Before a vehicle moves, its new outline is
  checked against every solid body near it. If the move would touch one, the
  vehicle makes a shorter move or stays put. The debugger counts how often this
  happens.

The reasoning is in [research.md](specs/001-3d-traffic-sandbox/research.md), the
messages between server and browser in
[protocol.md](specs/001-3d-traffic-sandbox/contracts/protocol.md).

## Testing the sandbox

```
build/qa_simulation_suite                    # all of it, about 10 minutes
build/qa_simulation_suite performance        # tests whose name contains the word
```

It needs no window or browser, and returns a non-zero exit code if anything
fails. It checks for overlaps by comparing every pair of vehicles itself, without
using the engine's own search, and first proves that it can find overlaps planted
on purpose.

| Test | Passes when |
|---|---|
| `test_zero_overlap_all_scenarios` | No overlap in 10,000 steps of each scenario under normal, heavy and extreme traffic |
| `test_numerical_stability` | No invalid number, and no vehicle moves further in a step than its speed allows |
| `test_performance_budget` | With 300 or more vehicles a step takes under 4 ms on average |
| `test_intersection_throughput_no_deadlock` | Every junction keeps completing trips under heavy traffic |
| `test_sublane_multi_vehicle_width` | Several vehicles really do share the width of a road |
| `test_obstacle_lateral_avoidance` | Traffic passes a partly blocked road |
| `test_spawn_zone_safety` | Nothing is ever created on top of something else |
| `test_osm_import_graph_sanity` | Every imported street is usable and leads to a way out, and no turn leads through a third street |
| `test_osm_zero_overlap_all_presets` | No overlap in 10,000 steps of each bundled place at rush hour |
| `test_roundabout_no_gridlock` | A small roundabout with eleven ways in and no lights keeps moving at up to twice the traffic it can take, and a packed ring empties |
| `test_side_streets_get_their_turn` | At the same roundabout, 99 % of the vehicles never stand for more than 4 minutes at a stretch, and nobody stands on the ring for more than 90 s |
| `test_turns_are_kept` | No standing vehicle is given its turn, and loses it again, more than 15 times within 10 s |
| `test_osm_road_surgery_safety` | No overlap or jump while streets, lanes and lights change under traffic |
| `test_osm_magnet_od_routing` | Vehicles visit a destination and traffic keeps flowing |
| `test_osm_emergency_dispatch` | An ambulance reaches its target and others make way |
| `test_osm_performance_budget` | A step of a 350 m place with 300 or more vehicles takes under 4 ms on average |

Four more cover the overlap checker itself, the emergency corridor, undo and redo,
and determinism.

The browser side has its own tests, including one set that plays the program in a
real Chrome with real mouse and key events. They need Node 22 or later:

```
npm install --prefix tests/client            # once
node --test "tests/client/*.test.mjs"
```

## Limits of the sandbox

- A place is a circle of at most 600 m. Turn restrictions in OpenStreetMap are not
  read; forbid turns by hand where it matters.
- Lights on real roundabouts are timed by the importer, not by the city's plan. On
  a ring of less than 250 m they are left out, because the queue at a red light
  would reach back to the entry before it. Click a junction to switch them on.
- A roundabout that gets more traffic than it can pass keeps moving, but queues
  grow in the streets that lead to it. A few vehicles there stand for three to five
  minutes.
- Close-up aerial photos do not exist everywhere. A coarser one, or a street map,
  is used instead.
- Pedestrians are drawn, not simulated: a crosswalk stops traffic on a fixed
  cycle, and the people on it follow that cycle.
- Under extreme demand a vehicle can wait a long time: up to about a minute in the
  built-in scenarios at double demand, and up to three minutes in Shibuya at rush
  hour, where more traffic arrives than the junctions can pass.
- The engine runs on one core. On the development laptop a step with about 350
  vehicles takes 1.6 ms on average, out of the 16.7 ms available. Single steps
  took up to 9 ms.

# The classic 2D simulator

## What's here

```
cpp_backend/
  include/, src/
    core/        Graph, Intersection, Road, Building, TrafficLight, Zone --
                 the road network itself.
    vehicles/    Vehicle (abstract) and the four concrete types
                 (Car/Bus/EmergencyVehicle/Motorbike) + VehicleFactory.
    routing/     PathFinding (Strategy interface) and its three
                 implementations: BFS, Dijkstra, AStar.
    events/      TrafficEvent (abstract) and its four concrete kinds
                 (congestion, accident, closure, broken light).
    simulation/  TrafficSimulator (the tick loop + live map editing +
                 state serialization; a Singleton) and TrafficController
                 (owns events, the Observer Subject vehicles attach to).
    utils/       MapLoader (GeoJSON <-> graph), StatisticsManager, a small
                 hand-rolled JSON writer.
    server/      A small dependency-free HTTP server exposing the REST API
                 and serving the static frontend.
  src/main.cpp   Entry point: loads a map, starts the tick thread and the
                 HTTP server.

web_frontend/    Static HTML/CSS/JS viewer + control panel. Polls the
                 backend's REST API and renders the city on a canvas.

data/maps/       GeoJSON road networks (small_map.geojson is the default).

tests/           unit_tests/, edge_cases/, stress_tests/ -- see "Testing the
                 classic simulator" below.

docs/            Mostly working notes and PR/plan documents, local to
                 whoever wrote them and not tracked in git -- except a
                 handful of tracked deliverables: architecture.md,
                 experiments.md/experiments_report.md, and tutorial.md
                 (see below).
```

See [docs/tutorial.md](docs/tutorial.md) for a walkthrough of the running
app: every menu, the live map editing tools, incidents, importing a city
from OpenStreetMap, and scrubbing back through traffic history.

See [docs/architecture.md](docs/architecture.md) for the class diagram and a
longer description of how the pieces fit together, and which design pattern
each one demonstrates.

See [docs/experiments_report.md](docs/experiments_report.md) for the routing
benchmark results and conclusions.

## Building and running the classic simulator

Needs CMake (>= 3.16) and a C++20 compiler. On Windows, Ninja + MinGW-w64;
on Linux/macOS, any recent GCC/Clang works the same way.

```
cmake -S . -B build -G Ninja
cmake --build build
build/traffic_simulator data/maps/small_map.geojson 8080
```

(On Windows that last line is `build\traffic_simulator.exe ...`;
`run.bat classic` in the repo root does all three steps in one go and opens a
browser.)

Then open **http://localhost:8080** — vehicles should be moving within a
second or two, signals cycling, and the menu bar in the top-left opens the
control sidebar (spawn vehicles, trigger events, edit the map live, save/load
a city).

`traffic_simulator [map.geojson] [port]` — both arguments are optional and
default to `data/maps/small_map.geojson` and `8080`.

## The REST API

Everything the frontend does goes through `GET`/`POST` endpoints under
`/api/...` — map data, live simulation state (JSON and a compact binary
form), playback control (pause/resume/speed), spawning and removing
vehicles, triggering traffic events, live map editing (add/remove a
road, junction or building; save/load the whole map), and querying the
last 24h of traffic history for playback (`/api/history/range`,
`/api/history/at`). `main.cpp` is the single place that lists them;
`web_frontend/js/api.js` is the client-side wrapper around the same list.

## Testing the classic simulator

```
cmake --build build --target test_simulation_unit   # or any other test_* target
build/test_simulation_unit
```

(Run from the repo root — several tests resolve `data/maps/...` as a
relative path.) Three tiers, under `tests/`:

- **`unit_tests/`** — one executable per subsystem (`test_pathfinder`,
  `test_vehicle`, `test_maploader`, `test_simulation`, `test_signals`,
  `test_trafficevent`, `test_statistics`, `test_history`, plus a dedicated
  `test_gridlock_stress` for four-way unsignalized junctions).
- **`edge_cases/`** — invalid map files, disconnected graphs, unreachable
  destinations, empty graphs.
- **`stress_tests/`** — larger networks, many vehicles.

`CMakeLists.txt` registers one executable per test file; `cmake --build
build` builds all of them alongside the simulator.

## Limitations and future work

These describe the classic simulator. The first two are what the 3D sandbox was
written to solve; it does so in a new engine, and the classic one is unchanged.

**Vehicles are locked to discrete lanes.** Movement is along a fixed lane
index (`kLaneWidth = 3.5m`), not a continuous 2D surface — real traffic,
motorbikes especially, weaves and squeezes through gaps a lane-locked model
cannot represent at all. A continuous lateral-position model (real sub-lane
offsets, overtaking within a lane) is the natural next step, and would also
let the four vehicle types differ in width rather than only in length.

**Vehicles still visibly overlap at junctions.** Measuring the drawn
sprites as oriented boxes at 600 vehicles finds overlaps throughout a run,
worst penetration around 1.7 world units. It is not a sprite-scaling
problem — a drawn car is 1.18 world units wide against a 1.5-unit lane, so
sprites do fit inside their own lane, and same-lane longitudinal spacing is
separately enforced (below). The overlaps are overwhelmingly between
vehicles on *different roads*: two approaches meeting inside a junction
box. `JunctionArbiter` decides right of way and refuses to let a vehicle
enter a junction whose exit is blocked, but it arbitrates on arrival
*timing* rather than on the physical area a vehicle sweeps through the
junction, so two vehicles crossing on paths that intersect can be inside
the box at the same instant. Fixing it properly means giving the junction a
real occupancy model — reserving the swept area rather than the node — and
is a genuine piece of work, not a constant to retune.

*Longitudinal* spacing within a lane is separately enforced, at all three
points a vehicle's position can change discontinuously: same-lane following
and road handovers (`gap_between()` and `entry_slot_free()`), and lane
changes (`solve_lane_changes()`'s slot check). That last one was added
late, after sampling turned up 306 same-lane overlaps in 90 seconds, the
worst a full car length deep. The cause was a blind spot rather than a
missing check: `accel_in_lane()` only looks at vehicles strictly *ahead*
and `follower_in_lane()` only strictly *behind*, so a vehicle at exactly
the same position in the target lane — two cars side by side, which is
precisely what a queue at a stop line produces — was invisible to both, and
MOBIL read the lane as empty. Fixed by checking absolute distance, the same
way `entry_slot_free()` already did: **306 same-lane overlaps → 0** under
identical conditions. That fix is real, but it addresses only same-lane
spacing and does not touch the rendering-scale problem above.

**Deadlocks are recovered from, not prevented.** `solve_gridlock()`,
`break_cycles()` and `rescue_to()` (which teleports a hopelessly stuck
vehicle forward along its route) detect and break jams after they form. The
existence of dedicated relief machinery is itself the honest signal that the
underlying right-of-way model doesn't guarantee deadlock-free traffic on its
own. Congestion still builds under heavy load, which is realistic; genuine
deadlock is rarer but is handled reactively.

**The simulation doesn't scale to an arbitrarily large city or fleet.**
The whole tick loop runs on one background thread — physics, routing and
(now) history capture for every vehicle, every tick, on a single core, with
no parallelism across vehicles or map regions. Two costs grow with scale in
particular: routing (`Dijkstra`/`BFS` explore ~1300-1400 nodes per
recompute on this project's own OSM extract, `A*` ~500-600 — see
[docs/experiments_report.md](docs/experiments_report.md) — and every
reroute pays that cost again), and playback history, which captures every
vehicle's full state once per real second regardless of fleet size (road
congestion is delta-encoded; vehicles currently are not). Comfortable in
testing up to a few hundred vehicles on a real OSM-imported district; a
whole-city import with thousands of concurrent vehicles would need
sharding the tick loop across threads/regions, delta-encoding vehicles the
way roads already are in history capture, and likely a coarser routing
strategy (contraction hierarchies or similar) in place of plain
Dijkstra/A*/BFS over the full graph.
