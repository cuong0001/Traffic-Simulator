# Tasks: Real-World Map Sandbox

**Input**: [spec.md](spec.md), [plan.md](plan.md), [OSM_SANDBOX_PLAN.md](../../OSM_SANDBOX_PLAN.md)

**Tests**: Requested by the brief: six `test_osm_*` in the QA suite, and browser tests for the new screens.

## Phase 1: Foundations

- [X] T101 Audit engine, server and client; write `OSM_SANDBOX_PLAN.md`
- [X] T102 Index crosswalks, bus stops and obstacles by edge in `sim_core/src/world.cpp`
- [X] T103 Append-only edges, `flow` and reversed twins (`Edge.rev`) in `sim_core/src/network.cpp`
- [X] T104 Junction wiring from the angle of each arm in `sim_core/src/wiring.cpp`
- [X] T105 Adjustable message size in `cpp_backend/include/server/WebSocketServer.hpp`

## Phase 2: User Story 1 - Drive traffic through a real place (P1)

**Independent Test**: `build/qa_simulation_suite osm_import` and `osm_zero`

- [X] T106 [US1] Graph clean-up and clipping in `sim_core/src/import_graph.cpp`
- [X] T107 [US1] Streets, junctions, portals, bridges and signals in `sim_core/src/import.cpp`
- [X] T108 [US1] Map format in `sandbox_server/src/map_json.cpp`, presets and saved files in `place.cpp`
- [X] T109 [P] [US1] Projection, conversion, download and cache in `web_3d/osm/`
- [X] T110 [US1] Presets for Ho Chi Minh City, Tokyo and Berlin in `data/osm/`, made by `tools/osm_preset.mjs`
- [X] T111 [P] [US1] Aerial photo in `web_3d/render_3d/satellite.js`, ground modes in `surfaces.js`
- [X] T112 [P] [US1] Buildings, parks, water and shelters in `web_3d/render_3d/osmcity.js`
- [X] T113 [US1] Map picker in `web_3d/player_ux/mappicker.js`
- [X] T114 [US1] Intensity and regional mix in `sim_core/src/world.cpp` and `web_3d/player_ux/hud.js`

## Phase 3: User Story 2 - Operate on the roads (P1)

**Independent Test**: `build/qa_simulation_suite osm_road_surgery`

- [X] T115 [US2] Direction, lanes, speed, lights, turn bans, undo in `sim_core/src/surgery.cpp`
- [X] T116 [US2] `road`, `lane`, `junction` and `roads` messages in `sandbox_server/`
- [X] T117 [US2] Road and junction cards in `web_3d/player_ux/roadcard.js`

## Phase 4: User Story 3 - Measure the change (P1)

- [X] T118 [US3] 30 s averages in `sim_core/src/world.cpp`, baseline in `web_3d/player_ux/baseline.js`

## Phase 5: User Story 4 - Give traffic a purpose (P2)

**Independent Test**: `build/qa_simulation_suite osm_magnet` and `osm_emergency`

- [X] T119 [US4] Route tables, magnets and rescue calls in `sim_core/src/errands.cpp`
- [X] T120 [US4] Magnet and emergency tools, route ribbon, call card in `web_3d/player_ux/` and `render_3d/overlays.js`

## Phase 6: User Story 5 - Keep one's bearings (P2)

- [X] T121 [US5] Mini-map in `web_3d/player_ux/minimap.js`
- [X] T122 [US5] Tool dock with icons, one-line hints and one key table in `web_3d/player_ux/`

## Phase 7: Polish

- [X] T123 Six `test_osm_*` in `tests/qa_simulation_suite.cpp`
- [X] T124 [P] `tests/client/osm.test.mjs`, `server_osm.test.mjs`, `browser_osm.test.mjs`
- [X] T125 Look at every screen in a real browser and fix what is wrong
- [X] T126 Long runs over many random seeds; fix what makes traffic stand still
- [X] T127 README, protocol, plans
- [X] T128 Final run of the QA suite, client tests, classic suites and `run.bat`

## Phase 8: Roundabouts without gridlock

**Independent Test**: `build/qa_simulation_suite roundabout_no_gridlock`

- [X] T129 Turn-taking on rings in `sim_core/src/circles.cpp`
- [X] T130 Arms, ring and side-by-side carriageways without overlaps in `sim_core/src/import.cpp` and `wiring.cpp`
- [X] T131 `test_roundabout_no_gridlock` with the map in `tests/data/cong_hoa.json`

## Phase 9: Shorter queues in the side streets

**Independent Test**: `build/qa_simulation_suite side_streets`

- [X] T132 Leaving a ring behind somebody instead of another lap, in `sim_core/src/circles.cpp` and `lateral.cpp`
- [X] T133 Room in the street ahead and order of turns in `sim_core/src/junctions.cpp`
- [X] T134 Early end of stand-offs in `sim_core/src/world.cpp` and `motion.cpp`
- [X] T135 Junction paths clear of oncoming lanes in `sim_core/src/wiring.cpp`
- [X] T136 `test_side_streets_get_their_turn`, which fails on the engine before this phase
- [X] T137 A turn that is of no use is not asked for again at once, in `sim_core/src/junctions.cpp`; `test_turns_are_kept`

## Dependencies

Phase 1 blocks everything. US2, US4 and US5 can be tried on the built-in scenarios without US1.
US3 needs nothing but a running engine.
