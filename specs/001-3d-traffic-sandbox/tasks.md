# Tasks: 3D Urban Traffic Sandbox

**Input**: Design documents from `specs/001-3d-traffic-sandbox/`

**Tests**: Requested by the specification (FR-022, FR-023).

## Phase 1: Setup

- [X] T001 Add `sim_core`, `sandbox_server` and QA targets to `CMakeLists.txt`, static MinGW runtime
- [X] T002 [P] Vendor three.js and its licence into `web_3d/vendor/`

## Phase 2: Foundational

- [X] T003 Vectors, oriented boxes, SAT with MTV and RNG in `sim_core/include/sim_core/math.hpp`
- [X] T004 Spines, edges (data-model.md `Edge.spine`, `Edge.limits`), links and conflict zones in `sim_core/src/network.cpp`
- [X] T005 [P] Spatial hash in `sim_core/include/sim_core/spatial_hash.hpp`
- [X] T006 [P] Class table and vehicle state (data-model.md `Vehicle.edge`, `Vehicle.v`) in `sim_core/include/sim_core/vehicle.hpp`

## Phase 3: User Story 1 - Traffic that never clips (P1) MVP

**Independent Test**: `build/qa_simulation_suite`

- [X] T007 [US1] QA suite with a brute-force overlap checker and its must-fail self-test in `tests/qa_simulation_suite.cpp`
- [X] T008 [US1] Path stations, corridor perception and IDM in `sim_core/src/perception.cpp`
- [X] T009 [US1] Lateral planner: gap seeking, lane cost, repulsion, route alignment in `sim_core/src/lateral.cpp`
- [X] T010 [US1] Junction grants, signals, crosswalks and pre-emption in `sim_core/src/junctions.cpp`
- [X] T011 [US1] Bicycle integration and the commit gate (data-model.md `Vehicle.heading_err`) in `sim_core/src/motion.cpp`
- [X] T012 [US1] Spawning, zones, obstacles, undo, incidents and watchdogs in `sim_core/src/world.cpp`

## Phase 4: User Story 3 - Scenarios (P2)

- [X] T013 [US3] Junction and roundabout builders and seven scenarios in `sim_core/src/scenarios.cpp`
- [X] T014 [US3] Tune until the QA suite is green without relaxing an assertion

## Phase 5: User Story 2 - Fly through the city (P1)

- [X] T015 [US2] WebSocket upgrade, loopback bind and origin check in `cpp_backend/src/server/`
- [X] T016 [US2] Step loop, commands and encoders per `contracts/protocol.md` in `sandbox_server/`
- [X] T017 [P] [US2] Procedural vehicle meshes and instancing in `web_3d/render_3d/vehicles.js`
- [X] T018 [P] [US2] Roads, markings, signals, city and sky in `web_3d/render_3d/`
- [X] T019 [US2] Snapshot decoding and interpolation in `web_3d/render_3d/stream.js`
- [X] T020 [US2] Four camera modes and bookmarks in `web_3d/player_ux/cameras.js`
- [X] T021 [US2] One binding table with focus and blur handling in `web_3d/player_ux/input.js`

## Phase 6: User Story 4 - Tools (P2)

- [X] T022 [US4] Road picking, ghosts and the five tools in `web_3d/player_ux/tools.js`
- [X] T023 [US4] HUD, zone card, signal card, settings and cheatsheet in `web_3d/player_ux/hud.js`

## Phase 7: User Story 5 - Debugger (P3)

- [X] T024 [US5] Debug overlay in `web_3d/render_3d/debug.js`

## Phase 8: Polish

- [X] T025 [P] Client tests in `tests/client/`
- [X] T026 Drive every mode and tool in a real browser and fix what is wrong
- [X] T027 `README.md`, `OVERHAUL_PLAN.md`, `run.bat`
- [X] T028 Final run of the QA suite, client tests and classic suites

## Dependencies

Phase 2 blocks everything. US1 needs the scenario builders of T013 for its full test, so T007 to T014
are developed together. US2 needs a running engine. US4 and US5 need US2.

Parallel: T005 with T006; T017 with T018.
