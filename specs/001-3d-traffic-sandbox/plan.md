# Implementation Plan: 3D Urban Traffic Sandbox

**Branch**: `001-3d-traffic-sandbox` | **Date**: 2026-12-22 | **Spec**: [spec.md](./spec.md)

## Summary

Replace lane-slot traffic with a new headless C++ engine in which every vehicle is a kinematic
bicycle on a continuous road ribbon, perceives solid bodies through a spatial hash, and may only
commit a pose that is clear of every other body. A small C++ server steps the engine at 60 Hz and
streams binary snapshots over a WebSocket to a Three.js client that draws a procedural city and
provides the cameras, tools and debugger.

## Technical Context

**Language/Version**: C++20 (engine, server, tests); ES modules (client)

**Primary Dependencies**: three.js r188 (vendored, MIT); nlohmann/json and doctest (already in the
repo). `sim_core` itself uses only the standard library.

**Storage**: N/A

**Testing**: `tests/qa_simulation_suite.cpp` (headless engine), `tests/client/*.mjs` (Node: client
logic, the running server, and the whole program in a real Chrome), classic doctest suites unchanged

**Target Platform**: Windows (built and tested); Linux and macOS intended but not tested; desktop
browser with WebGL 2

**Project Type**: C++ library + local server + browser client

**Performance Goals**: mean tick < 4 ms at 300 vehicles; 60 fps on integrated graphics

**Constraints**: offline-capable; no client build step; loopback only

**Scale/Scope**: up to about 400 vehicles, road networks about 500 m across, one user

## Constitution Check

| Principle | Before research | After design |
|---|---|---|
| I. Headless, deterministic core | PASS: separate library, no I/O | PASS: own RNG, fixed step, no clock |
| II. Non-penetration invariant | PASS | PASS: single `World::pose_is_free` gate |
| III. Independent verification | PASS | PASS: brute-force checker plus a must-fail self-test |
| IV. Lanes are paint | PASS | PASS: lanes appear only as a cost in the lateral planner |
| V. Honest instruments | PASS | PASS: interventions and deadlock assists are counted and shown |
| VI. Input never fights the user | PASS | PASS: one binding table, checked for duplicates by a test |

## Project Structure

### Documentation (this feature)

```text
specs/001-3d-traffic-sandbox/
├── spec.md  plan.md  research.md  data-model.md  quickstart.md  tasks.md
├── contracts/protocol.md
└── checklists/requirements.md
```

### Source Code (repository root)

```text
sim_core/                  # Module 1: headless engine (C++20, std only)
├── include/sim_core/      #   math, network, vehicle, spatial_hash, world, scenarios
└── src/
sandbox_server/            # Transport: steps the World, WebSocket session, JSON/binary encoding
web_3d/
├── render_3d/             # Module 2: Three.js scene, procedural meshes, roads, debug overlay
├── player_ux/             # Module 3: cameras, input map, tools, HUD
├── vendor/                #   three.js + licence
└── index.html
tests/
├── qa_simulation_suite.cpp  # Module 4: headless verification
└── client/                  #   Node tests for cameras, playback, roads, protocol, and the program in Chrome
cpp_backend/, web_frontend/  # Classic 2D simulator, unchanged apart from the HTTP server
```

**Structure Decision**: The new engine is a sibling of `cpp_backend/`, not a patch to it. The
lane-slot assumption is spread through `Vehicle`, `Road`, `JunctionArbiter`, the binary snapshot and
the history format, so an in-place change would touch every one of them and break map import and
history on the way. The HTTP server is the one shared piece; it gains a WebSocket upgrade.

## Complexity Tracking

| Violation | Why Needed | Simpler Alternative Rejected Because |
|-----------|------------|-------------------------------------|
| Two engines in one repository | The classic one carries OSM import, 24 h history and the routing comparison, which this feature does not replace | Deleting it would remove working coursework features nobody asked to lose |
