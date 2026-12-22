# Overhaul Plan

The working documents are in [specs/001-3d-traffic-sandbox/](specs/001-3d-traffic-sandbox/). This page
is the summary.

## What the audit found

| Problem | Cause |
|---|---|
| Vehicles overlap in junctions | Neighbour lookup only sees the same lane of the same road (`lead_in_lane`, `gap_between`). Junction priority compares arrival times, not occupied area. Nothing checks vehicle shape. |
| One vehicle per lane | `int lane` on `Vehicle` is compared for equality in every neighbour query and written into the snapshot format. `lateral_offset` is only an animation. |
| The tests did not catch it | All 13 suites pass; none measures overlap. |
| Flat view | Canvas 2D sprites, polled over HTTP. |

## Architecture

| Module | Where | Role |
|---|---|---|
| `sim_core` | `sim_core/` | Headless deterministic engine, C++20, standard library only |
| `render_3d` | `web_3d/render_3d/` | Three.js scene, procedural meshes, instancing, debug overlay |
| `player_ux` | `web_3d/player_ux/` | Cameras, input map, tools, HUD |
| `qa_suite` | `tests/qa_simulation_suite.cpp`, `tests/client/` | Automated verification |

`sandbox_server/` connects them: it steps the engine at 60 Hz and streams snapshots over a WebSocket.

**3D stack**: Three.js on WebGL 2, vendored. The project already serves a browser UI, so this adds no
native graphics dependency and no install step.

**The classic 2D simulator stays.** It holds OpenStreetMap import, 24-hour history and the routing
comparison. The new engine sits beside it instead of being patched into it.

## Commands

| | |
|---|---|
| Build | `cmake -S . -B build -G Ninja` then `cmake --build build` |
| Play | `run.bat` (Windows) or `build/traffic_sandbox` |
| Engine QA | `run.bat test` or `build/qa_simulation_suite` |
| Client tests | `npm install` in `tests/client` once, then `node --test "tests/client/*.test.mjs"` |
| Classic simulator | `run.bat classic` or `build/traffic_simulator` |
