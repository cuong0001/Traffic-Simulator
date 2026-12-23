# Feature Specification: Real-World Map Sandbox

**Feature Branch**: `001-3d-traffic-sandbox` (continues on it)

**Created**: 2026-12-22

**Status**: Implemented

**Input**: "Evolve the 3D traffic sandbox from fixed scenarios into a real-world geographic sandbox:
circular OpenStreetMap picker, satellite ground, road surgery, magnet zones, emergency dispatch,
KPI baseline and mini-map."

## User Scenarios & Testing

### User Story 1 - Drive traffic through a real place (Priority: P1)

A user opens the map picker, draws a circle and gets that place in 3D with traffic already moving.

**Independent Test**: Load each bundled preset offline and see vehicles enter, cross and leave.

1. **Given** the picker, **When** the user drags a circle and confirms, **Then** progress is shown per
   step, can be cancelled, and ends in a running map.
2. **Given** a server that refuses or times out, **When** importing, **Then** the next one is tried, and if
   all fail the message says what to do; the current map keeps running.
3. **Given** aerial imagery is available, **Then** roads and buildings line up with it to within 1 m.

### User Story 2 - Operate on the roads (Priority: P1)

A user clicks a road or junction, changes it while traffic runs, and can undo it.

1. **Given** a two-way street, **When** it is made one-way, **Then** traffic already on it leaves normally
   and nobody is moved or overlapped.
2. **Given** a change that would trap traffic, **Then** it is refused with the reason.

### User Story 3 - Measure the change (Priority: P1)

A user pins a baseline and sees each KPI as a difference from it.

### User Story 4 - Give traffic a purpose (Priority: P2)

Magnet zones attract a share of trips; an ambulance or police car can be sent anywhere and timed.

### User Story 5 - Keep one's bearings (Priority: P2)

A mini-map shows roads, congestion, zones, incidents and the camera, and moves the camera on click.

## Requirements

- **FR-101**: Circle radius 150 to 600 m, default 350; live radius and area; a warning above 500 m.
- **FR-102**: Three bundled places work without a connection.
- **FR-103**: Import yields streets, portals, junctions, signals and stops as described in the plan.
- **FR-104**: Left-driving countries drive on the left.
- **FR-105**: Ground modes Stylised, Hybrid (default for imports) and Full Satellite.
- **FR-106**: Traffic starts by itself; one slider sets its intensity and one selector the regional mix.
- **FR-107**: One-way, lane closure, speed, junction control, timing, priority and turn bans are editable
  live, with undo and redo.
- **FR-108**: KPIs are 30 s rolling: mean speed, throughput, delay, congested share; with a baseline.
- **FR-109**: Magnets: weight 10 to 90 %, pause 0 to 10 s, label.
- **FR-110**: Dispatch reports elapsed time, distance and arrival.
- **FR-111**: A map with its edits saves to one JSON file and loads again by drag and drop.
- **FR-112**: OpenStreetMap and imagery credits are visible in the picker and in the 3D view.

## Success Criteria

- **SC-101**: Zero overlaps on every preset at rush-hour inflow for 10,000 ticks.
- **SC-102**: Mean tick under 4 ms with 300 or more vehicles on a 350 m map.
- **SC-103**: All earlier suites still pass with unchanged limits.
- **SC-104**: 60 FPS on an integrated GPU with a preset loaded.
- **SC-105**: A small roundabout with eleven ways in, at up to twice the traffic it can take, never has
  nine out of ten vehicles on the ring standing for 5 s, and completes trips every minute.
- **SC-106**: In ten minutes of that traffic 99 % of the vehicles never stand for more than 4 minutes at
  a stretch, and nobody stands on the ring for more than 90 s.
