# Feature Specification: 3D Urban Traffic Sandbox

**Feature Branch**: `001-3d-traffic-sandbox`

**Created**: 2026-12-22

**Status**: Implemented

**Input**: User description: "Transform the traffic simulator into a tactile, game-grade 3D urban
traffic sandbox: free-fly camera, continuous sub-lane physics with a hard zero-overlap guarantee,
seven real-world scenarios, 3D editing tools, an in-app physics debugger and an automated headless
QA suite."

## User Scenarios & Testing *(mandatory)*

### User Story 1 - Watch believable traffic that never clips (Priority: P1)

A viewer opens the simulator and watches motorbikes, cars, vans, buses, trucks and emergency
vehicles share the road. Motorbikes ride abreast and filter through queues; cars keep to lanes but
move around obstructions. No two vehicles are ever drawn inside each other.

**Why this priority**: Overlap and one-vehicle-per-lane are the two defects that make the current
simulator unconvincing. Everything else sits on top of this.

**Independent Test**: Run every scenario headless for 10,000 ticks and check all vehicle pairs by
brute force on every tick.

**Acceptance Scenarios**:

1. **Given** any built-in scenario, **When** it runs for 10,000 ticks, **Then** no pair of solid
   bodies overlaps at any tick.
2. **Given** a mix of motorbikes and cars on one road, **When** traffic is dense, **Then** two or
   more vehicles occupy the same stretch of the same lane side by side without touching.
3. **Given** a barrier covering part of a lane, **When** vehicles approach, **Then** they steer
   around it and traffic keeps flowing.
4. **Given** an approaching ambulance, **When** its siren reaches the traffic ahead, **Then** that
   traffic moves towards the road edges and a corridor opens.

---

### User Story 2 - Fly through the city like a player (Priority: P1)

A player flies between motorbikes at eye level, climbs above the rooftops, switches to a tactical
overview, follows a bus from behind or rides in the driver's seat.

**Why this priority**: The 3D viewpoint is the headline of the feature.

**Independent Test**: Load any scenario and reach every camera mode using only the on-screen hints.

**Acceptance Scenarios**:

1. **Given** free-fly mode, **When** the player holds movement keys, **Then** the camera
   accelerates and stops smoothly and never goes below pedestrian eye height.
2. **Given** a selected vehicle, **When** the player asks to follow or ride it, **Then** the camera
   glides there, and pressing a movement key returns to free flight without a jump.
3. **Given** a text or number field has focus, **When** the player types, **Then** nothing in the
   3D view moves.

---

### User Story 3 - Play recognisable traffic situations (Priority: P2)

A user picks one of seven situations: signalised rush hour, highway zipper merge, roundabout, mixed
Asian boulevard, emergency corridor, T-junction with crosswalk, open sandbox. Each opens at a good
viewpoint and shows its characteristic behaviour.

**Why this priority**: Scenarios give the engine something to say, but depend on stories 1 and 2.

**Independent Test**: Load each scenario; traffic flows and finishes trips.

**Acceptance Scenarios**:

1. **Given** the 4-way or roundabout scenario under heavy load, **When** it runs, **Then**
   throughput stays positive and nothing gridlocks permanently.
2. **Given** a red light, **When** motorbikes arrive behind stopped cars, **Then** they filter to
   the waiting box at the front.

---

### User Story 4 - Change the traffic by hand (Priority: P2)

A user paints a spawn zone on the asphalt, drops a truck into a gap, blocks half a lane with cones,
stalls a bus, holds a light on red, and undoes any placement.

**Why this priority**: This makes it a sandbox instead of a film.

**Independent Test**: Use each tool once in the open sandbox and see its effect on traffic.

**Acceptance Scenarios**:

1. **Given** the drop tool, **When** the pointer is over occupied road, **Then** the preview turns
   red and clicking places nothing.
2. **Given** a painted zone with a motorbike-heavy mix, **When** it runs, **Then** vehicles appear
   only inside it, in that mix, and never on top of another vehicle.
3. **Given** a placed obstacle or zone, **When** the user undoes and redoes, **Then** it disappears
   and returns.

---

### User Story 5 - See why a vehicle did that (Priority: P3)

A curious user or developer turns on the debugger and sees hit-boxes, the corridor each vehicle is
watching, what it is reacting to, and a live overlap count.

**Why this priority**: It is a diagnostic layer; the simulation is useful without it.

**Independent Test**: Toggle the debugger, select a vehicle, and match its shown threat to the scene.

**Acceptance Scenarios**:

1. **Given** the debugger is on, **When** a vehicle brakes for another, **Then** a line joins the
   two and the inspector shows distance and time to collision.
2. **Given** any run, **When** the QA suite is executed, **Then** it reports a pass or fail for each
   guarantee with the measured numbers.

### Edge Cases

- A spawn or drop is requested where there is no room: it is queued or refused, never forced.
- A road is completely blocked: traffic queues and is not reported as an engine deadlock.
- The browser disconnects or the tab sleeps: the simulation continues and the view catches up.
- The window loses focus while a movement key is held: the camera stops.
- The user undoes a placement after the scenario was reset: the history is empty, nothing breaks.
- Two approaches both want the junction and neither can finish: one is let through.

## Requirements *(mandatory)*

### Functional Requirements

**Physics**

- **FR-001**: Vehicle position MUST be continuous along and across the road, including height.
- **FR-002**: The system MUST provide six vehicle classes that differ in size, performance and
  temperament.
- **FR-003**: Each vehicle MUST perceive solid bodies in every lane, on adjoining roads and in
  junctions along the path it intends to drive.
- **FR-004**: No committed state MUST contain two overlapping solid bodies.
- **FR-005**: Vehicles MUST obey signals including amber judgement and all-red clearance, yield when
  entering roundabouts and when turning across oncoming traffic, and not enter a junction they
  cannot leave.
- **FR-006**: Vehicles MUST turn within the limits of their steering; none may slide sideways.
- **FR-007**: Sirens MUST cause surrounding traffic to clear a corridor.
- **FR-008**: An optional incident mode MUST turn hard impacts into stopped wrecks that traffic
  avoids until they are cleared.
- **FR-009**: A vehicle stuck for more than 15 s without a lawful reason MUST be flagged and helped.
- **FR-010**: Rain MUST lengthen braking distances and following gaps.

**World and camera**

- **FR-011**: The world MUST be fully 3D with distinct vehicle models, working lights and signals,
  roads with markings, buildings, trees and street furniture.
- **FR-012**: Users MUST be able to switch between day, sunset and night, and between dry and rain.
- **FR-013**: Users MUST have free-fly, tactical, chase and driver cameras plus bookmarked views.
- **FR-014**: Camera height MUST never fall below 1.5 m above the ground.

**Scenarios and tools**

- **FR-015**: The seven scenarios named in User Story 3 MUST be selectable at any time.
- **FR-016**: Users MUST be able to create, configure, pause and delete spawn zones.
- **FR-017**: Users MUST be able to drop any vehicle class, place cones and barriers, stall and tow
  vehicles, and override signals.
- **FR-018**: Every placement tool MUST preview its result on the road before it is committed.
- **FR-019**: Users MUST be able to pause, single-step, change speed from 0.25x to 8x, reset, clear,
  undo and redo.
- **FR-020**: Users MUST be able to adjust demand, aggressiveness and lane discipline live.
- **FR-021**: The view MUST show active vehicles, throughput, mean speed, frame rate, physics time
  and the overlap count.

**Verification**

- **FR-022**: A debugger overlay MUST show hit-boxes, corridors, threats, vectors and the grid.
- **FR-023**: A command-line suite MUST verify the guarantees without rendering and return a
  failing exit code when any is broken.

### Key Entities

- **Vehicle**: a class, a continuous position and heading, a goal, and what it currently perceives.
- **Road ribbon**: a drivable strip with length, width, height profile and painted lanes.
- **Junction**: the movements between ribbons, which of them conflict, and who has priority.
- **Signal**: a repeating plan of phases that a user may override.
- **Obstacle**: a solid user- or scenario-placed body.
- **Spawn zone**: an area of road with a rate and a vehicle mix.
- **Scenario**: a road network, its demand, props and starting viewpoint.

## Success Criteria *(mandatory)*

### Measurable Outcomes

- **SC-001**: Zero overlaps across all seven scenarios, each run for at least 10,000 ticks.
- **SC-002**: No position jumps further in one tick than the vehicle's speed allows.
- **SC-003**: With 300 vehicles the physics uses less than a quarter of a 60 fps frame (4 ms).
- **SC-004**: The view holds 60 fps with 300 vehicles on integrated graphics.
- **SC-005**: Under heavy load, every junction scenario keeps completing trips in every minute.
- **SC-006**: A new user can fly, select a vehicle and ride in it within a minute using only the
  on-screen hints.

## Assumptions

- Single local user on a desktop browser with WebGL 2, mouse and keyboard. Touch is out of scope.
- Right-hand traffic.
- The classic 2D simulator stays available: its map import, history and routing comparison are not
  part of this feature and are not removed.
- Imported OpenStreetMap cities are not playable in the 3D sandbox in this version.
- Pedestrians are scenery that respects traffic; they are not physical bodies.
