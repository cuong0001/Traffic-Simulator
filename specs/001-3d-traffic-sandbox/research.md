# Research and Decisions

## R1. Why vehicles overlap today

- **Finding**: the classic engine never looks at vehicle shape. `gap_between`
  (`cpp_backend/src/simulation/JunctionArbiter.cpp`) subtracts positions along one road, and
  `lead_in_lane` skips every vehicle whose `lane` differs. Two vehicles on different roads inside
  one junction are therefore invisible to each other. `solve_junctions` compares arrival times, not
  occupied area, and `Vehicle::advance` moves unconditionally apart from a same-lane gap.
- **Finding**: one vehicle per lane is hard-coded as `int lane` on `Vehicle`, equality tests on it
  in `lead_in_lane`, `accel_in_lane`, `follower_in_lane` and `entry_slot_free`, and `uint8_t lane` in
  `VehicleSnapshotBin`. `lateral_offset` only animates a lane change that has already happened.
- **Finding**: all 13 classic test suites pass. None of them measures physical overlap.

## R2. Zero overlap by induction

- **Decision**: vehicles commit one at a time. A new pose is accepted only if its box, inflated by a
  2 cm skin, is clear of every other body's *current* box. If not, the engine tries shorter
  versions of the same motion, then a slide along the contact normal from the SAT minimum
  translation vector, then standing still.
- **Rationale**: if the state is legal before a commit, it is legal after it, because standing still
  is always legal. Legal spawns give the base case. No solver iterations, no residual depth.
- **Alternatives considered**: position-based separation (push both bodies by half the MTV) leaves
  residual overlap in dense queues and can push a body into a third one.
- **Consequence**: a refused move is an unrealistically hard stop. It is counted as a *safety-net
  intervention* and shown, so tuning is judged on how rarely the net is needed.

## R3. Motion model

- **Decision**: a kinematic bicycle in road coordinates: state `(s, d, heading error, v, steer)`.
  Lateral motion comes only from heading, so nothing can slide sideways.
- **Alternatives considered**: free lateral velocity is simpler but shuffles stopped cars sideways.
- **As built**: the bicycle turns about the *rear axle*, as real vehicles do, so a bus swings its nose
  wide and its tail cuts in.
- **As built**: two vehicles wedged against each other, or one standing too close to an obstacle to
  steer round it, roll back slowly for a few seconds. The roll-back passes through the same overlap
  check as any other motion.

## R4. Perception

- **Decision**: each vehicle lays stations along its intended path (including the lateral shift it is
  making and the ribbons after the current one) and finds the first station whose corridor box cuts
  a neighbour's box. Lateral planning uses the same neighbours in road coordinates.
- **Rationale**: one mechanism handles queues, partial overlap, merging buses, crossing traffic and
  cones. A circle test rejects nearly all pairs, so the cost stays small.

## R5. Junctions

- **Decision**: overlapping stretches of every pair of movements are computed when the network is
  built. A vehicle needs a grant to pass the stop line: signal, time window clear of vehicles
  already granted, gap to higher-priority traffic, and room to leave. Grants are numbered, and
  inside the junction the lower number goes first, so waiting cannot form a cycle.
- **As built**, four rules were added while tuning against the QA suite:
  - *Roundabouts are metered.* Entries are held back by how full the stretch they join is. A ring
    without slack locks solid.
  - *Right hook.* A vehicle turning right waits for a motorbike beside it that goes straight on.
  - *Starvation.* After 15 s at the line (18 s for the next space on a ring) others hold back.
    Strict priority alone can keep a minor movement waiting without end under heavy load.
  - *Stuck means no progress.* The 15 s watchdog restarts after 2 m of movement, so creeping along in
    a queue is not reported as being stuck, and lawful waits (red light, zebra, bus stop) do not count.

## R6. Transport

- **Decision**: a WebSocket on the existing HTTP server. Snapshots at 30 Hz, binary; the client
  draws about 75 ms in the past and interpolates.
- **As built**: on Windows the simulation thread waits with `Sleep` after `timeBeginPeriod(1)`. With
  MinGW, `condition_variable::wait_for` and `std::this_thread::sleep_for` are only good to about
  16 ms, which turned an even 30 Hz into an uneven 20 Hz.
- **Alternatives considered**: polling (what the classic UI does) adds jitter and a request per
  frame; compiling the engine to WebAssembly needs a toolchain the project does not have.

## R7. Rendering stack

- **Decision**: Three.js, vendored, WebGL 2. Each vehicle class is one merged geometry drawn with
  instancing; buildings, trees, lamps and cones likewise.
- **Rationale**: the project already serves a browser UI. No model files.

## R8. Key bindings: where the brief contradicts itself

The brief assigns `P` to both driver view and pause, and `Space` to both pause and ascend.

- **Decision**: `K` pauses, `P` is driver view, `Space` only ascends.
- **Decision**: `C` or `Q` descends. `Ctrl` descends only in fullscreen, where the browser lets the
  page capture it. In a normal tab, holding `Ctrl` while flying forward is `Ctrl+W`, which closes the
  tab, and a page cannot prevent that.
