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
  - *Roundabouts* have rules of their own, see R5a.
  - *Right hook.* A vehicle turning right waits for a motorbike beside it that goes straight on.
  - *Starvation.* After 15 s at the line others hold back.
    Strict priority alone can keep a minor movement waiting without end under heavy load.
  - *Stuck means no progress.* The 15 s watchdog restarts after 2 m of movement, so creeping along in
    a queue is not reported as being stuck, and lawful waits (red light, zebra, bus stop) do not count.

  - *Swapping turns.* If whose turn it is cannot go because of somebody who waits for them, the two
    swap. Whoever backs off from a contact then waits up to 6 s for the other, or both push on again.
  - *Two waiting for each other are not a queue.* A wait is lawful only if the chain of vehicles ends
    at a real reason, so the watchdog does see a closed circle.

## R5a. Roundabouts

- **Problem**: numbered grants suit a crossing, where everybody leaves the box again. On a ring they
  made ring traffic wait for entrants and stop in front of a full exit. Then the one behind stops,
  and so on round the ring until the first waits for itself.
- **Decision** (`sim_core/src/circles.cpp`): the ring never waits. Places on it are limited to 28 % of
  its area and handed out longest wait first. An entrant takes a gap in the strip it needs, a smaller
  one the longer it has waited. Whoever cannot get out goes round again, with priority next time; the
  second time a jammed street is in the way, they choose another exit.
- **Why it cannot lock**: on the ring there is always a legal move, and it does not depend on anybody
  outside the ring. The vehicles waiting outside stand where nobody else has to pass, which includes
  the junction before: nobody enters it to queue for the ring.
- **Rejected**: metering by how full the next stretch is (locks when the exits are blocked); letting a
  starved entry pause the ring (a quarter less traffic); more vehicles on the ring (33 % and 42 %
  gave no more trips and slower traffic).
- **Import**: every arm keeps a mouth of its own, and the ring runs on past the arms. Lights on a ring
  under 250 m are left out. Carriageways side by side must not overlap, or vehicles meet nose to nose.

## R5b. Queues beside a roundabout

- **Problem**: at twice the traffic it can take, a small roundabout kept moving, but one vehicle in a
  hundred stood for 4 to 7 minutes at a stretch. Hardly anybody waited for a gap. They waited because
  the street ahead was full, because the ring passed fewer vehicles than it could, or because two
  vehicles stood in each other's way.
- **Decision**:
  - *Leaving a ring.* With somebody alongside, ease off for up to 3 s and slip in behind instead of
    going round again. This cut the extra laps to about a third.
  - *Room ahead* (`World::room_in`). The room in a street is what is left once everybody in it has
    closed up behind the first one that stands. A vehicle needs its length plus the gap it keeps.
    Room is counted per strip, so motorbikes and buses do not block each other. Two cars do not count
    as side by side in one lane, and a turn at the far end does not count while somebody stands in the
    way there. Both mistakes let a lorry and a van into two junctions they could not leave.
  - *Out of the junction first.* With the tail still in a junction, a driver moves up close and does
    not change to a strip with a shorter space, whatever lane they need later.
  - *Whose turn.* After 15 s at the line the next room in the street ahead is kept for that driver.
    Without lights, time spent in the queue beyond 30 s counts as well. A turn taken back because
    another vehicle stands in front is not asked for again for 1 s. Before, one car behind a motorbike
    got and lost its turn every other tick, and two junctions with lights stood still for minutes.
  - *At the edge of the ring.* After 30 s past the line a driver takes smaller gaps, down to about half.
    Lorries stood there for up to 4 minutes, because the clock stopped at the line.
  - *Stand-offs.* Two who stand in each other's way, directly or through others, are noticed after
    2.5 s instead of 15 s. Whoever is less far into the junction rolls back, onto the street they came
    from if need be. Somebody at a line in another one's path goes first, and so does somebody who has
    just come onto the map and has no room to back out.
  - *Import* (`clear_oncoming`). A path through a junction that lies up to 0.6 m over oncoming lanes is
    narrowed there. Two vehicles met nose to nose at such a place for minutes.
- **Result** at Cong truong Cong Hoa, 10 min, 9 runs each: from 453 to 516 trips with mostly cars and
  from 714 to 865 with motorbikes. The longest standstill of 99 % of the vehicles fell from 6 to
  2.9 minutes and from 4.4 to 2.1. Trips at the other places changed by -2 to +7 %. The slowest 1 % at
  Shibuya and Phu Dong stand about 20 s longer than before.
- **Rejected**: longest queue first at lights (left turns then go before oncoming traffic, 8 % fewer
  trips); more vehicles on the ring; keeping short streets empty in general (starves busy exits);
  counting everybody in a short street as if they were about to stop, or taking smaller gaps from the
  first second at the edge of the ring (both cost about 4 % of the trips).
- **Left over**: what still waits is limited by capacity, mostly by the green time of one light beside
  the ring. Two buses that meet at a corner can take a minute to sort it out.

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
