# WebSocket protocol (`/ws`)

Text frames are JSON. Binary frames are little-endian. Lengths are metres, angles radians, times
seconds, unless a field says otherwise. Axes: x east, y north, z up; yaw counter-clockwise from
east; `d` grows to the right of the direction of travel.

The upgrade is refused unless `Host` is `localhost` or `127.0.0.1` with the server's own port, and
`Origin`, when sent, is that same address. Browsers always send it; other programs need not.

## Server to client, binary snapshot (30 Hz)

Header, 40 bytes:

| Offset | Type | Field |
|---|---|---|
| 0 | u32 | magic `0x33445254` |
| 4 | u16 | version = 1 |
| 6 | u16 | vehicle count |
| 8 | f64 | simulation time |
| 16 | u32 | epoch; changes when the scenario is reloaded |
| 20 | u32 | overlap count since reset |
| 24 | f32 | mean speed, m/s |
| 28 | f32 | throughput, vehicles per minute |
| 32 | f32 | physics time per tick, ms |
| 36 | u32 | safety-net interventions since reset |

Then per vehicle, 56 bytes: `u32 id, u8 class, u8 state, u16 flags`, then `f32` x, y, z, yaw, pitch,
roll, speed, acceleration, steer, lateral speed, paint seed, time gap to threat (99 when none).

Flags: 1 brake, 2 left blinker, 4 right blinker, 8 hazard, 16 siren, 32 stalled, 64 crashed,
128 stuck, 256 overlap alert.

## Server to client, JSON

| `t` | When | Content |
|---|---|---|
| `hello` | connect | `scenarios[{id,name,blurb}]`, `places[{id,name,blurb,lat,lon,radius}]`, seven `classes[{name,length,width,height,wheelbase}]`, `presets{name: seven weights}` |
| `world` | connect, scenario or place change | `epoch`, `id`, `name`, edges, junctions, signals, crosswalks, bus stops, props, `bounds`, `mirror`, `views{overview,street,hero}`; for a real place also `place` |
| `roads` | after `world`, and whenever a street or junction changes | see below |
| `items` | connect, placement changes | `obstacles` (`work`: belongs to a closed lane), `zones`, `magnets`, `undo` and `redo` depth |
| `status` | 10 Hz, and at once after a command that changes it | see below |
| `vehicle` | 10 Hz while one is selected | telemetry for the inspector (speeds in km/h, `steer` in degrees); once `{id, gone: true}` when it leaves |
| `debug` | 15 Hz while enabled | `list[{id, path, threat?}]`, occupied `cells`, `cell` size |
| `reply` | after a command with `rid`, and after every refusal | `ok`, `rid` if one was sent, `error` when refused, plus what the command returns |
| `event` | as it happens | `level`, `text`, `time` |

`status` carries `epoch`, `time`, `paused`, `speed` (asked for), `achieved` (what the computer managed), `physics`
(ms per tick), and:

- `signals[{phase, locked, lights, left[], siren, greens[], yellow}]`: `lights` has one letter
  `R`, `Y` or `G` per signal group, `left` the whole seconds each still has.
- `crosswalks[{state, k}]`: `state` is `walk`, `warn` or `wait`; `k` runs 0 to 1 over a crossing.
- `stats{vehicles, spawned, completed, overlaps, worst, interventions, assists, crashes, mean, flow, stuck[]}`:
  `stuck` lists vehicle ids.
- `settings`: the current value of every key that `set` accepts. `intensity` is -1 once `demand` was set directly.
- `kpi{speed, flow, delay, congested, span}`: averages over the last 30 s. km/h, trips per minute, seconds lost per
  vehicle, share of vehicles under 10 km/h (0 to 1), and how many seconds the average covers so far.
- `magnets[{id, arrivals, full, coming, taken}]`: `full` counts vehicles that drove on because every place was taken.
- `missions[{id, cls, phase, elapsed, distance, total, to, s, leaves, path[]}]`: `id` is the vehicle, `phase` is `driving`,
  `arrived`, `done` or `lost`, `path` the edges still to drive.

`world.place` holds `lat`, `lon`, `radius`, `drive` (`left` or `right`), `credit`, `taken`, `buildings`, `areas` and `controls`, as in
the map format below. `mirror` is true where traffic keeps left: `d` then grows to the left of travel. All positions
and yaws are already those of the real map.

`roads`: `edges` are ribbons added since `world` (a street turned round gets a second ribbon with `reverses`);
`state[[edge, flow, km/h, yields, stop line]]` with `flow` 0 open, 1 emptying, 2 shut; `limits{edge: [[s, d0, d1]]}`;
`bans[]`; `streets[{id, flow, kerb[2], centre[2], speed}]` lists only streets that differ from how they were built;
`junctions`, `signals` and `groups` (pairs of connector and signal group) replace the ones in `world`.

`event.level` is `warn`, or `overlap` with `a`, `b`, `depth` and `state` (both vehicles in full).

## Client to server, JSON

`{"c": "<command>", "rid": <any, optional>, ...}`

| Command | Arguments | Returns |
|---|---|---|
| `scenario` | `id` of a scenario or a place | |
| `map` | `spec` (the map format below), `check?`: only see whether it can be driven on | `id`, `skipped` edits; with `check`: `streets`, `junctions` |
| `save` | | `file`: the place with its edits, zones and magnets |
| `reset`, `clear`, `step`, `undo`, `redo` | | |
| `pause` | `on` | |
| `speed` | `x`, 0.05 to 8 | |
| `set` | `key`, `value`: `intensity` 0 to 100, `region` (`motorbikes`, `urban`, `commute`, `freight`), `demand` 0 to 4, `aggressiveness` and `discipline` 0 to 1, `rain`, `incidents`, `pauseOnOverlap` | |
| `probe` | `cls`, `x`, `y` | `free, x, y, z, yaw`: where a drop would land |
| `drop` | `cls`, `x`, `y` | `id` |
| `obstacle` | `kind` (`cone` or `barrier`), `x`, `y`, `yaw?` | `id` |
| `removeObstacle`, `removeZone` | `id` | |
| `zone` | `edge`, `s0`, `s1`, `d0`, `d1` | `id` |
| `zoneSet` | `id`, `rate?` 0 to 600 per minute, `active?`, `mix?` (a preset's name or one weight per class; the last may be left out) | |
| `zoneBurst` | `id`, `n` 1 to 100 | |
| `stall`, `boost`, `remove` | `id` | |
| `road` | `edge`, `flow?` (`both`, `along`, `against`, `closed`), `speed?` in km/h, 0 for as built | `street` |
| `lane` | `edge`, `lane` counted from the middle of the road, `open` | `street` |
| `junction` | `id`, and any of `lights`, `yellow` 2 to 8, `greens[]`, `yield` (an approach) or `ban` (a turn) with `on` | |
| `magnet` | `edge`, `s0`, `s1`, `kind` (`stadium`, `school`, `mall`, `office`), `label?` | `id` |
| `magnetSet` | `id`, `pull?` 0 to 0.9, `pause?` 0 to 10 s, `kind?`, `label?` | |
| `removeMagnet` | `id` | |
| `dispatch` | `kind` (`ambulance` or `police`), target `tx`, `ty`, start `x?`, `y?` (else the nearest entrance) | `id` of the vehicle |
| `dispatchCancel` | `id` | |
| `select` | `id`, or 0 for none | |
| `signal` | `id`, `action`: `next`, `lock`, `auto`, or `times` with `green` 4 to 120, `yellow` 2 to 8, `phase?` | |
| `debug` | `on`, `all?`: every vehicle, or only the selected one | |

`signal lock` is refused outside a green: holding a junction in amber would be meaningless.

An edit that would leave a street without a way out is refused with the reason. `road`, `lane`, `junction`, `magnet`
and `removeMagnet` are undo steps, like zones and obstacles.

Unknown, malformed or out-of-range commands get `reply {ok: false, error}` and change nothing. A text message may be
up to 24 MiB, because `map` carries a whole place.

## Map format

One JSON object, used by `map`, `save`, saved files and `data/osm/*.json`. Positions are metres from the centre,
x east and y north.

| Field | Content |
|---|---|
| `format`, `version` | `"traffic-sandbox-map"`, 1 |
| `name`, `lat`, `lon`, `radius`, `drive`, `credit`, `taken` | what and where it is, which side traffic keeps to, the source and its date |
| `ways[]` | `id`, `kind` (OSM class), `nodes[]`, `pts[x, y, ...]`, and when known `name`, `link`, `oneway`, `roundabout`, `lanes`, `fwd`, `bwd`, `speed` km/h, `width`, `level` |
| `controls[]` | `kind` (`signals`, `crossing`, `bus_stop`, `give_way`, `stop`), `node`, `x`, `y` |
| `buildings[]` | `pts[x, y, ...]`, `h` when known |
| `areas[]` | `kind` (`park`, `wood`, `grass`, `water`), `pts` |
| `edits` | only in saved files: changed `roads` and `junctions`, `zones`, `magnets`, `obstacles`, `demand`, `region` |
| `bounds`, `streets` | only in saved files, for other programs: the box in degrees and the streets as driven; ignored when loading |

A saved built-in scenario has `base` (its id) and `edits` instead of the map itself.
