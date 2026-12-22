# Real-World Map Sandbox Plan

Pick any place on Earth, see it in 3D with traffic running, change its roads and measure the result.
Requirements and tasks: [specs/002-osm-sandbox/](specs/002-osm-sandbox/).

## What the audit found

| Found | Consequence |
|---|---|
| `Network` is built once and never changes. `finalize()` cannot run twice. | Road surgery only ever *adds* ribbons and opens or closes them. Edge ids stay valid, so no vehicle has to be moved. |
| Routes lead to edges where the network ends. | They must also lead to any street (magnets, emergency calls). |
| Several loops visit every crosswalk, bus stop and obstacle for every vehicle. | Index them by edge before loading a city. |
| Junction wiring assumes arms at right angles and 8 signal groups. | New wiring that works from the angle of each arm. |
| The client infers a "ring road" from any bend, and draws scenery procedurally. | The server says what each road is; OSM maps bring their own buildings. |
| Messages from the browser are limited to 1 MiB. | Raise the limit for this server only. |
| `B` is Barriers. The brief wants `B` for buildings. | Barriers moves to `I`, next to `O` for cones. The new tools take free keys: `J` magnet, `L` road edit, `U` emergency. |

`cpp_backend/` changes in one place only: the shared WebSocket helper gets an adjustable size limit.
`web_frontend/` does not change.

## Pipeline

```
browser                                         server                     sim_core
Overpass JSON -> toSpec() -> DynamicMapSpec --> parse, validate --> MapSpec -> import_map() -> World
                    |                              ^
                    +-- data/osm/*.json (presets, saved maps, tests read the same files)
```

`DynamicMapSpec` is JSON in local metres: `ways` (points, class, lanes, one-way, speed, level),
`controls` (signals, crossings, bus stops), `buildings`, `areas`, plus the centre, radius and driving side.

`import_map()` (`sim_core/src/import.cpp`), in order:

1. Clip at radius R. Each cut end becomes a portal.
2. Merge vertices closer than 3 m, join ways into streets between real junctions, simplify to 0.5 m.
3. Drop dead ends under 15 m and streets nobody can leave. Longer dead ends get a turning loop.
4. Drop islands: a component stays only if traffic can cross it from portal to portal.
5. Group junction nodes that are too close to store a vehicle between them (dual carriageways).
6. Cut each arm back until its ribbon clears its neighbours and a truck can turn right.
7. Round the corners, offset the two carriageways, and lift bridges 6 m over what they cross.
8. Connect arms with cubic curves, assign turning lanes by angle, compute conflicts from geometry. A turn that is
   too tight to drive, or that leads through a third street, is given up if its destination has another way in.
9. Signals where OSM has them, or where four busy arms meet. Phases come from the conflict table.

**Driving side.** The engine drives on the right. For left-driving countries the importer mirrors the
map and the server mirrors it back on the way out, so Tokyo drives on the left on a correct map.

## Satellite alignment

One projection serves roads, buildings and imagery, with `R = 6378137` and the circle's centre `(lat0, lon0)`:

```
x = R * rad(lon - lon0) * cos(lat0)          y = R * rad(lat - lat0)
```

Tiles are Web Mercator, `n = 2^z`:

```
tx = n * (lon + 180) / 360                   ty = n * (1 - asinh(tan lat) / pi) / 2
```

Longitude is linear in both. Latitude is not, so the mosaic is resampled in thin rows: each output row
at height `y` reads the source row `ty(lat0 + y / R)`. That removes the Mercator distortion instead of
averaging it. Zoom 18 is used while the box fits in 6 x 6 tiles, else 17. A test projects points through
both paths and requires the difference to stay under 1 m; the target is under 0.1 m.

## Road surgery

A street is one or two ribbons. Each ribbon can get a *reversed twin* on the same asphalt, built when
first needed.

| Edit | How it stays safe |
|---|---|
| One-way, flip, two-way | The outgoing ribbon closes at once: nobody new enters. The reversed twin opens only when the ribbon and the junction paths into it are empty. |
| Close a lane | Drivable bounds narrow with a taper. Each cone appears when its spot is free. |
| Speed limit | Takes effect at once; routes are recomputed. |
| Signals on or off, timing | Vehicles inside keep their grants, so a switch cannot create a conflict. |
| Turn bans, priority | Routes are recomputed; vehicles choose again before the stop line. |

An edit that would leave any street without a way out is refused, with the reason. Every edit is one
undo step.

## Magnets and emergency dispatch

- Routes are one Dijkstra table per destination, weighted by measured speed and refreshed one row per tick.
- A magnet is a lay-by beside a street. A share of new trips visits it, pauses, then goes on to an exit.
  When the lay-by is full, vehicles drive past and are counted as turned away.
- A dispatched unit uses the same route tables with its own target, and the existing yielding rules.

## New protocol messages

Browser to server: `map`, `save`, `road`, `lane`, `junction`, `magnet`, `magnetSet`, `removeMagnet`, `dispatch`,
`dispatchCancel`, and `set` with the keys `intensity` and `region`. Server to browser: `roads` (after an edit), and new fields in `world`, `items`
and `status`. Details: [contracts/protocol.md](specs/001-3d-traffic-sandbox/contracts/protocol.md).

## Client modules

| File | Role |
|---|---|
| `osm/geo.js`, `osm/spec.js`, `osm/overpass.js`, `osm/store.js` | Projection, conversion, download with mirrors and cancel, local cache |
| `player_ux/mappicker.js` | Map, circle, search, presets, progress |
| `player_ux/minimap.js`, `roadcard.js`, `baseline.js`, `missions.js` | Radar, road and junction cards, KPI comparison, rescue calls |
| `render_3d/satellite.js`, `osmcity.js`, `overlays.js` | Imagery, buildings and parks, edit marks, magnets, route ribbon |

## Test plan

| Test | Checks |
|---|---|
| `test_osm_import_graph_sanity` | No edge under 3 m, finite widths, portals, every street can reach an exit |
| `test_osm_zero_overlap_all_presets` | Each preset at rush-hour inflow for 10,000 ticks: no overlap, NaN or teleport |
| `test_osm_road_surgery_safety` | One-way flip, lane closure and signal change mid-run, then 3,000 ticks |
| `test_osm_magnet_od_routing` | Arrivals, and throughput keeps up |
| `test_osm_emergency_dispatch` | Route, yielding, arrival |
| `test_osm_performance_budget` | Mean tick under 4 ms with 300 or more vehicles |
| `tests/client/` | Projection error, conversion, download fallback, picker, cards, mini-map in a real browser |

## What long runs found

Every scenario was also run for ten simulated minutes per random seed, the built-in ones at double demand and the maps
at rush hour. Zero overlaps, but some queues stood for minutes. The causes were in the engine and the importer and are fixed:

| Cause | Fix |
|---|---|
| A driver holding a gap open stood *beside* the one it was letting in, so neither could move | It drives on |
| A car touching our rear bumper counted as being beside us and blocked every lane change | In a standing queue it counts as behind |
| A car turned out to pass a wreck blocked the car beside it, which blocked it in turn | It backs up straight and lets the other go first |
| Two vehicles nose to nose in a junction both waited, or both backed out | The one less far in backs out, the other goes |
| Vehicles stopped in the wedge beside an askew wreck | They stop behind its tail |
| Steering pressed a corner into a cone or a standing vehicle | Straight on is tried first |
| Any strip that ends at a wreck looked equally bad | Strips nearer to the way past look better |
| A long vehicle turning in a junction waited for someone stopped lawfully at a red light, a little too far out | They roll back, it squeezes by |
| Importer: a turn led straight through the 8 m link between two neighbouring junctions (Shibuya) | Such a turn is given up if its destination has another way in |

Results, original engine against this one:

| Scenario | Seeds | Longest standstill | Completed trips on average |
|---|---|---|---|
| `emergency` | 12 | 358 s → 44 s | 493 → 556 |
| Ho Chi Minh City | 4 | 360 s → 42 s | 812 → 891 |
| Berlin | 4 | 60 s → 28 s | 535 → 538 |
| Shibuya | 6 | 397 s → 181 s | 740 → 820 |

These change how traffic behaves near blockages, so the determinism digest of the built-in scenarios is a new one.

## Limits accepted

- Imagery and search need a connection. The bundled presets carry vector data only, because Esri's
  terms do not allow redistributing its tiles; offline they use the stylised ground.
- OSM turn-restriction relations are not read. Turns can be banned by hand.
- Lights on real roundabouts are coordinated by the importer, not taken from the city's own plan.
- Shibuya gets more traffic at rush hour than its junctions can pass. Queues grow and single vehicles can
  wait up to three minutes, but the map as a whole keeps moving.
