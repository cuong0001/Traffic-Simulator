# Data Model

Units: metres, seconds, radians. World is x east, y north, z up. `d` is positive to the right of
travel. Heading is counter-clockwise from east.

## Edge (road ribbon or junction connector)

| Field | Notes |
|---|---|
| `spine` | uniform samples of position, heading, curvature, height; interpolated linearly |
| `width`, `lanes` | lanes are paint: `width` is what is drivable |
| `limits` | optional narrowing or widening along `s` (tapers, bus bays) |
| `links` | following edges, each with the lateral offset between the two spines |
| `conflicts` | connectors only: `(other, my interval, other interval)` |

## Vehicle

| Field | Rule |
|---|---|
| `edge, s, d` | `0 <= s <= length` |
| `heading_err` | bounded; changes only through steering |
| `v` | `0 <= v <= v_max` of the class; forward speed only |
| `reverse` | seconds left of a slow roll-back out of a wedge, through the same overlap check |
| `obb` | cached world box; the only thing collision checks read |
| `state` | Cruising, Following, Filtering, Overtaking, Braking, WaitingSignal, Yielding, EmergencyYield, BusStop, Stalled, Crashed, Stuck |
| `grant` | junction permission with its sequence number |

State notes: `Stalled` and `Crashed` are entered by the user, the scenario or an impact, and left
only by clearing or automatic towing. `Stuck` is a label on top of normal driving.

## Obstacle, SpawnZone, Source, SignalController, Crosswalk, BusStop

- **Obstacle**: id, kind (cone, barrier), box. Refused if it would touch a vehicle.
- **SpawnZone**: edge, `[s0,s1] x [d0,d1]`, rate per minute, weight per class, active flag, burst
  backlog. A vehicle is created only if its whole box is inside the rectangle and clear.
- **Source**: the same mechanism at a network entrance, driven by the demand slider.
- **SignalController**: phases (green groups, green time), amber, all-red, manual mode, pre-emption.
- **Crosswalk**: stop lines, period, walk time.
- **BusStop**: edge, `s`, bay interval, dwell.
