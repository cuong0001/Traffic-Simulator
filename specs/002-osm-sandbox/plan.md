# Implementation Plan: Real-World Map Sandbox

**Spec**: [spec.md](spec.md) | **Design**: [OSM_SANDBOX_PLAN.md](../../OSM_SANDBOX_PLAN.md)

## Constitution Check

| Principle | Verdict |
|---|---|
| I. Headless, deterministic core | Pass. `sim_core` receives a struct; JSON and files stay outside. |
| II. Non-penetration | Pass. Edits open and close ribbons; every pose still passes `pose_is_free`. |
| III. Independent verification | Pass. The new tests use the same brute-force checker. |
| IV. Lanes are paint | Pass. A closed lane narrows the drivable interval. |
| V. Honest instruments | Pass. Refused edits, full lay-bys and ignored OSM features are reported. |
| VI. Input never fights the user | Pass. One key moves (`B`), documented. |
| No runtime downloads | Amended in 1.1.0: map data and imagery, from the browser, when the player asks. |
