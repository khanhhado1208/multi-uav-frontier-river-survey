# Safety / clearance contract — SUCCESSOR-016

Status: **FROZEN BEFORE ANY SCORED 016 REGRESSION.** This is engineering,
not novelty. It applies identically to lane-first and frontier-only flight.

## Why

The 015 successor flew at a fixed 25 m above the water plane and measured
clearance only after arriving.

- **Near-contact.** Over the Aurajoki valley a camera came within 0.43 m of
  canopy at ±71 m offsets (`SUCCESSOR-015/local_gates_aurajoki_01`).
- **Low margin.** The live mission's minimum clearance was 2.1 m.
- **Why this matters.** A measurement taken after the move cannot prevent a
  UAV from passing through unsafe geometry.

## Chain

planned target → **predicted** clearance check → command → measured pose →
**measured** clearance → violation handling

## Why onboard depth cannot be the prediction source

The camera looks straight down, so it cannot see obstacle tops at flight
height ahead of it.

- **Visibility limit.** From 24.8 m, a surface at horizontal distance r is
  visible only up to 24.8 − r · cot(half-FOV), where the half-FOV is 45°
  along-track and 60.6° across-track.
- **Consequence.** Airspace above 22 m (flight height minus the required
  3 m) is certified only within about 3–5 m of the camera.
- **Demonstration.** An offline test with a 24 m canopy on the flight line
  showed onboard-only prediction reading the canopy's side at about 12 m and
  flying the UAVs into it (`tests/test_survey_mission.py`, hazard-missing
  case).

## Definitions

- **Prior safety surface (prediction source).** The maximum surface height
  above the water plane on a 4 m grid, built from open GIS data by
  `tools/map_assisted/safety_surface_016.py` and stored in
  `configs/development/safety_surface/{world}_surface_4m.npz` with a
  provenance JSON.
  - Terrain: the NLS DEM 2 m.
  - Canopy: the LUKE MS-NFI 2023 mean height, spread over ±8 m (the
    tree-position jitter) plus crown radius plus half a cell.
  - **Declared caveat:** in this simulator the same rasters also generated
    the worlds, so the prediction is idealised. A real deployment would need
    a DSM uncertainty margin.
- **Onboard measured heights.** Every valid capture back-projects every
  second pixel with its measured depth and keeps the per-cell maximum
  height. These heights can only raise the prior bound.
- **Predicted clearance** at a target p:
  C_pred(p) = p_z − max(prior surface within 3 m of p, measured heights
  within 3 m of p). It is undefined outside the prior's grid.
- **Minimum clearance** C_min = 2.0 m. A prediction must be at least
  C_min + 1.0 m.
- **Measured clearance** of a capture: the vertical distance from the vehicle
  to the highest measured surface within the 3 m horizontal safety radius,
  using every second pixel of the full image.
  - It is not the nearest depth anywhere in the image. With a 121°-wide view,
    that number is dominated by trees far to the side; it is still logged as
    `nearest_depth_m`. The 015 gate's image-wide "G5 depth" was that
    conservative variant.

## Rules

1. **Step shortening.** A step goes toward its goal by at most 25 m. If
   C_pred is undefined, halve the step, down to 5 m. With a prior surface
   this happens only outside the prior's grid.
2. **Rejection.** If C_pred < 3.0 m, or the neighbourhood is still unmeasured
   at 5 m, the target is rejected. A lane waypoint is skipped; a viewpoint
   is blacklisted. The UAV holds, and nothing is charged.
3. **First view.** Before the first move the fleet captures at its spawn, so
   the first steps have a measured neighbourhood.
4. **Measured check.** If an arriving capture has measured clearance
   < 2.0 m, the capture is invalid, the mission stops with
   `EXECUTION_FAILURE`, and every UAV is recovered.
5. **Resources.** Before each move:
   used + step + (distance from target to the nearest station) ≤
   budget − reserve. Otherwise the UAV is retired and returns; the mission
   ends `RESOURCE_LIMIT_REACHED_AND_RECOVERED` if work remains. Rejected
   targets cost nothing.
6. **Altitude.** Altitude stays fixed at the planner's 25 m. The camera
   footprint geometry therefore stays as declared, and no altitude-change
   cost arises. Unsafe regions are excluded from the flight envelope rather
   than overflown higher.

## Development evidence before any scored run

- **Real-renderer depth probe.** Water pixels lie at the water plane; land is
  often elevated (VIEWPOINT_OBSERVATION_CONTRACT_016).
- **Offline, flat fake world with the real prior surfaces**
  (`results/analysis/SUCCESSOR-016/offline_world_prior.json`).
  - Ounasjoki: no rejections; both planners complete.
  - Aurajoki: frontier-only completes after 4 rejections. Lanes-first ends
    `NO_FEASIBLE_CONTINUATION_FOUND`: two small water patches (17 cells)
    could be viewed only from poses the prior marks as canopy.
  - The fake world has no canopy there, so this pairing of a flat world with
    a real-world prior is inconsistent. The consistent test is the packaged
    world.

## Effects and limits

- **Feasibility over safety.** A viewpoint over high canopy or terrain is
  never flown. Water visible only from such a pose stays owed, and the
  mission ends `NO_FEASIBLE_CONTINUATION_FOUND` or
  `RESOURCE_LIMIT_REACHED_AND_RECOVERED`, never falsely complete.
- **Simulation only.** The simulator's vehicles are kinematic and
  non-physical. This contract bounds commanded geometry; it is not a
  dynamics or collision-avoidance claim.

## Tests

`tests/test_survey_mission.py`:

- straight reach;
- bend;
- lateral viewpoint;
- canopy known to the prior (rejection before moving; both planners);
- canopy missing from the prior (caught on arrival, fail-safe);
- unmeasured neighbourhood without a prior (step shortening);
- measured-clearance violation (execution failure);
- world prior coverage;
- insufficient budget (retire and recover).

## SUCCESSOR-017 additions (before any scored 017 run)

Motivated by the 016 blocker (ARCHITECTURE_COMPARISON_016.md). The rules
above are unchanged and apply in full; 017 adds:

7. **Path check.** Predicted clearance must pass every 2 m along a step, not
   only at its end.
8. **Routing.** When the straight step is unsafe, the UAV follows an
   8-connected A* route on the prior safety surface.
   - **Free cells.** A cell is free when the prior surface within the 3 m
     radius, and any measured height there, stays ≤ 25 m − 3 m.
   - **Step choice.** The UAV takes the farthest route point within 25 m
     whose straight path passes the check.
   - **Budget use.** Route lengths replace straight-line distances in the
     go and return budget checks.
   - **Recovery.** Recovery follows the route to the nearest reachable
     station.
9. **Viewpoint candidates.** They are tried in a fixed order until one both
   covers its frontier cell and passes the predicted check.
   - A cell with no such pose is *unreachable under this contract*. It stays
     owed, and the mission ends `NO_FEASIBLE_CONTINUATION_FOUND` with that
     count as its detail.

Tests (`tests/test_survey_mission.py`, 017 section):

- a canopy strip across a step (rejected by the path check, passed by the
  endpoint-only 016 check);
- fallback to a safe covering viewpoint;
- both planners completing offline with the Aurajoki prior.
