# W1(b): inter-UAV separation in the frontier executor — a versioned successor with the buffered-Voronoi filter

PLANNED; development only; protocol before any code. Gap W1 of
FRONTIER_CORE_GAP_AUDIT_2026-10-13.md (archival reference); measurement in
SEPARATION_E9_POSTHOC_RESULT.md (archival reference): all 35 recorded 017/019 runs
put two UAVs closer than 10 m at the same step (scored Lapuanjoki PASS: 0.48 m) and all end at one
recovery point. The frozen executor `survey_mission.run_016` is not edited.

## A. What exists and is reused

- The frozen executor commands per-UAV straight synchronized moves; separation of two such moves
  is bounded by `minimum_segment_separation` when both targets lie in their buffered cells.

## B. Change: `run_w1` in a new module `tools/map_assisted/successor_w1.py`

A successor of `run_016` that imports (does not copy) the frozen helpers and differs only by:

1. **Launch poses** from a contract field `spawn_offsets_m` (default `pm.SPAWN_OFFSETS_M`
   = (−5, 0, 5) reproduces 016/019 exactly; W1 sets (−15, 0, 15) so the launch separation is 15 m
   ≥ d_min = 10 m, inside the 2 m map's lateral limit).
2. **Joint filter on every commanded move**: after the frozen per-UAV routed steps are chosen, the
   full-fleet target array passes through `filtered_joint_targets` (separation 10 m, tracking error
   0); UAVs that hold, are retired or have no goal are present in the filter at their current pose.
   The executed command is the filtered one; a filtered displacement of zero is a hold.
3. **Recovery slots**: each UAV returns to the station nearest its final position *plus* its own
   lateral offset from `spawn_offsets_m` along the corridor normal at that station (three distinct
   points ≥ 10 m apart); the return legs are routed by the same `SafeRouter` and executed through
   the joint filter; `joint_reverse_recovery` is the fallback when any slot leg is infeasible.
4. **Deadlock rule**: if the filter zeroes every moving UAV's displacement for 3 consecutive steps,
   the UAV with the lowest id keeps its goal and the others are given a one-step yield target
   (their own position moved 10 m along the corridor normal away from the blocked UAV, through the
   filter); the event is recorded. Fixed priority, no randomness.
5. **Hold releases the assignment**: a UAV whose filtered move is a hold for 3 consecutive steps
   releases its viewpoint so the planner can reassign it (the frozen executor keeps the
   assignment forever; gap PC-11).
6. **E9 computed online**: the report records the minimum segment separation per step and over
   recovery; the terminal state `JOINT_SEPARATION_VIOLATION` is raised if it ever falls below
   d_min − 1e-6 (it must not, by construction; recording it is the test).

Everything else — perception, map, frontier detection, assignment, A*, budgets, certificate — is
the frozen 019 (or, after W6, the W6) contract, unchanged.

## C. Tests (before any run)

- Identity: with `spawn_offsets_m = pm.SPAWN_OFFSETS_M`, the filter disabled and slot recovery
  disabled, `run_w1` reproduces the 019 offline run on Ounasjoki step for step (trajectory and
  task arrays equal to `w6-lattice-001/ounasjoki_019_001`).
- Filter: two UAVs commanded to cross paths end ≥ 10 m apart on the segment (unit test on
  `filtered_joint_targets` from the 021 package already exists; a new test covers the executor's
  call with held/retired UAVs present).
- Recovery slots: three slots at one station are pairwise ≥ 10 m apart and lie inside the map.
- Deadlock: a constructed head-on configuration resolves within 3 yield steps with fixed priority.
- Release: a UAV held 3 steps loses its assignment and the viewpoint becomes assignable.

## D. Runs and hypotheses (offline engine, CPU; one run + identical replay per cell)

Cells: Ounasjoki, Aurajoki, Oulankajoki (450 m, ideal labels, world surface), arms 019-frozen (from
the W6 family, reused) and W1 (filter + slots + spawn 15 m), both on the W6 lattice if W6's H3
passed, else on stride 12 (decided by the W6 result before this family runs; recorded here when
decided: __pending__).

- H1 (safety, by construction): minimum segment separation over survey and recovery ≥ 10 m in
  every W1 run; 0 `JOINT_SEPARATION_VIOLATION`.
- H2 (no behavioural cost beyond spacing): every W1 run reaches the same terminal state as its
  019 counterpart; fleet travel within +0 to +8 % (prediction +3 %: the filter contracts a few
  steps and the recovery slots add ≤ 15 m per UAV); captures within ±5 %; steps within +0 to +10 %.
- H3 (reported): number of filter-modified steps, holds caused by the filter, deadlock events
  (prediction: 0 on all three reaches), released assignments.

Falsifier: any terminal-state change, travel > +8 %, or a deadlock event that does not resolve.
Then the successor is reported as is and W8 (configuration freeze) decides with the numbers.

## E. Stop rule and governance

Timebox 5 working days. No separation other than 10 m (the 021 value) and no spawn other than
(−15, 0, 15) is run. Raw outputs external with sha256 in `results/analysis/W1-SEPARATION/MANIFEST.json`;
result in `SEPARATION_SUCCESSOR_RESULT_W1.md`. Live (Unreal) qualification of the successor is
C7, a separate protocol, GPU, owner present.
