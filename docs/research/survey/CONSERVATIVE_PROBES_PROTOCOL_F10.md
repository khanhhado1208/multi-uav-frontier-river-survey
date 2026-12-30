# F10 protocol: provable path clearance and a wider launch search (contract W1G)

Status: PLANNED (written 2026-10-14, after the F9 result, before implementation).

## Residuals from F9

1. Probe spacing: `safe_step` evaluates `predicted_clearance` at probes every 2 m with an axis-aligned
   window of half-width r = 3 m; on a diagonal move a cell within r of the path can lie outside every
   probe window (F9, Lapuanjoki d11: 2.42 m).
2. Launch: no safe pose within 15 m toward the centreline (F9, Lapuanjoki d14: 1.34 m).

## Changes (contract W1G = W1F + `conservative_probes` + `launch_search_m = 30`)

1. Every path probe (in `safe_step` and in the F5 composition) uses spacing h = 1 m and window
   half-width r + h/2. **Claim:** every point x with Euclidean distance ≤ r from the straight segment
   lies in the window of some probe. Proof: let q be the segment point nearest x and p the probe nearest
   q, so |q − p| ≤ h/2; then |x − p|∞ ≤ |x − q|∞ + |q − p|∞ ≤ r + h/2. So, against the prior surface and
   the measured heights, no point within r of the commanded path has clearance below the margin when
   every probe passes. Probes outside the known surface still count as unknown (unsafe).
2. The launch guard searches both normal directions, nearer first, up to 30 m. A UAV with no safe
   launch pose within 30 m that keeps ≥ 10 m from the others is **not launched**: it is withdrawn
   before the first step (recorded as `not_launched`) and the mission continues with the others.

3. (added before implementation, no run yet) Recovery: when the router finds no route, the executor
   falls back to a direct leg that is not clearance-checked (`survey_mission.py`, recovery legs). Under
   W1G the direct leg is probed like any move; if it fails, the UAV holds and the run reports
   `recovery not confirmed` instead of flying it. A not-launched UAV's recovery target is its launch pose.

Defaults off; W1, W1S, W1SR and W1F reproduce bit for bit.

## Audit and test

The clearance audit is refined to 0.5 m sampling with the contract radius r (it then checks the claim
above independently) and skips UAVs recorded as `not_launched`. Paired with the stored W4 W1 runs and
the F9 W1F runs, same 60 ideal draws, three connected reaches.

- **F10-a** Audit (0.5 m): 0 runs below the 3 m margin.
- **F10-b** Certification ≥ W1F on every reach; 0 false completions.
- **F10-c** Travel W1G/W1F 95 % interval within [0.95, 1.10] (probes are more conservative, so some
  steps get shorter).
- **F10-d** Separation ≥ 10 m.
- **F10-e** `not_launched` occurs in at most 2 of 60 runs (expected: Lapuanjoki d14 only).

If F10-a–d hold, W1G is frozen (successor of W8, `CONFIGURATION_FREEZE_W8B.md`) and the campaigns are
re-run on it. No further safety iteration is started before that freeze without the supervisor.
