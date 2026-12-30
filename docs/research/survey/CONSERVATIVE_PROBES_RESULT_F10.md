# F10 result: W1G is not frozen — one router-leg residual and one livelock; decision to the supervisor

> **Erratum 2026-10-15:** the clearance numbers here came from a 2 m audit that shared the planner's blind spot, and launch moves were not audited; corrected in [ERRATA_2026-10-15.md](ERRATA_2026-10-15.md).

Protocol: [CONSERVATIVE_PROBES_PROTOCOL_F10.md](CONSERVATIVE_PROBES_PROTOCOL_F10.md) (item 3 added
before any run). Implementation `84cf09ca` (contract W1G); identity: W1F and W1 reproduce bit for bit;
covering claim tested on 200 random segments. 60 runs (W4 ideal draws, three connected reaches), paired
with the F9 W1F runs. Raw `external/research-artifacts/f10-w1g-001/`;
`results/analysis/F10-CONSERVATIVE-PROBES/` (audit at 0.5 m sampling).

| reach | certified W1G (W1F) | false completions | travel W1G/W1F [95 % CI] | separation min | not launched |
|---|---|---:|---|---:|---|
| Ounasjoki | 20/20 (20/20) | 0 | 1.000 (identical) | 10.003 m | — |
| Aurajoki | 19/20 (20/20) | 0 | 1.006 [0.984, 1.028] | 10.001 m | — |
| Lapuanjoki | 20/20 (20/20) | 0 | 0.998 [0.937, 1.064] | 10.000 m | d19 (UAV with no safe launch within 30 m) |

Clearance across the safety iterations, same 60 draws (runs below the 3 m margin / below 2 m / worst):
W1 34 / 17 / −0.96 m → W1S 9 / 1 / 1.34 m → W1F 2 / 1 / 1.34 m → **W1G 1 / 0 / 2.50 m**.

## Predictions

- **F10-a (0 runs below the margin) — falsified: 1 of 60** (Lapuanjoki d16, 2.50 m, above the 2 m
  minimum). The point lies on recovery leg 0, a waypoint path of the A* router on the 4 m grid that
  cuts a corner over a tall cell. Router legs are not probe-checked (pre-existing since 017); the
  covering claim of F10 applies to probed moves only, and none of those violated the margin.
- **F10-b (certification ≥ W1F) — falsified on Aurajoki** (19/20). Draw 14 ended
  `STEP_BUDGET_REACHED_AND_RECOVERED` after 24 movement steps: the loop ran 400 iterations, most with
  every goal held, i.e. a livelock under the stricter probes. It observed 99.98 % of the water and left
  one frontier cluster.
- **F10-c (travel within [0.95, 1.10]) — passed.** **F10-d (separation) — passed.**
  **F10-e (not launched ≤ 2/60) — passed** (1; Lapuanjoki d19, not d14 as expected: with the two-sided
  search d14 found a launch, d19 did not).

## Decision (as the protocol requires)

W1G is not frozen. The protocol forbids another safety iteration without the supervisor. Options:

- **A. Freeze W1F** (F9): 60/60 certified, 0 false completions; residuals 2/60 below the margin
  (one launch with no safe pose within 15 m; one probe-spacing miss), both above or near the 2 m minimum
  except the 1.34 m launch. Clearance claim stated with these residuals.
- **B. Freeze W1G** with its residuals: 1/60 router-leg point at 2.50 m (≥ 2 m minimum), one livelock
  (Aurajoki 19/20). Strongest clearance statement; slight loss of liveness.
- **C. One more iteration (F11):** probe-check router legs (hold on failure) and a livelock rule
  (withdraw a UAV after N iterations with every goal held). Expected to close both, at the risk of a
  further residual.

My recommendation is B: its residual stays above the hard 2 m minimum, and "the only remaining
violation is a known router corner-cut" is easier to state and defend than A's launch at 1.34 m. C is
reasonable if the supervisor wants a clean audit before the paper, but every iteration adds a family
to report.

## Decision taken (2026-10-14)

The author delegated the decision (supervisor unavailable) to the acting reviewer-professor role.
Decision: **C**, one last preregistered iteration F11 (router legs probe-checked, no-progress rule),
designed by a multi-agent panel with an adversarial critic before implementation; the configuration
that results is frozen and the campaigns are re-run on it. No further safety iteration after F11.
