# W10: mission time from recorded poses under a declared kinematic model (analysis only)

PLANNED; post-hoc analysis of recorded runs; no engine change. Gap W10 of
FRONTIER_CORE_GAP_AUDIT_2026-10-13.md (archival reference): the executor is
kinematic stop-and-shoot and "steps" stand in for time. On travel one UAV can beat the fleet
(archived SOLO), but a fleet finishes in a fraction of the epochs; makespan is where a fleet can
win, and no table reports it. This family replays recorded trajectories under a declared motion
and capture model and reports time. It does not change any run.

## A. Model (fixed now; two speed settings, both reported)

For each UAV and each recorded step, a straight move of length d is flown with a trapezoidal speed
profile: acceleration a_max to cruise v_max, cruise, deceleration a_max to rest (triangular if the
move is shorter than v_max²/a_max). Each step also pays a yaw change at ω_max, a capture dwell t_cap
(hover-and-shoot), and an inference latency t_inf per captured frame. The fleet is synchronized:
the step time is the slowest UAV's time (that is what the executor's synchronized command does).
Recovery legs use the same model without capture.

| setting | v_max | a_max | ω_max | t_cap | t_inf |
|---|---:|---:|---:|---:|---:|
| conservative (survey practice) | 5 m/s | 2 m/s² | 60°/s | 2.0 s | 1.0 s |
| fast (small quadrotor) | 10 m/s | 3 m/s² | 90°/s | 1.0 s | 0.5 s |

Outputs per run: mission time to certificate, survey time, recovery time, time to 90 % and 99 %
of final truth coverage (from the per-step certificate record), per-UAV busy time and balance
(max/mean), and the overlap ratio of frames (frames / cells observed).

## B. Hypotheses (fixed now)

- H1: on each development reach the three-UAV frontier survey (W1 arm) completes in **≤ 0.5 ×**
  the mission time of the single-UAV sweep S1 where S1 certifies, under both settings, although
  its fleet travel is larger. Prediction: time ratio 0.35–0.5.
- H2: the W1 separation package costs ≤ 15 % mission time over the 019 arm (steps +2 to +5).
- H3 (reported): T90 and T99 of coverage; balance; where the fleet waits for its slowest member.

## C. Code

`tools/map_assisted/time_replay_w10.py` (evaluator side; reads `result.json` steps, frames and
recovery legs from `mission_events.jsonl`): pure functions `trapezoid_time(d, v, a)`,
`step_time(...)`, `replay(run_dir, setting)`; tests on hand-computed moves (short triangular move,
long trapezoidal move, yaw-only step, zero move).

## D. Stop rule

Analysis only; two settings and no others; applied to the W6/W1/W3 runs and the recorded 019 runs.
Result in `PHYSICAL_TIME_REPLAY_RESULT_W10.md`; tables carry the model name in every header.
