# Live held-out campaign protocol (LH)

Status: PLANNED (written 2026-10-15, before any run below). Raised by the review panel
(REVIEW_PANEL_2026-10-14.md (archival reference)): live evidence is one mission on the river the
water segmenter was fine-tuned on (Ounasjoki). This campaign flies the frozen configuration in the live
simulator on two rendered reaches the segmenter never saw during fine-tuning, from perturbed start poses, and
scores the runs with the same evaluator as the offline campaigns. It turns "live n = 1" into a small live
success rate on held-out rivers, with a paired comparison against the offline ideal-label runs of the same poses.

## What is held out

- The SegFormer-b4 water head (`segformer_b4_water_ounasjoki`, weights sha256 `05466a0c…`) was fine-tuned on
  Ounasjoki renders only (PERCEPTION_REALISM_RESULT_C8.md (archival reference): on Lapuanjoki its
  false-water rate was 2.26× the calibration value).
- Lapuanjoki and Aurajoki were never used for perception calibration or for any design decision of the safety
  package beyond the offline runs already reported.
- Start poses d21–d25 are confirmatory draws (`configs/development/w4/draws.json`).

## Design

| arm | reaches | start poses | labels | sensing | runs |
|---|---|---|---|---|---:|
| W1GL (frozen W1G, live variant) | Lapuanjoki, Aurajoki | d21–d25 | SegFormer, live | Unreal Engine 5.2 / Project AirSim, staged kinematic pose commands, off-screen renderer | 10 |

- Each run: `survey_mission.py --world <descriptor> --contract W1GL --draw k --scene <launch scene>` under
  `local_render_run.py` (off-screen, owned processes, memory guard), with a host guard (GPU ≥ 88 °C on two
  samples, CPU ≥ 98 °C for 30 s, or available RAM < 2.5 GB interrupts the run).
- The launch scene for each (reach, draw) is built from the reach's base scene with the spawn origins at the
  launch poses (`launch_scene_w1.scene_with_origins`), so the unfiltered spawn-to-launch transit is zero; the
  scenes are committed under `configs/development/live_heldout/`.
- Reference: the offline W1G ideal-label runs of the same reaches and draws
  (`results/analysis/RERUN-W1G/summaries/rerun-w4-g-001/summary.json`).
- Scoring, after each run and outside the mission process: `w4_campaign.score` (certificate, observation
  coverage, false completion by the W4-A1 definition, map IoU / recall / precision, E9 closest approach, time
  model), plus the live readback error and the measured endpoint separation from `joint_safety`, and the
  clearance audit `clearance_audit_f5.py --step-m 0.5 --include-launch` (AC-1).
- Validity: a run that ends before a mission outcome because of a host, thermal, renderer or launcher failure
  is **invalid** and may be retried once; every launch is recorded. A mission outcome (any status set by the
  mission) is final.
- Raw outputs under `research-artifacts/live-heldout-001/` (frames, depth, logs; never committed); sha256
  manifest, run summaries and the analysis in `results/analysis/live-heldout/`.

Driver: `tools/live/heldout_live_campaign.py` (research archive; it needs the packaged worlds and the
checkpoint). Compute: about 4 min per run (renderer start, mission, perception), 10 runs, one at a time, GPU.

## Predictions (written now)

- **LH-1 liveness.** Ten valid mission outcomes within at most twelve launches.
- **LH-2 certification.** At least 4 of 5 runs certified on each reach; 0 false completions (every certified run
  has observation coverage ≥ 0.99).
- **LH-3 map.** Median map IoU ≥ 0.85 and median recall ≥ 0.95 on each reach (offline ideal: 0.98–0.99;
  live labels add the measured false water).
- **LH-4 separation.** Commanded closest approach ≥ 10 − 1e-8 m on every survey and recovery segment; measured
  endpoint separation ≥ 9.99 m; maximum pose readback error ≤ 0.01 m (the W1GL tolerance).
- **LH-5 cost.** Per draw, live fleet travel / offline-ideal travel within [0.9, 1.4] and captures ratio within
  [0.9, 1.6]; medians per reach reported.
- **LH-6 clearance (AC-1, mission flight).** No run below the 2 m minimum; at most 1 run per reach below the 3 m
  margin.

Falsified predictions are kept and reported. No parameter of the configuration, the scenes or the predictions is
changed after the first launch.

## What the result will and will not say

A pass gives a live success rate (Wilson interval, n = 5 per reach) on rivers the segmenter was not trained on,
and a measured live-versus-offline difference on the same start poses. It remains simulation with kinematic
pose commands: no flight dynamics, wind or real imagery.

## Amendment LH-A1 (2026-10-15, after launch 1, before any valid run)

Launch 1 (Lapuanjoki d21) failed before the mission started: the launch scene had been written under
`configs/development/live_heldout/`, but a scene refers to its robot configuration by a path relative to its own
directory, so the backend could not find `robot_nonphysics_v1.json`. The scenes are now written next to each
reach's base scene (`<base>_launch_W1GL_d<k>.json`); their content is unchanged. The driver also classifies a
result without a started mission as a launcher failure (invalid, one retry) and keeps running if scoring fails.
Launch 1 counts toward the twelve-launch budget. No prediction or configuration changed.
