# Realism ledger and claim scope (frontier core)

One row per idealisation: whether it is modelled, measured or absent, and where. Claims in the thesis
and paper must stay inside this table. Written 2026-10-14 after the review panel
(REVIEW_PANEL_2026-10-14.md (archival reference)); update when a row changes.

| idealisation | status | evidence | what may be claimed |
|---|---|---|---|
| Vehicle dynamics, wind | **absent** | offline: instantaneous synchronized moves; live: staged kinematic `set_pose` | separation is *commanded* separation under synchronized kinematic moves; no flight-safety claim |
| Tracking error | **absent** (filter supports a margin, unused) | `joint_safety_w1.joint_filter(tracking_error_m=0)` | zero-margin guarantee only |
| Pose (localisation) error | **measured offline** | C6a: 0.5/1/2 m + 1–5° yaw, 2-D; IoU 0.984/0.974/0.953 | map fidelity degrades gracefully to 2 m; completion fragile on Lapuanjoki (see F8) |
| Terrain / canopy clearance | **modelled** (prior surface 4 m from NLS DEM + LUKE canopy, onboard depth) | `SafetySurface`, `safe_step`; F5 audit found the filter bypass (65/380 runs), fixed in W1S | clearance against the prior surface, after the F5 fix only |
| Perception: label errors | **measured in simulation** | C8: errors ≥ 99.9 % within 4 m of the bank; false-water rate ×0.8–×2.3 by river; C8-S: conclusions unchanged at 2.5× noise | robustness to Unreal-imagery label noise up to 2.5× the calibrated level |
| Perception: real imagery | **absent** | SegFormer fine-tuned on Ounasjoki renders (CONFERENCE_ARTIFACT_020) | nothing about real cameras |
| Occlusion by trees, glint, shadow | **absent offline** (flat renderer), present but unmeasured live | — | none |
| Prior (GIS centreline) error | **measured** | C1: lateral shift ±10–30 m; frontier certified 16/18 | "certified relative to a declared GIS corridor; tolerant of lateral prior error up to 20 m (11/12) and 30 m (5/6)" — not "without trusting the GIS map" |
| Truth water | rendered P_TASK (4 reaches) / GIS JokiAlue10 (6 C9 reaches) | calibration: band IoU rendered vs GIS 0.61–0.98 | C9 is planner/certificate behaviour on GIS-defined worlds, never pooled with rendered-truth reaches |
| Reach size | 450 m spans only | all families | no statement about longer reaches |
| Live evidence | **n = 1 configuration, 1 river** (probe + R1–R3, identical missions) | LIVE_PROBE_W1L_RESULT, LIVE_RECORDING_RESULT_R1 | "the frozen configuration runs in Unreal"; not a live evaluation |
| Communication | **absent** (centralized, lossless) | design (AGENTS.md) | none; cite the group's ASCC 2026 review for the assumption |
| Map projection fidelity | **measured** with ideal labels | W2: IoU 0.981–0.992 (post-hoc scoring region) | projection fidelity under ideal labels |

## Overhead language

- The 3.5–5.4× frontier/lane-model ratio is "overhead versus an idealised, turn-free lane model that
  knows the river", not a competitive ratio.
- Cost statements (W1 +7–13 %, lanes-first 1.43–2.18×, sweep-then-repair 0.89–0.91×) are single
  nominal draws until the paired rerun P1 (amendment P1-A1) reports intervals.
