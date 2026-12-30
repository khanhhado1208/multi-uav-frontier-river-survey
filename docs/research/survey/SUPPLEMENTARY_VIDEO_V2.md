# Supplementary video v2 (presentation; frozen configuration W1G)

Successor to SUPPLEMENTARY_VIDEO_V1.md (archival reference), which stays as recorded. Changes: every
scene now shows the frozen configuration W1G ([CONFIGURATION_FREEZE_W1G.md](CONFIGURATION_FREEZE_W1G.md)), and
the cards follow the review panel's fix (e) (REVIEW_PANEL_2026-10-14.md (archival reference)):
claims scoped to a GIS corridor, "ideal or calibrated-noise labels", the kinematic-pose / training-river / n = 1
disclaimer, and numbers from the W1G re-run. Nothing in it is a new experiment.

`external/research-artifacts/video-supplementary-v2/supplementary.mp4` (2 min 29 s, 1920×1080; assembly record
and source hashes in `ASSEMBLY.json`; plan
`configs/development/supplementary_video_plan_v2.json` (archival reference)).

| scene | content | source (recorded) | number on the card, and where it is checked |
|---|---|---|---|
| 1 | live Unreal run, 2× | recording R4, contract W1GL ([LIVE_RECORDING_RESULT_R1.md](LIVE_RECORDING_RESULT_R1.md) § R4) | n = 1; staged kinematic poses |
| 2 | frontier vs three-lane sweep, centreline shifted −20 m, Ounasjoki | `rerun-c1-g-001/ounasjoki_F-W1_shift-20` (W1G), `…/ounasjoki_S3_shift-20` (W3S3G) | water observed 100 % / 66 % (`REPLAY.json`) |
| 3 | separation without (019) and with (W1G) the package, Ounasjoki, start pose d21 | `rerun-p1-g-001/ounasjoki_019_ideal_d21`, `rerun-w4-g-001/ounasjoki_W1G_ideal_d21` | closest pair 0.53 m / 10.8 m (`REPLAY.json`, E9 segment measure) |
| 4 | certificate limitation, Oulankajoki | `rerun-w4-g-001/oulankajoki_W1G_ideal_d01` | 67 % of band water observed (`REPLAY.json`) |
| summary | numbers | [RERUN_RESULT_W4G_C8SG_C6AG_C1G.md](RERUN_RESULT_W4G_C8SG_C6AG_C1G.md), [RERUN_RESULT_P1G_C9G.md](RERUN_RESULT_P1G_C9G.md) | 238/240, 0 false, 59/60; S3+repair 60/60 at 0.95–1.21×; C1-G certificate complete 18/18, return not confirmed in 4 |

Scene 3 uses the first confirmatory start pose (d21), not a selected one. Its 0.53 m differs from v1's 1.5 m
because v1 replayed a different 019 run (the identity run, nominal start); both are offline replays, and the
scored held-out predecessor run was 0.48 m.

Checks made before assembly: the card "the survey is complete in all 18 runs" was verified run by run in
`rerun-c1-g-001` (certificate complete in 18/18; recovery confirmed in 14; three of the four failures record
`recovery_held`, the fourth, Lapuanjoki +30 m, fails its return otherwise), so the card does not say
"refused". Replays draw recorded step endpoints and each run's final map only.

Re-assembly r2 (2026-10-15): the summary card now says "a one-lane sweep alone never certifies" (the three-lane
sweep certifies 18/20 on Lapuanjoki, so "single sweeps never certify" was too broad). Output
`video-supplementary-v2-r2/supplementary.mp4`; nothing else changed.
