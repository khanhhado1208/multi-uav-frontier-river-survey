# Experiments

## Evidence inventory

The six campaign families used the W1G protocol, including comparator arms. There are 1,064 distinct mission keys across their six original summaries. Each key was checked against a separate original result.json and its SHA-256 digest. The export retains processed records. The external raw directories contain the event logs, images and grids. A successful outcome below requires terminal certification with at least 99% observation. This reporting convention separates premature closure and recovery failure. It does not impose a new mission rule or certify clearance.

In the table, W denotes `results/analysis/RERUN-W1G/summaries/rerun-<family>-g-001/`. Each directory holds summary.json and termination.json. Other paths are relative to `results/analysis/` unless stated. A dash means the classification does not apply. Development counts are record counts, never pooled outcome rates.

| Evidence | Original | Retained | Success | Other outcomes | Invalid or excluded | Source | Reproduction and missing inputs |
|---|---:|---:|---:|---|---|---|---|
| Reliability | 260 | 260 | 179 | 79 premature, 2 infeasible | 0 | W w4 | CPU, raw archive external |
| Stronger noise | 120 | 120 | 120 | 0 | 0 | W c8s | CPU, calibration from one river |
| Planner comparisons | 360 | 360 | 242 | 102 uncertified sweeps, 10 recovery failures, 3 resource limits, 3 infeasible | 0 | W p1 | CPU, 6 arms |
| GIS reaches | 240 | 240 | 109 | 44 premature, 86 uncertified sweeps, 1 recovery failure | 0 | W c9 | CPU, GIS truth |
| Pose errors | 48 | 48 | 48 | 0 | 0 | W c6a | CPU, 3 controls and 45 perturbations |
| Shifted prior | 36 | 36 | 20 | 9 uncertified sweeps, 7 recovery failures | 0 | W c1 | CPU, both signs |
| F10 development | 60 | 60 | 59 | 1 step limit | 0 | development/f10-w1g-001.json | Historical, separate from W4-G |
| Tracking margins | 120 | 120 | 119 | 1 recovery failure | 0 | tracking-error-margin/summary.json | Archived analysis, raw inputs external |
| Held-out simulation | 11 launches | 11 | 9 | 1 infeasible | 1 before first step | live-heldout/launches.json and summary.json | Original GPU campaign, 10 scored |
| Local Lapuanjoki checks | 3 launches | 3 | 2 | 0 scored failures | 1 memory rejection | live-heldout/replay_d21.json | Same draw twice, excluded from LH |
| SegFormer spatial validation | 4 folds | 4 | — | Per-fold errors | — | MAP-M10-FINETUNE-CV/cv_training.json | Training imagery, masks and weights external |
| Original software suite | 291 | 291 | 291 | 0 | 0 | repository tests/ | Software only, see [verification](REPRODUCIBILITY.md) |

### Reading the evidence

- The six campaign families contain 841 terminal certifications. Of those, 123 fell below 99% observation. The other 223 outcomes comprise 197 uncertified sweeps, 18 execution failures, five infeasible continuations and three resource limits. These are accounting totals across different designs. No pooled performance estimate is intended.
- All 18 execution failures recorded map closure and unconfirmed recovery. The three resource-limited W3LG runs recovered. The status does not identify a depleted battery. None of the 1,064 rows sets unknown_extent. The wet below-plane case in tests/test_successor_019.py is a software regression. There is no basis for calling it an observed campaign failure.
- W4-G includes 60 connected ideal confirmatory starts (59 certified), 120 connected noisy starts (120 certified), and 80 Oulankajoki starts. Oulankajoki certified prematurely on 19/20 development ideal, 20/20 confirmatory ideal and 40/40 noisy draws. The T1 connected 238/240 includes the 59 F10 development certificates. F10 is outside the 1,064. C9-G has its own GIS reference, with 40 premature frontier certifications and four premature three-lane sweep certifications.
- The [draw file](../configs/development/w4/draws.json) records offsets and noise seeds. The pose driver uses L0 once per reach, then five seeds 20261101–20261105 at each of L1, L2 and L3. C1 uses deterministic shifts. W1G is the frontier arm in C1 despite its historical F-W1 label.
- LH-A1 excludes the original Lapuanjoki launch missing robot_nonphysics_v1.json. The pre-amendment valid flag remains unchanged. Aurajoki draw 22 remains in the sample with full observation but no feasible continuation. The comparison with ideal labels does not isolate a causal perception effect. See the [amendment](research/survey/LIVE_HELDOUT_PROTOCOL_LH.md) and [results](research/survey/LIVE_HELDOUT_RESULT_LH.md). The local prelaunch rejection recorded 2446.16 MiB available against 4931 MiB required.
- Launch-guard flights below 2 m occurred in 9 W4-G, 20 P1-G, 11 TE and 2 LH runs. Inspect guard_flight_min_m in the respective audit_w4-g.json, audit_p1-g.json, audit_te.json and audit_lh.json. Mission-flight minima are separate. Missing guard measurements do not establish safe clearance.
- The [development archive](../results/analysis/development) preserves 1,079 original summary rows across 28 sets including F10, and 182 further result entries including F11 smoke and regression gates. Repeated references remain in place. In w3-baselines-001, 20 rows refer to 18 distinct paths. Use each file's terminal counts and original identities. Do not treat checks, replays or reused starts as independent observations.
- [SegFormer records](../results/analysis/MAP-M10-FINETUNE-CV) preserve both rejected pretrained variants and the accepted cross-validated arm of the earlier width task. Four folds assign 773 frames. Final fitting used 864 frames. Fold metrics and final losses are recorded. No epoch loss curves were found in the frozen export. The [C8 results](research/survey/PERCEPTION_REALISM_RESULT_C8.md) explain missed water, false water and why apparently independent calibration replays were excluded. Both the contaminated and corrected measurements remain under C8-PERCEPTION. The [dashboard](media/planning.png) shows actual predictions, without hand-labelled truth.
- [Paper sources](paper/SOURCES.json) link table and figure inputs to hashes. The analysis tests reconstruct the tables. The four regenerated PDF and PNG pairs matched the archived files. All 90 selected CSV rows were checked against mission summaries. The [video assembly record](media/ASSEMBLY.json) identifies the four original clips by digest. The R4 GIF and assembled video match their source files. Presentation sequences provide no additional trials.

## Experiment design

This page lists the experiments of the **frozen configuration W1G**. Their results are the ones cited in
[`docs/paper/`](paper/README.md). Earlier stages, and the configurations each fix replaced, are summarised in
[Safety history](#safety-history-f5f11).

**Start poses.**
- In the draw-based campaigns, runs use a subset of 40 fixed start poses (`configs/development/w4/draws.json`, generator
  `default_rng(20261013 + k)`).
- Poses d01–d20 are **development** data: they shaped the safety fixes.
- Poses d21–d40 are **confirmatory**: they were generated before any run on them, and no design decision saw them.
- The statistical unit is the reach; rendered-truth and GIS-truth reaches are never pooled.

Commands for all families: [`scripts/run_frozen_campaign.sh`](../scripts/run_frozen_campaign.sh). Analysis:
[`tools/map_assisted/rerun_w1g_analysis.py`](../tools/map_assisted/rerun_w1g_analysis.py).

| family | question | design | runs |
|---|---|---|---:|
| Reliability (W4-G) | Does the certificate fire, and is it ever false, under start-pose and label perturbation? | W1G × 4 rendered-truth reaches × ideal (d21–d40; Oulankajoki also d01–d20) and calibrated noise λ = 1 (d01–d40) | 260 |
| Label noise (C8S-G) | Does 2.5× label noise change certification or cost? | W1G × 3 connected reaches × λ = 2.5 × d01–d40, paired with λ = 1 | 120 |
| Planners (P1-G) | Under the same certificate, what do map-trusting planners cost and achieve? | 6 planner arms × 3 connected reaches × d21–d40, paired with W1G | 360 |
| GIS reaches (C9-G) | Does it hold on new rivers, and can GIS predict when a sweep suffices? | W1G (d01–d20), three- and one-lane sweeps (d01–d10) × 6 GIS-truth reaches; predictions committed first | 240 |
| Pose error (C6a-G) | How much pose error is tolerated? | W1G × 3 reaches × (one control + 3 levels up to 2 m / 5° × 5 seeds) | 48 |
| Wrong prior (C1-G) | What if the GIS centreline is shifted 10–30 m? | W1G and three-lane sweep × 3 reaches × ±10, 20, 30 m | 36 |

Protocol for all six families: [RERUN_ON_W1G_PROTOCOL.md](research/survey/RERUN_ON_W1G_PROTOCOL.md).
It restates the original predictions of each family's protocol, unchanged.

Two further families answer the review panel's strongest objections, with their own protocols:

| family | question | design | runs | protocol → result |
|---|---|---|---:|---|
| Tracking-error margin (TE) | What does a declared tracking bound e cost? Separation becomes 10 + 2e m | W1GT1 (e = 1 m), W1GT2 (e = 2 m) × 3 connected reaches × d21–d40, paired with W1G | 120 | [protocol](research/survey/TRACKING_ERROR_MARGIN_PROTOCOL_TE.md) → [result](research/survey/TRACKING_ERROR_MARGIN_RESULT_TE.md) |
| Live held-out (LH) | Does the frozen configuration work live, with real segmentation, on rivers the segmenter never saw? | W1GL × Lapuanjoki, Aurajoki × d21–d25, Unreal/Project AirSim, SegFormer labels | 10 | [protocol](research/survey/LIVE_HELDOUT_PROTOCOL_LH.md) → [result](research/survey/LIVE_HELDOUT_RESULT_LH.md) |

## Outcomes against the predictions

| family | prediction (committed before the runs) | outcome |
|---|---|---|
| Reliability | connected reaches ≥ 18/20 ideal and ≥ 36/40 noise certified, 0 false; Oulankajoki every certificate false | **passed** (59/60 confirmatory; 120/120 noise; Oulankajoki 20/20 and 40/40 false) |
| Label noise | ≥ 36/40 certified, 0 false; travel ratio in [0.95, 1.05] | **passed** (40/40 each; 0.98–1.00) |
| Planners P1-a | dropping the separation package saves 3–15 % travel | **falsified** (1.01, 0.99, 0.87×) |
| Planners P1-b | lanes-first costs > 1.3× | passed (1.40–2.54×) |
| Planners P1-c | one-lane sweep certifies 0/60 | passed |
| Planners P1-d | three-lane sweep ≥ 15/20 on Aurajoki and Lapuanjoki | **falsified on Aurajoki** (0/20; a few lattice-hole cells) |
| Planners P1-e | sweep + repair ≥ 17/20 everywhere | **partly falsified** (one-lane + repair 10/20 on Lapuanjoki) |
| Planners P1-f | 0 false completions | passed |
| GIS reaches | predictor right on ≥ 5 of 6 reaches; W1G ≥ 9/10 per reach | passed (5 of 6; 19–20 of 20) |
| Pose error H1 | ≥ 14/15 certified per level | passed (15/15 at every level) |
| Wrong prior H1 | frontier ≥ 11/12 at \|δ\| ≤ 20 m | **falsified** (10/12; the survey was complete, the return was not confirmed) |
| Wrong prior H3 | three-lane sweep ≤ 3/18 | **falsified** (6/18) |
| Clearance | ≤ 3 runs per 60 below the 3 m margin, none below 2 m | passed (0/500 in mission flight) |
| TE-1 separation | closest approach ≥ 10 + 2e − 1e-8 m in every run | as written **falsified** by 1–3 mm in 8/120 runs (E9 audit on the 1 cm-rounded stored trajectory); the executor's full-precision minimum passes in every run |
| TE-2 certification | ≥ 18/20 per reach and arm, 0 false | passed (no decrease; Lapuanjoki W1GT2 improves from 19/20 to 20/20) |
| TE-3 cost | travel within [0.97, 1.10] (e = 1) and [0.97, 1.20] (e = 2), non-decreasing in e | **falsified**: Lapuanjoki 0.94× and 0.91× (cheaper with the bound) |
| TE-4 mechanism | filter-modified steps rise with e on every reach | **falsified** on Lapuanjoki (18 → 16 → 15) |
| LH-1…LH-5 | 10 valid outcomes ≤ 12 launches; ≥ 4/5 certified per reach, 0 false; IoU ≥ 0.85, recall ≥ 0.95; separation ≥ 10 m, readback ≤ 1 cm; travel ratio in [0.9, 1.4] | all passed (9/10 certified, IoU 0.98–0.99, readback 9 × 10⁻⁵ m) |

Results: [RERUN_RESULT_W4G_C8SG_C6AG_C1G.md](research/survey/RERUN_RESULT_W4G_C8SG_C6AG_C1G.md),
[RERUN_RESULT_P1G_C9G.md](research/survey/RERUN_RESULT_P1G_C9G.md). Evidence: run summaries,
analyses and audits under `results/analysis/RERUN-W1G/`, and raw-output hashes in its `MANIFEST.json`.

## Safety history (F5–F11)

An audit sampled every flown path at 0.5 m against the prior canopy and terrain surface. It found that the
separation filter could move a target without re-checking its clearance. Each fix had its own protocol and was
audited on the same 60 development runs ([T5](paper/tables/T5_safety_history.md)):

| step | fix | protocol / result |
|---|---|---|
| F5 | re-check clearance after the separation filter; an unsafe moved target becomes a hold | [protocol](research/survey/SAFETY_COMPOSITION_PROTOCOL_F5.md) · [result](research/survey/SAFETY_COMPOSITION_RESULT_F5.md) |
| F8 | stranded-UAV rule | [diagnosis](research/survey/STRANDED_UAV_DIAGNOSIS_F8.md) · [result](research/survey/STRANDED_UAV_RESULT_F8.md) |
| F9 | launch guard | [protocol](research/survey/LAUNCH_GUARD_PROTOCOL_F9.md) · [result](research/survey/LAUNCH_GUARD_RESULT_F9.md) |
| F10 | provable path probes, two-sided 30 m launch search, checked recovery fallback → **W1G** | [protocol](research/survey/CONSERVATIVE_PROBES_PROTOCOL_F10.md) · [result](research/survey/CONSERVATIVE_PROBES_RESULT_F10.md) |
| F11 | launch relocation, router-leg probes → W1H, **rejected**: it broke return-to-station in 6 of 60 runs | [protocol](research/survey/SAFETY_CLOSURE_PROTOCOL_F11.md) · [result](research/survey/SAFETY_CLOSURE_RESULT_F11.md) |

Freeze decision: [CONFIGURATION_FREEZE_W1G.md](research/survey/CONFIGURATION_FREEZE_W1G.md).

Corrections to earlier claims are dated and never edit the original results:
[ERRATA_2026-10-14.md](research/survey/ERRATA_2026-10-14.md) and
[ERRATA_2026-10-15.md](research/survey/ERRATA_2026-10-15.md). The full record of predictions is in
[PREREGISTRATION_LEDGER.md](research/survey/PREREGISTRATION_LEDGER.md). Some links inside these
historical documents refer to records outside this export.

LH holds out rivers from segmenter fine-tuning, not from earlier planner experiments. See the
[2026-10-18 wording errata](research/survey/ERRATA_2026-10-18.md).
