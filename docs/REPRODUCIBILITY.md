# Reproduction guide

The [README](../README.md) contains executable commands for a Linux checkout. Install Git, FFmpeg and Python with venv. The packaged Python modules alone omit campaign scripts, worlds and evidence. Keep all raw output roots outside the checkout. Use a fresh directory for each independent run.

| Mode | Entry point | Review status |
|---|---|---|
| Portable | demo.py and src/river_survey | Run recount and synthetic planning round verified. This compatibility example is separate from the campaign code. |
| Recorded analysis | tests/test_rerun_w1g_analysis.py and tests/test_margin_and_live_evidence.py | Rebuilds offline, tracking-margin and live statistics from saved records. |
| Paper outputs | tools/paper | Five tables and four figures regenerated. See SOURCES.json under docs/paper for inputs. |
| CPU mission | scripts/check_one_run.sh | Ounasjoki, ideal labels, W1G draw 21. Decisions matched within the comparator's rounding rules. |
| Full CPU campaign | scripts/run_frozen_campaign.sh | All 1,064 offline missions replayed. Four rebuilt analysis JSON files matched the archived bytes. |
| GPU mission | tools/live/heldout_live_campaign.py | Lapuanjoki draw 21 replayed locally with the original assets. 21 steps, 65 captures, 1432.4 m fleet travel, observation coverage 1.0 and map IoU 0.99261015 matched the archive. One earlier attempt failed memory admission before scoring. |
| Training and world construction | tools/map_assisted and unreal | External training frames, source GIS and engine installation required. No rebuild verified. |

## Evidence access

The approximately 106 GiB of raw offline replay outputs remain in local research storage outside Git. The repository includes processed mission records, original checksums, analysis code and one compact reference run. To request an examination copy, contact the author via the [GitHub profile](https://github.com/khanhhado1208) and identify the revision, family, reach, arm and draw or seed. Access depends on retention and redistribution rights. Do not send private information in a public issue. The CPU campaign can regenerate the offline records without access to this archive.

## Comparing results

On 30 December 2026 the local review replayed all six families in a fresh external output tree. The first process ended after 20 scored rows. A later workstation restart stopped execution at 224. Six interrupted output directories from the two interruptions were kept outside the analysis. Completed rows were resumed by path. Independent families ran concurrently with the same driver arguments, one OpenBLAS thread per process and the original draw file. No interrupted attempt was counted as an extra trial.

The verification command in the README compared all 1,064 identities, terminal statuses and summary fields except output paths and elapsed wall time. Discrete fields matched exactly. Numeric scores agreed within the relative tolerance of 10⁻¹². All four fresh analysis files matched their counterparts under results/analysis/RERUN-W1G byte for byte. This check covers the original outcomes, including failed recovery and premature certification.

A separate array comparison against the external originals found exact equality for the state grid and five count arrays in every mission (6,384 arrays). The 1,064 task_z_max.npy height arrays differed by at most 3.553 × 10⁻¹⁵ m in finite cells, within the original 10⁻⁹ absolute and relative tolerances. The archived and replayed Oulankajoki draw 1 outputs generated identical comparison videos and final images. This comparison does not imply byte identity of every raw frame or event log.

The archived W1G suite has 1,064 terminal rows. The runner resumes by output path in each summary. After an interruption move incomplete directories out of the way and preserve any partial logs before resuming with the same absolute root. A zero process exit alone cannot establish completeness. Check all six family counts in [Experiments](EXPERIMENTS.md) and check for scoring errors before analysis. Compare new analyses against results/analysis/RERUN-W1G. The archive tests use the original records.

The export redacts local paths. For summaries and launches, original_sha256 in each W1G, TE and LH manifest preserves original hashes while sha256 identifies the redacted copies. Most other entries refer to external records. For each row, append /result.json to its out or run_dir identifier and look it up in the adjacent termination.json. This links each archived mission to its original digest, termination detail, recovery status and contract. The original source was inspected locally. A hash cannot replace the underlying file for an independent reanalysis.

### Replay the separation comparison

After the full CPU campaign, use the same external RUNS directory and FFmpeg. This command renders the synchronized trajectory segments for the two Ounasjoki runs. The output directory must be new.

```bash
python tools/map_assisted/replay_separation_video.py --before "$RUNS/rerun-p1-g-001/ounasjoki_019_ideal_d21" --after "$RUNS/rerun-w4-g-001/ounasjoki_W1G_ideal_d21" --before-label '019' --after-label 'W1G' --world ounasjoki --title 'Ounasjoki, draw 21' --footer 'Offline simulation | Recorded endpoints and minimum segment separation' --out "$RUNS/visuals/separation"
```

## Live replay with authorised assets

Request the original Linux packaged worlds, matching plugin and saved SegFormer directory from the research custodian. No public asset download is established. The Unreal project provides native source and configuration only. A source build cannot be assumed equivalent to the recorded packages. Use Unreal 5.2.1, the Project AirSim 1.0.1 simulator distribution and a separate backend environment with the 1.0.2 Python client. Keep GPU inference in a separate CUDA-enabled environment with torch 2.11 and transformers 4.57.6. A clean controller and worker installation reproduced Lapuanjoki draw 21 using pre-existing packaged assets.

The [Project AirSim release](https://github.com/iamaisim/ProjectAirSim/releases/tag/v1.0.1) documents the client version. Obtain the matching Unreal Engine build through [Epic](https://www.unrealengine.com/download) if authoring worlds. Replaying a packaged world uses its bundled runtime. The CPU launcher uses Python 3.10, the backend uses 3.11 and the worker uses 3.10 with CUDA 13.0 PyTorch. The two clean virtual environments in the README use separate NumPy versions. Do not install the CPU package into the controller environment.

Set ASSETS to the absolute root containing the authorised files below. Preserve filenames, executable permissions and the other files of each complete Linux package.

- Lapuanjoki uses `generalization-020-pass2/packaged/Linux/HadoRiverPilot006/Binaries/Linux/HadoRiverPilot006`.
- Aurajoki uses `transfer-aurajoki-013/packaged-transfer-013/Linux/HadoRiverPilot006/Binaries/Linux/HadoRiverPilot006`.
- Under `models/segformer_b4_water_ounasjoki/` provide config.json, preprocessor_config.json and model.safetensors. Check the latter with `sha256sum "$SURVEY_WATER_CHECKPOINT/model.safetensors"` after exporting the variables.

Expected weight digest `05466a0ca4ed4c6474a8c34ad43a2bf00022312e92b993740e255806b858b5f7`. Keep the processor and model configuration with the weights. The driver generates a three-UAV launch scene from the configured draw, checks launch geometry and starts the renderer. The backend supplies pose, RGB and depth. The worker produces water labels. The mission evaluates feasible actions and the map predicate. Inspect launches.json for invalid starts before interpreting summary.json. Only valid missions enter scoring. Keep resource guards enabled.

## Rebuilding external inputs

See [notices](../THIRD_PARTY_NOTICES.md) for providers. The derived CPU inputs are included. For GIS preprocessing install `python -m pip install -e '.[gis]'` and inspect world_build_020.py and transfer_world_inputs.py under tools/map_assisted for required layer schemas and coordinate transforms. The [Lapuanjoki build profile](../configs/development/generalization_020/build_profile.json) references the preserved selection and pass structure. Resolve workspace and source raster paths against your authorised copy. The native source omits the original editor content and third-party packages. Original source-layer snapshots, authoring workspaces and cooked Unreal content are outside the export. For the verified replay the packaged terrain is already prepared. The driver reads the three-UAV scene, robot configuration and prior from configs/development/generalization_020. Rebuilding the world is a separate, unverified procedure.

For training, obtain the three original mission frame trees identified by MISSIONS in m10_finetune_cv.py and the matching footprint_task_measure_01/P_TASK_3067.geojson under results/analysis/CORRIDOR-SCREEN-007. The base model requires its own access terms. Use a disposable checkout because training writes metadata into results. With those inputs, run the following in a fresh workspace using the training environment. The recorded folds and settings are in results/analysis/MAP-M10-FINETUNE-CV. Retraining does not establish checkpoint identity.

```bash
for mode in labels cv final; do
  ".perception/bin/python" tools/map_assisted/m10_finetune_cv.py "$mode" --work "$PWD/../training" || break
done
```

## Software verification

The 291 cases at revision 3681edd passed in Python 3.10. Grouped by primary test module, the counts were as follows.

- 50 observations, camera geometry, projection and prior frame checks.
- 57 semantic evidence, mapping, workload propagation, sampling and below-plane extent checks.
- 83 prior geometry, routing, allocation, workload, resolution, utility and sweep cases.
- 22 joint safety, separation audit and tracking contract cases.
- 44 mission and portable cases, including connected branches, frontier loss, target selection, clearance, stopping and budget rejection.
- 27 scoring, perturbation, statistics, equivalence and archived-result regression cases.
- 8 replay, dashboard and timing cases.

The restored backend and renderer tests add 15 passing cases covering capture lineage, stale frames, partial execution, resources and actor acknowledgements. Two historical CLI preflight cases failed because the port_open interface was missing when exercised against the reduced helper. The review suite explicitly skips those two because the legacy standalone supervisor is absent. Both passed against the archived supervisor at 3caad8c9. The final supported suite recorded 306 passed, 2 skipped, no xfails or unexpected failures. The tests do not train a model, qualify flight hardware or execute the entire simulator campaign.

## Local verification and limitations

The reference replay matched the archived decisions with rounding differences. The mission loop and grid scorer matched the original parsed functions after path and naming substitutions. This comparison does not certify every helper. The original Lapuanjoki verification had a prelaunch memory rejection and a successful retry. The clean controller and worker environments subsequently reproduced the same scored mission. These are verification runs and do not increase the scientific sample size. See [the replay record](../results/analysis/live-heldout/replay_d21.json).
