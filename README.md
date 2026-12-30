# Multi-UAV semantic river survey with frontier-based exploration

**Thi Khanh Ha Do · University of Turku · MSc research in progress**

When can three UAVs stop surveying a river? The fleet can follow a connected channel until the shared map has no significant frontier. A separate pool may never appear on that map. This simulation study tests how often a map-based stopping decision agrees with observation coverage measured afterwards against an independent reference mask.

## Watch a survey

[![Ounasjoki simulation with three UAVs and the shared map at five times speed](docs/media/survey_demo_5x.gif)](https://raw.githubusercontent.com/khanhhado1208/multi-uav-frontier-river-survey/main/docs/media/supplementary_video.mp4)

[Watch or download the 2 min 29 s video](https://raw.githubusercontent.com/khanhhado1208/multi-uav-frontier-river-survey/main/docs/media/supplementary_video.mp4) · [Full dashboard image](docs/media/planning.png) · [Disconnected-water failure](docs/media/oulankajoki.png) · [Recording provenance](docs/media/ASSEMBLY.json)

The opening sequence is a recorded Unreal Engine and Project AirSim mission on Ounasjoki, a training river. The R4 demonstration is unscored. The video also contains offline replays with evaluator-only water truth. In the shifted-prior segment, “complete” refers to the map predicate. Recovery succeeded in 14 of 18 frontier runs.

![Recorded planning step 13 with RGB images, predicted water outlines, task grid, frontiers and selected targets](docs/media/planning.png)

The yellow outlines show SegFormer predictions. Lines trace executed endpoints. Stars identify selected observation targets. The map is the snapshot after step 12, immediately before planning step 13.

## Method and repository layout

1. Three simulated UAVs acquire aligned RGB, depth and pose. A [SegFormer worker](tools/water_segformer_worker.py) estimates water labels.
2. The [mission](tools/map_assisted/survey_mission.py) projects samples into a common metric frame. The [shared map](src/semantic_uav_coverage/spatial_task_map.py) retains observations and identifies frontiers adjacent to the mapped channel.
3. The planner selects viewpoints, computes A* routes and assigns targets subject to return, image and separation constraints. The controller executes staged kinematic movements.
4. The mission records map closure and recovery separately. The [evaluator](tools/map_assisted/map_scoring_w2.py) measures which reference water cells were observed and how accurately water was labelled.

[Method and equations](docs/METHOD.md) · [Experiments and evidence](docs/EXPERIMENTS.md) · [Limitations](docs/LIMITATIONS.md)

| Directory | Contents |
|---|---|
| [src](src) | Research modules and the portable example |
| [tools/map_assisted](tools/map_assisted) | Controller, simulator adapters, baselines, campaign drivers and scoring |
| [tools/live](tools/live) and [unreal](unreal) | Live launcher, dashboard and native project source |
| [configs](configs) and [data](data) | Draws, priors, scenes and derived terrain inputs |
| [results](results) and [docs/paper](docs/paper) | Recorded evidence, generated tables and figures |
| [tests](tests) | Software verification and regression tests |

## Install and run on CPU

Use Linux, Git and Python 3.10 with venv. The CPU example needs no simulator or GPU. Install FFmpeg for the video commands.

```bash
git clone https://github.com/khanhhado1208/multi-uav-frontier-river-survey.git
cd multi-uav-frontier-river-survey
unset PYTHONPATH
python3.10 -m venv .venv
source .venv/bin/activate
python -m pip install -e '.[test,gis]'
python -m pip check
python demo.py
python -m pytest -ra -q
make check-run
make tables figures
```

The demo recounts [90 selected records](runs.csv) and proposes three targets on a synthetic fixture. Expect one significant frontier and an open map. The reference check runs a complete offline Ounasjoki mission and compares it with the archived draw 21. The paper commands rebuild five tables and four figures.

## Reproduce the offline experiments

Run from the root with the CPU environment active. Use an absolute output directory **outside** the checkout. The full campaign needs approximately 106 GiB of output space and 4.3 CPU-hours on the original machine. For just two cases use a fresh directory and the following commands.

```bash
export RUNS="$(mktemp -d)"
export OPENBLAS_NUM_THREADS=1
python tools/map_assisted/w4_campaign.py --root "$RUNS/rerun-w4-g-001" --arms W1G --worlds ounasjoki --strata ideal --first-draw 21 --draws 1
python tools/map_assisted/w4_campaign.py --root "$RUNS/rerun-w4-g-001" --arms W1G --worlds oulankajoki --strata ideal --first-draw 1 --draws 1 --oulankajoki-inputs data/oulankajoki_inputs_018
```

For all six families, start in a new directory. Keep its absolute path for resumption. The runner skips rows already in the corresponding summaries.

```bash
export RUNS="$(mktemp -d)"
OPENBLAS_NUM_THREADS=1 PYTHON=python scripts/run_frozen_campaign.sh
python scripts/verify_campaign.py "$RUNS"
PYTHONPATH=src python tools/map_assisted/rerun_w1g_analysis.py --raw "$RUNS" --out "$RUNS/analysis"
```

### Visualise a premature stop

![Oulankajoki offline map with missed water shown in red](docs/media/oulankajoki.png)

On Oulankajoki development draw 1 the fleet certified its mapped task after 32 steps. It observed **67.01%** of reference water. Red areas remained unseen. This replay shows recorded endpoints and the final observation map. It requires FFmpeg on PATH and a new output directory.

```bash
python tools/map_assisted/replay_comparison_video.py --left "$RUNS/rerun-w4-g-001/oulankajoki_W1G_ideal_d01" --left-label 'W1G Oulankajoki, draw 01' --world oulankajoki --title 'Disconnected water after map closure' --footer 'Offline simulation | Ideal labels | Evaluator reference shown' --note 'The mission certified its map. Red cells show reference water that was never observed.' --out "$RUNS/visuals/oulankajoki"
```

Open `$RUNS/visuals/oulankajoki/comparison.mp4` or `final_reveal.png`. To render the dashboard from the original R4 recording package, run `python tools/live/render_snapshot.py "$R4_RUN" --step 13 --out "$RUNS/planning.png"`. R4 requires its archived intermediate snapshots.

## Run the three-UAV photorealistic mission

The verified route uses an NVIDIA GPU, Vulkan, the original Linux packaged GIS world and a matching water checkpoint. **The cooked maps and trained weights require separate authorised access.** The [asset guide](docs/REPRODUCIBILITY.md) lists the exact paths, preparation requirements and checksums. A stock simulator alone cannot supply this river scene.

Create separate controller and inference environments. Keep the CPU environment active for the launcher.

```bash
python3.11 -m venv .backend
.backend/bin/python -m pip install projectairsim==1.0.2 numpy==2.2.6 shapely==2.1.2 pillow==12.3.0 pyproj==3.7.2
.backend/bin/python -m pip check
python3.10 -m venv .perception
.perception/bin/python -m pip install torch==2.11.0 torchvision==0.26.0 transformers==4.57.6 numpy==1.26.4 pillow==11.3.0
.perception/bin/python -m pip check
export HADO_PACKAGE_ROOT="${ASSETS:?set ASSETS to the absolute package root}"
export SURVEY_WORKER_CMD="$PWD/.perception/bin/python"
export SURVEY_MISSION_PYTHON="$PWD/.backend/bin/python"
export SURVEY_WATER_CHECKPOINT="$ASSETS/models/segformer_b4_water_ounasjoki"
export LIVE="$(mktemp -d)"
python tools/live/heldout_live_campaign.py --out "$LIVE" --worlds lapuanjoki --draws 21 --dry-run
python tools/live/heldout_live_campaign.py --out "$LIVE" --worlds lapuanjoki --draws 21 --max-launches 1
```

The driver generates the three spawn poses, starts the off-screen renderer, connects the controller, executes W1GL and scores valid runs. Leave ports 8989 and 8990 free. Check `launches.json` before `summary.json`. The latter contains the mission directory, with `result.json`, trajectories, `mission_events.jsonl`, task grids and capture files. A launch rejected before the first step yields no survey score.

## Recorded outcomes and limitations

The [reproduction check](docs/REPRODUCIBILITY.md#comparing-results) covered all 1,064 offline missions. All four analysis files matched the archived versions byte for byte. The table below highlights the ideal-label confirmatory subset and the separate live study. The Lapuanjoki replay contributes no extra trial.

| Population | Terminal certifications | Certified below 99% observation |
|---|---:|---:|
| Connected reaches, ideal labels, draws 21–40 | 59/60 | 0 |
| Oulankajoki, ideal labels, draws 21–40 | 20/20 | 20 |
| Live simulation on two rivers excluded from segmentation fine-tuning | 9/10 | 0 |

![Observation coverage on the 80 confirmatory ideal-label records](coverage.png)

The cross marks a Lapuanjoki run with full reference observation but no feasible continuation. Two live launch-guard movements fell below 2 m of clearance, with a minimum of −2.28 m. Kinematic movement can pass through obstacles. These results establish neither physical flight safety nor river-wide completeness from map closure. Repeated start poses on the same reach cannot establish prevalence across rivers.

See [reproducibility](docs/REPRODUCIBILITY.md) for verified execution modes, external inputs and tests. The evaluator counts distinct reference water cells with a valid observation, independent of the predicted label. Map IoU measures a different property.

## Citation and rights

Use [CITATION.cff](CITATION.cff) and identify the revision. The [MIT licence](LICENSE) applies to authorised project code. [Third-party notices](THIRD_PARTY_NOTICES.md) cover data provenance, models, media and simulator restrictions. This is ongoing MSc research.

Claude Code, OpenAI Codex and ChatGPT provided substantial assistance with implementation, execution, analysis and writing. The author directed the research and is responsible for interpretation.
