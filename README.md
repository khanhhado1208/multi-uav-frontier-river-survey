# Multi-UAV Semantic River Survey with Frontier-Based Exploration

Do Thi Khanh Ha · University of Turku · MSc research in progress

**When can three UAVs stop surveying a river?** A connected channel can lead the fleet to new water as it explores. A separate channel may leave no trace on the shared map. This study compares a stopping decision made from onboard observations with water coverage measured afterwards against a reference mask.

The contribution is an integrated simulation study of how this decision behaves under travel, sensing and separation constraints. This repository provides the core algorithms and selected run records. It supports inspecting individual decisions without the simulator.

```mermaid
flowchart TD
  A[Aligned depth, water labels and pose] --> B[Shared spatial task map]
  B --> C[Channel components and unseen neighbours]
  C --> D{Map closure?}
  D -->|No| E[Frontier and centreline viewpoints]
  E --> F[A* routes and budgeted fleet assignment]
  F --> G[Separation filter and staged motion]
  G --> A
  D -->|Yes| H[Check extent and recover fleet]
  B --> I[Offline coverage evaluation]
  J[Reference water mask] --> I
```

## Run locally

Use Python 3.10–3.12 in a clean virtual environment. From the repository root run

```sh
python -m pip install '.[test]'
python -m pip check
python -m pytest -q
python demo.py
```

[The demo](demo.py) recounts the [recorded runs](runs.csv), then runs one planning round on the synthetic canopy fixture from the viewpoint tests. It proposes three viewpoints while the map remains open. The 100 m fixture uses a straight channel and a supplied obstacle surface. No images are rendered or vehicles flown. [Tests](tests/test_survey.py) also exercise failure cases, including false land labels that hide a lateral frontier.

## Recorded simulation evidence

| Setting | Certified / valid | Certified below 99% observation |
|---|---:|---:|
| Offline, three connected reaches | 59/60 | 0 |
| Offline, Oulankajoki (four water components) | 20/20 | 20 |
| Live simulation, two held-out reaches | 9/10 | 0 |

![Observation coverage by reach for the 80 ideal-label runs](coverage.png)

Each horizontal group shows start draws 21–40 in order. The dashed line marks 99%. The cross on Lapuanjoki marks a run that observed all reference water cells but found no feasible continuation. Conversely, all Oulankajoki runs closed the mapped task with only about two thirds of reference water observed. Repeated starts on one reach demonstrate a failure mode. They cannot estimate its frequency on other rivers.

- **W1G** used exact poses and ideal reference-derived labels on 450 m reaches. Ounasjoki and Aurajoki each certified 20/20, Lapuanjoki 19/20. These are the confirmatory ideal-label records only.
- **W1GL** used a SegFormer water head in Unreal Engine and Project AirSim on Lapuanjoki and Aurajoki, draws 21–25. Neither reach was used for fine-tuning on Ounasjoki. The first of 11 launches failed before any mission step because a robot configuration was missing. Protocol amendment A1 excluded it. The remaining ten include the unsuccessful Aurajoki draw 22.
- **Safety limitation.** Two live launch-guard movements fell below the 2 m clearance requirement, reaching −2.28 m relative to the canopy surface. Blank live guard readings mean no guard flight or an offline row. Kinematic pose commands can pass through obstacles. Certification gives no physical safety guarantee.

The CSV contains selected fields from the frozen campaign summaries and live clearance audit. Recounting uses terminal status for certification and the raw completion flag with coverage below 0.99 for premature closure. The demo cannot regenerate those observations. The simulator adapter, full mission loop, GIS worlds, raw frames, trained weights and GPU inference environment are external.

## From measurements to decisions

1. **Projection.** In [planning.py](src/river_survey/planning.py), `project_with_depth` samples every 12 pixels. For positive finite optical-axis depth $d$, the world point is $p_{WB}+R_{WB}(t_{BC}+R_{BC}dK^{-1}[u,v,1]^T)$. Rotations map camera to body and body to world. Intrinsics use pixels. World distances use metres in a translated EPSG:3067 frame. Survey altitude is 25 m. Capture checks use a 23–27 m height band, 1 m position tolerance and 0.5° attitude tolerance.
2. **Mapping.** `integrate_capture` accepts aligned labels and depth after admission. [SpatialTaskMap](src/river_survey/spatial.py) floors each horizontal coordinate relative to the grid origin at 2 m resolution. Samples within ±1.5 m of the water plane contribute votes. A strict majority marks water. Higher and lower returns have separate counts. They can establish that a cell was seen without measuring water at the plane.
3. **Exploration.** `task_component` selects eight-connected water components intersecting the centreline, falling back to the nearest component when necessary. A frontier cell borders an unseen in-region neighbour. `owed_clusters` includes frontier clusters of at least three cells and unseen centreline groups. `safe_viewpoints` tries offsets and rotated footprints, checking predicted clearance against the 2 m minimum plus a 1 m margin.
4. **Assignment.** `SafeRouter.route` searches a windowed eight-neighbour grid over the 4 m prior surface. It forces the start cell free. A route alone cannot certify clearance along each segment. `residual_assign` exposes the nearest-pair branch of the original mission loop. It greedily selects feasible pairs by routed distance, spacing viewpoints by at least 30 m. Each UAV must satisfy $D_{used}+D_{out}+D_{return}\\leq2160$ m after reserving 10% of 2400 m. The full loop also limits each vehicle to 96 observations and 96 inferences.
5. **Motion.** [joint_filter](src/river_survey/separation.py) constrains simultaneous planar displacements using buffered Voronoi cells. The 10 m nominal separation assumes feasible initial positions and synchronized straight segments, subject to numerical tolerance. The simulator stages motion between decisions. Full launch, clearance composition and recovery logic are outside this extraction.
6. **Stopping.** `certificate` requires nonempty in-region task water, no significant frontier and no unseen centreline cells. Contact with the lateral boundary or a significant adjacent group of water-like below-plane returns can leave extent unresolved. The mission distinguishes that outcome from successful closure. Exhausting available actions alone cannot establish closure.
7. **Evaluation.** [score_grids](src/river_survey/evaluation.py) uses reference water cells $T$ in the flat-ended 300 m buffer around the 450 m centreline. With $O$ the cells having positive plane observation counts, coverage is $|T\\cap O|/|T|$, undefined for empty $T$. Classification errors can affect map IoU without changing this count. The reference mask is unavailable to the planner.

## Attribution and redistribution

The original [MIT licence](LICENSE) is retained. NumPy and SciPy use BSD licences. Shapely uses BSD terms and its wheels include GEOS under LGPL terms. pytest and setuptools use MIT licences. All install separately. No third-party binaries, geographic layers, model files or simulator assets are bundled.

Claude Code, OpenAI Codex and ChatGPT provided substantial assistance with implementation, execution, analysis and writing. Codex prepared this extraction. The author directed the research and is responsible for interpretation.
