# Paper and thesis tables and figures

Generated, never typed by hand. Rebuild with the CPU environment in the execution guide:

```bash
python tools/paper/build_tables.py     # tables/T*.md (repository) and tables/T*.tex (thesis; booktabs + graphicx)
python tools/paper/build_figures.py    # figures/F*.pdf (thesis) and figures/F*.png (repository)
pytest tests/test_paper_artifacts.py   # rebuilt tables must equal the committed ones; headline numbers checked
```

`SOURCES.json` records the sha256 of every evidence file used. Scope of every number: offline CPU simulation,
three UAVs, 450 m reaches, frozen configuration W1G, kinematic moves, flat renderer, ideal or calibrated-noise
labels. No flight dynamics, wind or real imagery.

| item | content | result document | protocol | source (`results/analysis/`) |
|---|---|---|---|---|
| [T1](tables/T1_certification_reliability.md) · [F1](figures/F1_certification_reliability.png) | certification reliability per reach, ideal and noisy labels | [RERUN_RESULT_W4G_C8SG_C6AG_C1G.md](../research/survey/RERUN_RESULT_W4G_C8SG_C6AG_C1G.md) | [RERUN_ON_W1G_PROTOCOL.md](../research/survey/RERUN_ON_W1G_PROTOCOL.md) | `RERUN-W1G/w4g_analysis.json`, `F10-CONSERVATIVE-PROBES/paired_w1g_vs_w1f.json` |
| [T2](tables/T2_planner_comparison.md) · [F2](figures/F2_planner_cost_vs_reliability.png) | planners under the same certificate, paired by start pose | [RERUN_RESULT_P1G_C9G.md](../research/survey/RERUN_RESULT_P1G_C9G.md) | [PAIRED_BASELINES_PROTOCOL_P1.md](../research/survey/PAIRED_BASELINES_PROTOCOL_P1.md) | `RERUN-W1G/p1g_analysis.json` |
| [T3](tables/T3_gis_reach_benchmark.md) | six GIS-truth reaches; sweep predictor committed before the runs | [RERUN_RESULT_P1G_C9G.md](../research/survey/RERUN_RESULT_P1G_C9G.md) | [REACH_BENCHMARK_PROTOCOL_C9.md](../research/survey/REACH_BENCHMARK_PROTOCOL_C9.md) | `RERUN-W1G/c9g_analysis.json` |
| [T4](tables/T4_robustness.md) · [F4](figures/F4_pose_error_robustness.png) | label noise, pose error, wrong GIS prior | [RERUN_RESULT_W4G_C8SG_C6AG_C1G.md](../research/survey/RERUN_RESULT_W4G_C8SG_C6AG_C1G.md) | [RERUN_ON_W1G_PROTOCOL.md](../research/survey/RERUN_ON_W1G_PROTOCOL.md) | `RERUN-W1G/c8s_c6a_c1_analysis.json` |
| [T5](tables/T5_safety_history.md) · [F3](figures/F3_clearance_safety_history.png) | clearance-safety history W1 → W1G (frozen) → W1H (rejected) | [SAFETY_CLOSURE_RESULT_F11.md](../research/survey/SAFETY_CLOSURE_RESULT_F11.md) | [SAFETY_CLOSURE_PROTOCOL_F11.md](../research/survey/SAFETY_CLOSURE_PROTOCOL_F11.md) | `F11-SAFETY-CLOSURE/` |

Naming: `T<n>`/`F<n>` follow the paper order; the rest of the name says what is measured. Historical
configuration identifiers (W1G, W3S3G, …) appear in parentheses for traceability to the protocols.
