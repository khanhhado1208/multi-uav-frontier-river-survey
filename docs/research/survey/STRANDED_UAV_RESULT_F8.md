# F8 result: the stranded rule removes every early stop; launch-pose violations remain (by design)

> **Erratum 2026-10-15:** the clearance numbers here came from a 2 m audit that shared the planner's blind spot, and launch moves were not audited; corrected in [ERRATA_2026-10-15.md](ERRATA_2026-10-15.md).

Protocol: [STRANDED_UAV_DIAGNOSIS_F8.md](STRANDED_UAV_DIAGNOSIS_F8.md) (diagnosis and fix protocol before
implementation). Implementation `9a0980db` (contract W1SR = W1S + stranded rule); identity: W1 and W1S
reproduce bit for bit. 60 runs (W4 ideal draws, three connected reaches), paired with the F5 W1S runs.
Raw `external/research-artifacts/f8-w1sr-001/`; `results/analysis/F8-STRANDED/`.

| reach | certified W1SR (W1S) | early stops | travel W1SR/W1S [95 % CI] | false completions | separation min |
|---|---|---:|---|---:|---:|
| Ounasjoki | 20/20 (20/20) | 0 | 1.000 (identical runs) | 0 | 10.003 m |
| Aurajoki | 20/20 (20/20) | 0 | 1.000 (identical runs) | 0 | 10.001 m |
| Lapuanjoki | **20/20 (17/20)** | 0 | 1.000 [0.985, 1.015] | 0 | 10.001 m |

The rule triggered in five Lapuanjoki runs (d01, d07, d11, d13, d20): UAV 3, launched below the
clearance margin, was withdrawn at step 2 and the other two completed the survey. On Ounasjoki and
Aurajoki it never triggered, so those runs equal W1S exactly.

- **F8-a (no early stop from blacklisting a safe goal) — passed:** 0 early stops of any kind.
- **F8-b (certification ≥ W1S; ≥ 19/20 on Lapuanjoki) — passed** (20/20).
- **F8-c (travel interval within [0.95, 1.10]) — passed.**
- **F8-d (0 runs below the clearance margin) — falsified:** the same 9 launch-pose violations as F5
  (minimum 1.34 m); W1SR does not move launches. Addressed by F9 (launch guard, contract W1F).

Logging note: under the stranded rule the event log still labels the failed step "goal blacklisted"
although the goal is kept; the report's `stranded` field and the blacklist itself are correct. The
label is fixed only in a future contract version, to keep W1SR's logs reproducible.
