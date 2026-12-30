# Preregistration and amendment ledger (frontier core, W- and C-families)

Every family: protocol committed → implementation → runs → result. Times are local git commit times
(`git log --diff-filter=A`); they are not third-party timestamps (an external deposit of protocol files
and commit hashes is planned, fix list F3). Outcomes are copied from the result files and the errata
([ERRATA_2026-10-14.md](ERRATA_2026-10-14.md)); "falsified" means the preregistered prediction failed.

## Protocol before implementation and result

| family | protocol (commit, time) | implementation first commit | result (commit, time) |
|---|---|---|---|
| W6 lattice | `133a38e5` 10-13 01:17 | (contract only) | `24738b75` 01:29 |
| W1 separation | `090c679b` 10-13 01:25 | `a5a91492` 01:41 | `9369be60` 01:51 |
| W2 map scoring | `090c679b` 10-13 01:25 | `870bfbe9` 01:32 | `3fd5615f` 01:36 |
| W3 known-map baselines | `267adb07` 10-13 01:44 | `daff049a` 01:55 | `97c18cc6` 02:05 |
| W4 perturbation | `6e5fe412` 10-13 01:59 | `125a0034` 02:04 | `b7cbb317` 03:26 |
| C0 sweep-then-repair | `52878b87` 10-13 02:47 | (contracts) | `43a4c740` 02:53 |
| C6a pose error | `f3e03b32` 10-13 02:54 | `87f7d969` 02:54 | `b7cbb317` 03:26 |
| C1 prior error | `cdfdfb11` 10-13 03:12 | `fc936e07` 03:13 | `b7cbb317` 03:26 |
| W1L live probe | `343d77a0` 10-14 04:24 | (launcher, earlier) | `746ceb47` 04:28 |
| R1 recording | `a9fbaf1f` 10-14 14:34 | (recorder, earlier) | `7b4058f2` 14:44 |
| C4 utility assignment | `0426403a` 10-14 15:53 | `07145f19` 15:54 | `be78f166` 16:31 |
| C9 reach benchmark | `2d2c5da1` 10-14 15:59 | `fb0b4ddb` 16:00 | `886c1b04` 17:01 (predictions `99f1871d` before runs) |
| C8 perception | `59ff116c` 10-14 18:15 | `66f09a0b` 18:16 | `fd89867b` 18:20 |
| C8-S noise sensitivity | `NOISE_SENSITIVITY_PROTOCOL_C8S.md` | `57da3069` | running |
| P1 paired baselines | `d406f011` | (existing contracts) | running |

## Hypotheses and outcomes

| family | hypothesis | outcome |
|---|---|---|
| W6 | H1 defect visible, ≥ 1 % of observed cells | **falsified in magnitude** (0.06–0.27 %/mission), confirmed in kind |
| W6 | H2 fix removes interior holes | passed |
| W6 | H3 ≤ 5 % change, no terminal change | **falsified** on two of three cells; stride 8 not adopted |
| W1 | H1 separation ≥ 10 m by construction | passed (full precision; see errata E2 for the audit resolution) |
| W1 | H2 cost ≤ +8 % travel | **falsified** (+7–13 %, single draws; P1 re-measures) |
| W2 | H1 IoU ≥ 0.95 | **falsified under the preregistered region** (0.94; 0.88–0.90); passes (0.981–0.992) under the corrected span-band region, changed after the first pass — post hoc, disclosed |
| W3 | H1 S1 certifies; H2 S3 certifies on narrow reaches; H3 lanes-first within ±15 % | **all falsified**; H4 passed |
| W4 | H1 certification ≥ 19/20 per cell | **falsified** on two cells (Aurajoki noise 18/20, Lapuanjoki ideal 17/20) |
| W4 | H2 0 false completions in 160 runs | **falsified** (39, all Oulankajoki); 0 of 114 certified on the connected reaches under W4-A1, 33 under the original recall definition |
| W4 | H3 dispersion | **falsified** on Lapuanjoki (CV 17.5 % / 18.4 %), passed on three reaches |
| W4 | H4 paired comparison with S1 | not run (P1 runs it) |
| W4 | H5 separation ≥ 10 m | passed (errata E2) |
| C0 | H1 both arms certify | passed |
| C0 | H2 best arm ≤ 0.85 × F-W1 travel on every reach | **falsified** (0.89–0.91, single draws; P1 re-measures paired) |
| C6a | H1 ≥ 14/15 certified per level | **falsified** (12, 13, 13; all failures on Lapuanjoki) |
| C6a | H2 map fidelity; H3 no false completion | passed |
| C1 | H1 F-W1 certifies ≥ 11/12 at |δ| ≤ 20 m | passed (11/12) |
| C1 | H2 F-W1 travel within +25 % of δ = 0 | **falsified** on Lapuanjoki |
| C1 | H3 S3 certifies ≤ 3/18 | **falsified** (8/18) |
| C4 | H1–H4 | passed; restated with the draw as unit: no detectable difference, equivalence within ±5 % on 2 of 4 reaches |
| C9 | H1 S3 rule ≥ 5/6 | **falsified** (4/6: Loimijoki unflyable lane; Muonionjoki disconnected water) |
| C9 | S1 uncertified everywhere (A1) | confirmed (0/60) — confirms the W6 lattice-hole mechanism; not an independent success because A1 was outcome-informed |
| C9 | H2 frontier certifies ≥ 9/10 | passed; 20 of 60 certificates false (C = 2 reaches), as flagged before running |
| C9 | H3 | mixed (fails on Loimijoki, coverage 0.992) |
| C8 | H1 other runs, same river | **not testable** (archived runs were replays, A1–A2) |
| C8 | H2 frozen-config recording | 3 of 4 checks (false water −21 %) |
| C8 | H3 other river | 2 of 3 checks (false water ×2.26) |

## Amendments

| amendment | when | what | outcome-informed? |
|---|---|---|---|
| W1-A1 | during W1 | recovery convergence legs (the protocol's declared fallback) | yes (Oulankajoki recovery unconfirmed) |
| W1-A2 | during W4 (run 82 crash) | 1e-8 m tolerance at the buffer | yes (a crash), affects runs ≥ 82 only |
| W2 region | after first scoring pass | span band instead of dilated truth | **yes; changes the verdict** |
| W4-A1 | before any W4 run | false completion by observation coverage, not label recall | no; but it changes the count 33 → 0 |
| C9-A1 | before C9 runs, after the retro check | S1 judged by mechanism | yes (retro check on known reaches) |
| C8-A1, A2 | after the first C8 measurement | exclude replays of the calibration mission | yes (contamination found) |

## Successor rows (2026-10-15)

| family | protocol | outcome |
|---|---|---|
| C4 restated (draw unit) | UTILITY_ASSIGNMENT_RESULT_C4.md | no detectable difference; equivalence ±5 % on 2/4 reaches |
| C8 / C8-S | PERCEPTION_REALISM_PROTOCOL_C8.md (A1, A2 outcome-informed), NOISE_SENSITIVITY_PROTOCOL_C8S.md | C8 H1 not testable, H2 3/4, H3 2/3; C8-S all passed |
| F5, F8, F9, F10, F11 | the five safety protocols | F5-a, F8-d, F9-a, F9-c, F10-a, F10-b, F11-c, F11-g **falsified**; freeze rule selected W1G |
| E8 errata | ERRATA_2026-10-15.md | the 2 m audit shared the planner's blind spot; launch moves unaudited; C9 Loimijoki mechanism corrected |
| Re-run on W1G | RERUN_ON_W1G_PROTOCOL.md (`6dac6278`) | W4-G, C8S-G, C6a-G passed; P1-a, P1-d (Aurajoki), P1-e (one-lane + repair) **falsified**; C9-G predictor 5/6 (H1 passed); C1-G H1 and H3 **falsified** |
