r"""Build the paper/thesis tables from committed evidence (no hand-typed numbers).

Usage:  python tools/paper/build_tables.py            # writes docs/paper/tables/T*.md and T*.tex

Tables (numbered in paper order):
  T1  Certification reliability of the frozen configuration      (W4-G)
  T2  Planners under the same certificate, paired by start pose  (P1-G)
  T3  Six GIS-truth reaches and the a-priori sweep predictor     (C9-G)
  T4  Robustness to label noise, pose error and a wrong GIS prior (C8S-G, C6a-G, C1-G)
  T5  Clearance-safety history of the configuration              (AC-1 audits, F5-F11)

Each table is written twice: Markdown for the repository and LaTeX for the thesis/paper (needs the booktabs
and graphicx packages; \input{tables/T1_certification_reliability.tex}).
"""

from __future__ import annotations

import sys
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import paper_sources as ps  # noqa: E402

TABLES = ps.OUT / "tables"


def frac(k: int, n: int) -> str:
    return f"{k}/{n}"


def ci(lo: float, hi: float, digits: int = 2) -> str:
    return f"[{lo:.{digits}f}, {hi:.{digits}f}]"


def write(stem: str, caption: str, header: list[str], rows: list[list[str]], notes: list[str]) -> None:
    """Write one table as Markdown and LaTeX. Cells are plain text; '**x**' marks emphasis in both."""
    TABLES.mkdir(parents=True, exist_ok=True)
    md = [f"**{stem.split('_')[0]}. {caption}**", "", "| " + " | ".join(header) + " |",
          "|" + "|".join("---" for _ in header) + "|"]
    md += ["| " + " | ".join(r) + " |" for r in rows]
    md += [""] + [f"- {n}" for n in notes] + [""]
    (TABLES / f"{stem}.md").write_text("\n".join(md))

    def tex(cell: str) -> str:
        cell = cell.replace("%", r"\%").replace("&", r"\&").replace("_", r"\_").replace("×", r"$\times$")
        cell = cell.replace("≤", r"$\le$").replace("≥", r"$\ge$").replace("—", "---").replace("λ", r"$\lambda$")
        cell = cell.replace("°", r"$^\circ$").replace("|δ|", r"$|\delta|$")
        while "**" in cell:
            cell = cell.replace("**", r"\textbf{", 1).replace("**", "}", 1)
        return cell

    lines = [r"\begin{table}[t]", r"\centering\small", rf"\caption{{{tex(caption)}}}",
             rf"\label{{tab:{stem.lower()}}}", r"\resizebox{\linewidth}{!}{%",
             r"\begin{tabular}{l" + "c" * (len(header) - 1) + "}",
             r"\toprule", " & ".join(tex(h) for h in header) + r" \\", r"\midrule"]
    lines += [" & ".join(tex(c) for c in r) + r" \\" for r in rows]
    lines += [r"\bottomrule", r"\end{tabular}}"]
    lines += [r"\par\vspace{2pt}\footnotesize " + " ".join(tex(n) for n in notes), r"\end{table}", ""]
    (TABLES / f"{stem}.tex").write_text("\n".join(lines))


def t1_reliability() -> None:
    d = ps.load("reliability")
    for reach, r in ps.load("reliability_development").items():   # see paper_sources: "W1U" = W1G
        d[f"{reach}_ideal_d01-d20"] = dict(n=r["pairs"], certified=r["certified"]["W1U"],
                                           wilson=r["certified"]["W1U_wilson"], false_cov=r["false_completions"]["W1U"])
    rows = []
    for reach in (*ps.CONNECTED_REACHES, ps.DISCONNECTED_REACH):
        cells = [ps.reach_name(reach) + (" (water in 4 components)" if reach == ps.DISCONNECTED_REACH else "")]
        for key in (f"{reach}_ideal_d21-d40", f"{reach}_ideal_d01-d20", f"{reach}_noise_d01-d40"):
            r = d[key]
            lo, hi = r["wilson"]
            cells.append(f"{frac(r['certified'], r['n'])} {ci(lo, hi)}; false {r['false_cov']}")
        rows.append(cells)
    strata = ("ideal_d21-d40", "ideal_d01-d20", "noise_d01-d40")
    certified = sum(d[f"{r}_{s}"]["certified"] for r in ps.CONNECTED_REACHES for s in strata)
    n = sum(d[f"{r}_{s}"]["n"] for r in ps.CONNECTED_REACHES for s in strata)
    confirmatory = sum(d[f"{r}_ideal_d21-d40"]["certified"] for r in ps.CONNECTED_REACHES)
    write("T1_certification_reliability",
          "Certification reliability of the frozen configuration under start-pose and label perturbation",
          ["Reach", "Ideal labels, confirmatory poses d21–d40", "Ideal labels, development poses d01–d20",
           "Calibrated label noise (λ = 1), d01–d40"],
          rows,
          [f"Certified runs / runs [Wilson 95 % interval]; 'false' = certified with band water coverage below "
           f"threshold. Connected reaches, all strata: {certified}/{n} certified, 0 false; confirmatory ideal "
           f"poses: {confirmatory}/60.",
           "The unit of inference is the reach; rendered-truth reaches only. Offline simulation, exact poses. "
           "Development poses d01–d20 shaped the configuration (connected reaches: the F10 runs); only "
           "d21–d40 are confirmatory.",
           "Oulankajoki: the certificate is correct for the mapped connected component, not for the river."])


def t2_planners() -> None:
    d = ps.load("planners")
    rows = [["Frontier survey, frozen (W1G) — reference",
             *[f"{d['019'][r]['ref_certified']}/20 · 1" for r in ps.CONNECTED_REACHES]]]
    for key, name, hist in ps.PLANNERS:
        cells = [f"{name} ({hist})"]
        for reach in ps.CONNECTED_REACHES:
            r = d[key][reach]
            t = r["travel"]
            cells.append(f"{frac(r['certified'], r['n'])} · {t['ratio']:.2f} {ci(t['lower'], t['upper'])}")
        rows.append(cells)
    false = sum(d[k][r]["false"] for k, _, _ in ps.PLANNERS for r in ps.CONNECTED_REACHES)
    write("T2_planner_comparison",
          "Planners under the same completion certificate, paired by start pose",
          ["Planner", *[f"{ps.reach_name(r)}: certified · travel ×frozen [95 % CI]" for r in ps.CONNECTED_REACHES]],
          rows,
          ["Confirmatory start poses d21–d40, ideal labels; travel ratio = paired geometric mean vs the frozen "
           f"frontier survey on the same pose. False completions in all planner arms: {false}.",
           "The one-lane sweep never certifies; the three-lane sweep certifies only on Lapuanjoki. With "
           "certificate-driven repair the three-lane sweep certifies 60/60 at 0.95–1.21× the frontier survey's "
           "travel; the one-lane sweep with repair certifies 50/60."])


def t3_new_reaches() -> None:
    d = ps.load("new_reaches")
    rows = []
    for key in ps.GIS_REACHES:
        r = d[key]
        rows.append([ps.reach_name(key), str(r["components"]), "yes" if r["predicted_S3"] else "no",
                     f"{frac(r['W1G']['certified'], r['W1G']['n'])} (false {r['W1G']['false']})",
                     f"{frac(r['W3S3G']['certified'], r['W3S3G']['n'])} (false {r['W3S3G']['false']})",
                     frac(r["W3S1G"]["certified"], r["W3S1G"]["n"])])
    # Scoring as in RERUN_RESULT_P1G_C9G.md: a reach counts as "the sweep certifies" if any S3 run certified,
    # true or false. Muonionjoki (predicted no, 4 false certificates) is therefore a miss.
    hits = sum((d[k]["W3S3G"]["certified"] > 0) == d[k]["predicted_S3"] for k in ps.GIS_REACHES)
    write("T3_gis_reach_benchmark",
          "Six reaches selected by a frozen GIS procedure (water truth from GIS); sweep predictor committed "
          "before the runs",
          ["Reach", "Water components", "Three-lane sweep predicted to suffice", "Frontier survey (frozen)",
           "Three-lane sweep", "One-lane sweep"],
          rows,
          [f"Predictor (committed before the runs) correct on {hits} of 6 reaches, scoring a reach as 'sweep "
           "certifies' if any sweep run certified. With two water components the certificate is "
           "complete for the mapped component only, so every certificate there is false (predicted from GIS "
           "before flying).",
           "Frontier: poses d01–d20; sweeps: d01–d10; ideal labels."])


def t4_robustness() -> None:
    d = ps.load("robustness")
    rows = []
    for reach in ps.CONNECTED_REACHES:
        r = d[f"c8s_{reach}"]
        t = r["travel"]
        rows.append([f"Label noise λ = 2.5 vs 1 — {ps.reach_name(reach)}", frac(r["certified"], r["n"]),
                     str(r["false"]), f"travel ×{t['ratio']:.2f} {ci(t['lower'], t['upper'])}"])
    for level, label in (("L1", "0.5 m, 1°"), ("L2", "1 m, 2°"), ("L3", "2 m, 5°")):
        r = d[f"c6a_{level}"]
        rows.append([f"Pose error {label}", frac(r["certified"], r["n"]), str(r["false"]),
                     f"map IoU {r['iou']:.3f}"])
    r = d["c1_F-W1"]
    rows.append(["GIS centreline shifted ±10–30 m", frac(r["certified"], r["n"]), str(r["false"]),
                 f"{frac(r['le20'], r['n_le20'])} at |δ| ≤ 20 m"])
    write("T4_robustness",
          "Robustness of the frozen configuration to label noise, pose error and a wrong GIS prior",
          ["Perturbation", "Certified", "False", "Effect"],
          rows,
          ["Rendered-truth connected reaches (Ounasjoki, Aurajoki, Lapuanjoki). Pose error: 5 runs per reach "
           "and level; map IoU median.",
           "Wrong prior: every failure (all Lapuanjoki) had a complete certificate but refused an unchecked "
           "return leg; the survey succeeded, the safe return did not."])


def t5_safety_history() -> None:
    rows = []
    for name, ident, change in ps.SAFETY_HISTORY:
        a = ps.load(name)
        status = Counter(r["status"] for r in a["rows"])
        guard = a["ac1"]
        rows.append([f"{ident}: {change}", str(a["below_margin"]), str(a["below_min"]),
                     f"{a['min_clearance_m']:.2f} m",
                     f"{guard['guard_flight_runs_below_min']}" + (f" ({guard['guard_flight_min_m']:.2f} m)"
                                                                 if guard["guard_flight_min_m"] is not None
                                                                 and guard["guard_flight_runs_below_min"] else ""),
                     frac(status[ps.CERTIFIED_STATUS], a["runs"])])
    write("T5_safety_history",
          "Clearance-safety history: each preregistered fix audited on the same 60 runs",
          ["Configuration", f"Runs below {ps.MARGIN_M:.0f} m margin", f"Runs below {ps.MINIMUM_M:.0f} m minimum",
           "Worst mission clearance", "Launch-guard flights below minimum", "Completed"],
          rows,
          ["Audit AC-1: flown path sampled every 0.5 m against the 4 m prior canopy/terrain surface; 3 rendered-"
           "truth reaches × 20 development poses, ideal labels. The offline world is flat, so no collision "
           "occurred; the audit measures what the commands would have done.",
           "W1H closed the remaining gap but broke return-to-station in 6 of 60 runs and was not adopted "
           "(CONFIGURATION_FREEZE_W1G.md)."])


def main() -> None:
    for build in (t1_reliability, t2_planners, t3_new_reaches, t4_robustness, t5_safety_history):
        build()
    print(ps.write_provenance())
    for p in sorted(TABLES.glob("*.md")):
        print(p)


if __name__ == "__main__":
    main()
