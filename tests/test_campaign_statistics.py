"""Campaign statistics: Wilson interval, five-number summary and paired log-ratio against hand values."""
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/map_assisted"))
import campaign_statistics as cs  # noqa: E402


def test_wilson_matches_reference_values():
    lo, hi = cs.wilson(19, 20)
    assert abs(lo - 0.7639) < 5e-4 and abs(hi - 0.9911) < 5e-4
    lo, hi = cs.wilson(0, 160)
    assert lo == 0.0 and abs(hi - 0.0234) < 5e-4
    lo, hi = cs.wilson(1, 2)
    assert abs(lo - 0.0945) < 5e-4 and abs(hi - 0.9055) < 5e-4


def test_five_numbers_and_cv():
    f = cs.five_numbers([1.0, 2.0, 3.0, 4.0, 5.0])
    assert (f["min"], f["median"], f["max"]) == (1.0, 3.0, 5.0)
    assert abs(f["cv"] - math.sqrt(2.5) / 3.0) < 1e-12


def test_paired_log_ratio_of_a_constant_factor():
    pr = cs.paired_log_ratio([1.1, 2.2, 3.3], [1.0, 2.0, 3.0])
    assert abs(pr["ratio_mean"] - 1.1) < 1e-12 and abs(pr["ratio_upper95"] - 1.1) < 1e-9 and pr["n"] == 3


def test_summarise_counts_completion_and_false_completion():
    rows = [dict(world="a", status="X", complete=True, false_completion=False, fleet_distance_m=10.0),
            dict(world="a", status="Y", complete=False, false_completion=False, fleet_distance_m=99.0),
            dict(world="a", error="boom")]
    t = cs.summarise(rows, ["world"])[0]
    assert (t["n"], t["errors"], t["complete"], t["false_completion"]) == (2, 1, 1, 0)
    assert t["fleet_distance_m"]["median"] == 10.0          # costs summarised over completed runs only


def test_paired_ratio_ci_tost_and_mcnemar():
    import math
    a = [1.0, 1.1, 0.9, 1.05, 0.95]
    r = cs.paired_ratio_ci(a, a)
    assert r["ratio"] == 1.0 and r["lower"] == 1.0 and r["upper"] == 1.0
    b = [x * 1.2 for x in a]
    r = cs.paired_ratio_ci(b, a)
    assert abs(r["ratio"] - 1.2) < 1e-12
    noisy = [1.0, 1.02, 0.99, 1.01, 0.98, 1.0, 1.01, 0.99]
    assert cs.tost_ratio(noisy, [1.0] * 8, margin=0.05)["equivalent"]
    assert not cs.tost_ratio([1.2] * 7 + [1.21], [1.0] * 8, margin=0.05)["equivalent"]
    assert cs.mcnemar_exact(0, 0) == 1.0
    assert abs(cs.mcnemar_exact(0, 6) - 2 * 0.5 ** 6) < 1e-12           # 6 discordant, all one way
    assert abs(cs.mcnemar_exact(3, 3) - 1.0) < 1e-12
    rows = [dict(world="w", draw=1, x=1.0), dict(world="w", draw=1, x=3.0), dict(world="w", draw=2, x=5.0)]
    assert cs.by_draw(rows, lambda r: r["x"]) == {("w", 1): 2.0, ("w", 2): 5.0}
    assert math.isnan(cs.paired_ratio_ci([1.0], [1.0])["lower"])
