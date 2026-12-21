import numpy as np
from scipy import ndimage
from . import spatial as stm

TARGET_STATES = (stm.OBSERVED_TARGET, stm.INFERRED_TARGET, stm.SURVEY_COMPLETED)


def bank_cells(mask):
    """Cells of `mask` with at least one 4-neighbour outside `mask` (the bank line, one cell wide)."""
    eroded = ndimage.binary_erosion(
        mask, structure=np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]]), border_value=0
    )
    return mask & ~eroded


def score_grids(state, n_obs, truth, cell_m, region=None):
    """Pure array scoring. `region` restricts every count (e.g. the truth span band); None = whole grid."""
    region = np.ones_like(truth, bool) if region is None else region.astype(bool)
    target = np.isin(state, TARGET_STATES) & region
    truth = truth.astype(bool) & region
    tp, fp, fn = int((target & truth).sum()), int((target & ~truth).sum()), int((~target & truth).sum())
    union = tp + fp + fn
    confusion = {
        stm.STATE_NAMES.get(int(s), str(int(s))): int(((state == s) & truth).sum())
        for s in np.unique(state[region])
    }
    hidden = int(((state == stm.ELEVATED) & truth).sum())
    observed_truth = int(((np.asarray(n_obs) > 0) & truth).sum())
    out = dict(
        truth_cells=int(truth.sum()),
        target_cells=int(target.sum()),
        tp=tp,
        fp=fp,
        fn=fn,
        iou=tp / union if union else None,
        precision=tp / (tp + fp) if tp + fp else None,
        recall=tp / (tp + fn) if tp + fn else None,
        observation_coverage=observed_truth / truth.sum() if truth.sum() else None,
        truth_land_labelled_target=fp,
        hidden_water_cells=hidden,
        area_error_m2=(int(target.sum()) - int(truth.sum())) * cell_m**2,
        area_error_pct=100.0 * (target.sum() - truth.sum()) / truth.sum() if truth.sum() else None,
        state_confusion_on_truth_water=confusion,
    )
    tb, mb = bank_cells(truth), bank_cells(target)
    if tb.any() and mb.any():
        dist_to_map_bank = ndimage.distance_transform_edt(~mb) * cell_m
        d = dist_to_map_bank[tb]
        out["bank_line_distance_m"] = dict(
            median=float(np.median(d)),
            p90=float(np.percentile(d, 90)),
            max=float(d.max()),
            n=int(tb.sum()),
        )
    else:
        out["bank_line_distance_m"] = None
    return out
