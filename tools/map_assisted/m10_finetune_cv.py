#!/usr/bin/env python3
"""M10 stage 2 -- spatially cross-validated SegFormer water fine-tune.

Every frozen pretrained provider failed the workload contract (M9, M10 stage
1) while the oracle passed on the same pipeline, and M9b showed why: nadir
open water is read as sky or wall. Training is therefore justified, but only
with a split that keeps each evaluated reach out of the model that scores it.

Frozen before running:
  model      nvidia/segformer-b4-finetuned-ade-512-512, new 2-class head
  labels     native task-water footprint projected into each frame
             (the source behind the oracle's 1.0 m median width error)
  folds      four arc-length blocks; training for fold k excludes every frame
             whose camera lies within 50 m of fold k. The two wide reaches
             sit in different folds, so each model learns open water only
             from the other reach.
  training   AdamW lr 6e-5, wd 0.01, 8 epochs, batch 2 x accumulation 2,
             512 px, flips / rot90 / mild colour jitter, fp16, seed 0
  scoring    m9_perception_benchmark with --fold-file, so a bin is scored
             only from frames of its own fold

No hyperparameter is chosen by looking at validation. The second, held-out
river is not read by anything here.

Modes: labels | cv | final
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tools/map_assisted"))

from semantic_uav_coverage.corridor_prior import (  # noqa: E402
    corridor_prior_from_dict,
    reexpress_prior_to_origin,
)
from semantic_uav_coverage.observations import (  # noqa: E402
    CameraExtrinsics,
    CameraIntrinsics,
    UAVState,
)
from semantic_uav_coverage.projection import (  # noqa: E402
    PixelSampling,
    project_semantic_relevance,
)

PRIOR_PATH = ROOT / "configs/development/corridor_survey/corridor_prior_010.json"
CAMERA_PATH = ROOT / "configs/development/camera/camera_native_005.json"
RESULT_DIR = ROOT / "results/analysis/MAP-M10-FINETUNE-CV"
BASE_MODEL = "nvidia/segformer-b4-finetuned-ade-512-512"
CORRIDOR = ROOT / "results/analysis/CORRIDOR-SCREEN-007"
WATER_PATH = CORRIDOR / "footprint_task_measure_01/P_TASK_3067.geojson"
MISSIONS = ("mission_smoke_B0_F0", "mission_smoke_B1_F0", "mission_smoke_B2_F0")
def project_to_centreline(points_xy, vertices_xy, s_values):
    a = vertices_xy[:-1]
    b = vertices_xy[1:]
    ab = b - a
    denom = np.maximum((ab * ab).sum(1), 1e-12)
    delta = points_xy[:, None, :] - a[None, :, :]
    t = np.clip((delta * ab[None, :, :]).sum(2) / denom[None, :], 0.0, 1.0)
    proj = a[None, :, :] + t[:, :, None] * ab[None, :, :]
    dist = np.linalg.norm(points_xy[:, None, :] - proj, axis=2)
    k = np.argmin(dist, axis=1)
    rows = np.arange(len(points_xy))
    s = s_values[k] + t[rows, k] * (s_values[k + 1] - s_values[k])
    tangent = ab[k] / np.sqrt(denom[k])[:, None]
    normal = np.stack([-tangent[:, 1], tangent[:, 0]], axis=1)
    offset = ((points_xy - proj[rows, k]) * normal).sum(1)
    return s, offset
def _even_odd_inside(points, ring):
    """Vectorised even-odd ray cast for one closed ring."""
    x, y = points[:, 0][:, None], points[:, 1][:, None]
    x1, y1 = ring[:-1, 0][None, :], ring[:-1, 1][None, :]
    x2, y2 = ring[1:, 0][None, :], ring[1:, 1][None, :]
    straddles = (y1 > y) != (y2 > y)
    with np.errstate(divide="ignore", invalid="ignore"):
        x_cross = (x2 - x1) * (y - y1) / (y2 - y1) + x1
    crossings = straddles & (x < x_cross)
    return (crossings.sum(axis=1) % 2).astype(bool)

class PolygonSet:
    """Point-in-polygon over many rings, without a matplotlib dependency.

    The frozen inference container has no matplotlib, and binding an extra
    environment just to test point membership would be a compatibility layer
    around fifteen lines of geometry. A per-ring bounding-box prefilter keeps
    this fast: most rings are nowhere near any given frame's samples.
    """

    def __init__(self, rings):
        self.rings = [np.asarray(r, dtype=float)[:, :2] for r in rings]
        self.bboxes = [
            (r[:, 0].min(), r[:, 0].max(), r[:, 1].min(), r[:, 1].max())
            for r in self.rings
        ]

    def contains(self, points):
        points = np.asarray(points, dtype=float)
        out = np.zeros(len(points), dtype=bool)
        if len(points) == 0:
            return out
        for ring, (xmin, xmax, ymin, ymax) in zip(self.rings, self.bboxes):
            candidate = (
                (points[:, 0] >= xmin) & (points[:, 0] <= xmax)
                & (points[:, 1] >= ymin) & (points[:, 1] <= ymax)
            )
            if not candidate.any():
                continue
            index = np.flatnonzero(candidate)
            # chunked: points x edges is broadcast, and the largest rings have
            # thousands of edges, so dense frames would otherwise exhaust memory
            chunk = max(1, 4_000_000 // max(len(ring), 1))
            for start in range(0, len(index), chunk):
                part = index[start:start + chunk]
                out[part[_even_odd_inside(points[part], ring)]] = True
        return out
BIN_M = 25.0
FOLDS = {
    0: [(0.0, 212.5)],
    1: [(212.5, 425.0)],
    2: [(425.0, 700.0)],
    3: [(700.0, 900.0), (1300.0, 1400.0)],
}
BUFFER_M = 50.0
HP = dict(lr=6e-5, weight_decay=0.01, epochs=8, batch=2, accum=2, size=512, seed=0)
IGNORE = 255


def fold_of(s):
    for k, ranges in FOLDS.items():
        if any(lo <= s < hi for lo, hi in ranges):
            return k
    return None


def near_fold(s, k):
    return any(lo - BUFFER_M <= s < hi + BUFFER_M for lo, hi in FOLDS[k])


def frames_with_pose():
    out = []
    for mission in MISSIONS:
        d = json.loads((CORRIDOR / mission / "process_00/mission/result.json").read_text())
        for ep in d["epochs"]:
            for o in ep["observations"]:
                rgb = CORRIDOR / mission / "process_00/mission" / f"{o['stem']}_rgb.png"
                if rgb.exists():
                    out.append(dict(
                        key=f"{mission}/{o['stem']}", rgb=rgb,
                        uav=o["receipt"]["uav_id"],
                        xyz=np.asarray(o["body_position_hado_m"], dtype=float),
                    ))
    return out


def world():
    raw = json.loads(PRIOR_PATH.read_text())
    sel = json.loads((ROOT / raw["source_corridor_selection"]["path"]).read_text())
    origin = np.asarray(sel["origin_epsg3067"], dtype=float)
    prior = reexpress_prior_to_origin(corridor_prior_from_dict(raw), tuple(origin))
    return prior, origin


def cmd_labels(args):
    prior, origin = world()
    verts = np.asarray(prior.vertices_xy_m, dtype=float)
    svals = np.asarray(prior.s_values_m, dtype=float)
    geo = json.loads(WATER_PATH.read_text())["geometry"]
    polys = geo["coordinates"] if geo["type"] == "MultiPolygon" else [geo["coordinates"]]
    rings = [np.asarray(p[0], dtype=float)[:, :2] for p in polys]

    # Rasterise the footprint once (exterior rings, unioned -- the same
    # semantics as PolygonSet), then label every pixel by lookup. Testing
    # 57,600 points per frame against thousands of edges took over 30 minutes.
    from PIL import ImageDraw

    res = 0.25
    allc = np.vstack(rings)
    x0, y0 = allc[:, 0].min() - 1.0, allc[:, 1].min() - 1.0
    nx = int(np.ceil((allc[:, 0].max() + 1.0 - x0) / res))
    ny = int(np.ceil((allc[:, 1].max() + 1.0 - y0) / res))
    canvas = Image.new("L", (nx, ny), 0)
    draw = ImageDraw.Draw(canvas)
    for ring in rings:
        draw.polygon([((x - x0) / res, (y - y0) / res) for x, y in ring], fill=1)
    raster = np.asarray(canvas, dtype=np.uint8)

    def raster_water(pts):
        ix = np.floor((pts[:, 0] - x0) / res).astype(int)
        iy = np.floor((pts[:, 1] - y0) / res).astype(int)
        inside = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
        out = np.zeros(len(pts), dtype=bool)
        out[inside] = raster[iy[inside], ix[inside]] == 1
        return out

    probe = np.column_stack([
        np.random.RandomState(0).uniform(allc[:, 0].min(), allc[:, 0].max(), 20000),
        np.random.RandomState(1).uniform(allc[:, 1].min(), allc[:, 1].max(), 20000),
    ])
    agreement = float((raster_water(probe) == PolygonSet(rings).contains(probe)).mean())
    print(f"raster vs exact polygon agreement {agreement:.5f} ({nx}x{ny} @ {res} m)")
    assert agreement > 0.995, agreement

    calib = json.loads(CAMERA_PATH.read_text())
    intr = CameraIntrinsics(**calib["intrinsics"])
    extr = CameraExtrinsics(
        calib["rotation_body_from_camera"], calib["translation_body_from_camera_m"]
    )
    labels, meta = {}, {}
    for f in frames_with_pose():
        s = project_semantic_relevance(
            np.zeros((intr.height_px, intr.width_px)), intr, extr,
            UAVState(f["uav"], f["xyz"], np.eye(3), timestamp_s=0.0), 0.0,
            PixelSampling(stride_u=2, stride_v=2),
        )
        small = np.full((intr.height_px // 2, intr.width_px // 2), IGNORE, np.uint8)
        uv = s.pixel_uv.astype(int) // 2
        small[uv[:, 1], uv[:, 0]] = raster_water(s.world_points_m[:, :2] + origin)
        labels[f["key"]] = small.repeat(2, 0).repeat(2, 1)
        cam_s, _ = project_to_centreline(f["xyz"][None, :2], verts, svals)
        meta[f["key"]] = float(cam_s[0])
    out = Path(args.work) / "labels.npz"
    out.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(out, **{k.replace("/", "__"): v for k, v in labels.items()})
    (Path(args.work) / "camera_s.json").write_text(json.dumps(meta, indent=1))
    water_frac = float(np.mean([(v == 1).mean() for v in labels.values()]))
    print(f"labels: {len(labels)} frames, mean water fraction {water_frac:.3f} -> {out}")


def _load(work):
    stored = np.load(Path(work) / "labels.npz")
    labels = {k.replace("__", "/"): stored[k] for k in stored.files}
    cam_s = json.loads((Path(work) / "camera_s.json").read_text())
    rgb = {f["key"]: f["rgb"] for f in frames_with_pose()}
    return labels, cam_s, rgb


class _Data:
    def __init__(self, keys, labels, rgb, processor, train):
        import torch
        self.torch = torch
        self.keys, self.labels, self.rgb, self.train = keys, labels, rgb, train
        self.mean = torch.tensor(processor.image_mean).view(3, 1, 1)
        self.std = torch.tensor(processor.image_std).view(3, 1, 1)
        self.rng = np.random.RandomState(HP["seed"])

    def __len__(self):
        return len(self.keys)

    def __getitem__(self, i):
        torch = self.torch
        k = self.keys[i]
        size = (HP["size"], HP["size"])
        img = np.asarray(Image.open(self.rgb[k]).convert("RGB").resize(size, Image.BILINEAR),
                         dtype=np.float32) / 255.0
        lab = np.asarray(Image.fromarray(self.labels[k]).resize(size, Image.NEAREST))
        if self.train:
            if self.rng.rand() < 0.5:
                img, lab = img[:, ::-1], lab[:, ::-1]
            if self.rng.rand() < 0.5:
                img, lab = img[::-1], lab[::-1]
            r = self.rng.randint(4)
            img, lab = np.rot90(img, r), np.rot90(lab, r)
            img = np.clip(img * self.rng.uniform(0.85, 1.15)
                          + self.rng.uniform(-0.05, 0.05), 0.0, 1.0)
            hue = self.rng.uniform(0.9, 1.1, size=3).astype(np.float32)
            img = np.clip(img * hue, 0.0, 1.0)
        x = torch.from_numpy(np.ascontiguousarray(img)).permute(2, 0, 1)
        x = (x - self.mean) / self.std
        y = torch.from_numpy(np.ascontiguousarray(lab)).long()
        return x, y


def _train(keys, labels, rgb, max_steps=None):
    import torch
    from transformers import AutoImageProcessor, SegformerForSemanticSegmentation

    torch.manual_seed(HP["seed"])
    processor = AutoImageProcessor.from_pretrained(BASE_MODEL)
    model = SegformerForSemanticSegmentation.from_pretrained(
        BASE_MODEL, num_labels=2, id2label={0: "other", 1: "water"},
        label2id={"other": 0, "water": 1}, ignore_mismatched_sizes=True,
    ).cuda()
    model.config.semantic_loss_ignore_index = IGNORE
    loader = torch.utils.data.DataLoader(
        _Data(keys, labels, rgb, processor, train=True), batch_size=HP["batch"],
        shuffle=True, num_workers=2, drop_last=True,
        generator=torch.Generator().manual_seed(HP["seed"]),
    )
    total = HP["epochs"] * len(loader) // HP["accum"]
    if max_steps:
        total = min(total, max_steps)
    opt = torch.optim.AdamW(model.parameters(), lr=HP["lr"], weight_decay=HP["weight_decay"])
    sched = torch.optim.lr_scheduler.LambdaLR(opt, lambda t: max(0.0, 1 - t / max(total, 1)))
    scaler = torch.cuda.amp.GradScaler()
    model.train()
    step, losses, t0 = 0, [], time.time()
    torch.cuda.reset_peak_memory_stats()
    while step < total:
        for i, (x, y) in enumerate(loader):
            with torch.autocast("cuda", dtype=torch.float16):
                loss = model(pixel_values=x.cuda(), labels=y.cuda()).loss / HP["accum"]
            scaler.scale(loss).backward()
            if (i + 1) % HP["accum"] == 0:
                scaler.step(opt)
                scaler.update()
                opt.zero_grad(set_to_none=True)
                sched.step()
                step += 1
                losses.append(float(loss) * HP["accum"])
                if step % 100 == 0:
                    print(f"    step {step}/{total} loss {np.mean(losses[-100:]):.4f}", flush=True)
                if step >= total:
                    break
    stats = dict(steps=step, train_frames=len(keys), seconds=round(time.time() - t0, 1),
                 final_loss=round(float(np.mean(losses[-50:])), 4),
                 peak_gpu_mib=int(torch.cuda.max_memory_allocated() / 2**20))
    return model.eval(), processor, stats


def _predict(model, processor, keys, rgb):
    import torch
    mean = torch.tensor(processor.image_mean).view(1, 3, 1, 1).cuda()
    std = torch.tensor(processor.image_std).view(1, 3, 1, 1).cuda()
    out, t0 = {}, time.time()
    with torch.no_grad():
        for k in keys:
            image = Image.open(rgb[k]).convert("RGB")
            x = torch.from_numpy(
                np.asarray(image.resize((HP["size"], HP["size"]), Image.BILINEAR),
                           dtype=np.float32) / 255.0
            ).permute(2, 0, 1)[None].cuda()
            with torch.autocast("cuda", dtype=torch.float16):
                logits = model(pixel_values=(x - mean) / std).logits
            up = torch.nn.functional.interpolate(
                logits.float(), size=image.size[::-1], mode="bilinear", align_corners=False
            )
            out[k] = (up.argmax(1)[0] == 1).cpu().numpy()
    ms = 1000.0 * (time.time() - t0) / max(len(keys), 1)
    return out, round(ms, 2)


def cmd_cv(args):
    labels, cam_s, rgb = _load(args.work)
    frame_fold = {k: fold_of(s) for k, s in cam_s.items() if fold_of(s) is not None}
    masks, report = {}, dict(hyperparameters=HP, folds={}, base_model=BASE_MODEL,
                             buffer_m=BUFFER_M, fold_ranges=FOLDS)
    for k in FOLDS:
        train_keys = sorted(key for key, s in cam_s.items() if not near_fold(s, k))
        eval_keys = sorted(key for key, f in frame_fold.items() if f == k)
        print(f"fold {k}: train {len(train_keys)} frames, predict {len(eval_keys)}", flush=True)
        model, processor, stats = _train(train_keys, labels, rgb, args.max_steps)
        pred, ms = _predict(model, processor, eval_keys, rgb)
        tp = fp = fn = 0
        for key in eval_keys:
            lab = labels[key]
            valid = lab != IGNORE
            p, t = pred[key][valid], lab[valid] == 1
            tp += int((p & t).sum()); fp += int((p & ~t).sum()); fn += int((~p & t).sum())
        stats.update(eval_frames=len(eval_keys), infer_ms_per_frame=ms,
                     pixel_iou=round(tp / max(tp + fp + fn, 1), 4),
                     pixel_precision=round(tp / max(tp + fp, 1), 4),
                     pixel_recall=round(tp / max(tp + fn, 1), 4))
        report["folds"][str(k)] = stats
        print(f"  fold {k}: {stats}", flush=True)
        masks.update(pred)
        del model
        import torch
        torch.cuda.empty_cache()

    work = Path(args.work)
    np.savez_compressed(
        work / "cv_masks.npz", **{k.replace("/", "__"): v for k, v in masks.items()}
    )
    edges = np.arange(0.0, 2000.0 + BIN_M, BIN_M)
    bin_fold = {str(b): fold_of((edges[b] + edges[b + 1]) / 2.0)
                for b in range(len(edges) - 1)}
    folds = dict(frame_fold=frame_fold,
                 bin_fold={b: f for b, f in bin_fold.items() if f is not None})
    RESULT_DIR.mkdir(parents=True, exist_ok=True)
    (RESULT_DIR / "folds.json").write_text(json.dumps(folds, indent=1))
    (RESULT_DIR / "cv_training.json").write_text(json.dumps(report, indent=1))
    print("wrote", work / "cv_masks.npz", RESULT_DIR / "folds.json")


def cmd_final(args):
    labels, cam_s, rgb = _load(args.work)
    keys = sorted(cam_s)
    model, processor, stats = _train(keys, labels, rgb, args.max_steps)
    out = Path(args.work) / "segformer_b4_water_ounasjoki"
    model.save_pretrained(out)
    processor.save_pretrained(out)
    RESULT_DIR.mkdir(parents=True, exist_ok=True)
    (RESULT_DIR / "final_training.json").write_text(json.dumps(
        dict(hyperparameters=HP, base_model=BASE_MODEL, checkpoint=str(out), **stats),
        indent=1))
    print("saved", out, stats)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("mode", choices=("labels", "cv", "final"))
    p.add_argument("--work", required=True, help="scratch dir for labels, masks, weights")
    p.add_argument("--max-steps", type=int, default=None, help="smoke test only")
    args = p.parse_args()
    {"labels": cmd_labels, "cv": cmd_cv, "final": cmd_final}[args.mode](args)


if __name__ == "__main__":
    main()
