"""Native evaluator mask contours projected across the frozen selected world.

P_TASK is modeled water above Landscape with procedural instances hidden.
P_RENDER is visible water from these overhead views with instances present.
Neither is external geographic truth; GIS is used only for a final comparison.
"""

import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image
from rasterio.features import shapes
from shapely import make_valid
from shapely.geometry import Polygon, box, mapping, shape
from shapely.ops import unary_union

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "results/analysis/CORRIDOR-SCREEN-007"


def run(captures, output, task_support=False):
    """Project native water pixel edges to EPSG3067; preserve topology repairs.

    The edge height uses the median of adjacent water-only native depths, as
    in the validated pilot evaluator. Resolution and quantization are explicit
    approximation limits. No semantic score or controller output is read.
    """
    output.mkdir(parents=True, exist_ok=False)
    plan = json.loads((DATA / "footprint_plan_01.json").read_text())
    inputs = json.loads((DATA / "candidate_inputs_01/inputs.json").read_text())
    origin = np.array(inputs["origin_epsg3067"])
    bounds = np.array(plan["domain_hado_bounds_m"]) + np.tile(origin, 2)
    domain = box(*bounds)
    calibration = json.loads((captures / "evaluator_camera.json").read_text())
    k = calibration["intrinsics"]
    polygons, repairs, views = [], [], []
    for view in plan["tile_centers_hado_m"]:
        stem = view["name"]
        rgb = np.asarray(Image.open(captures / (stem + "_rgb.png")))
        assert np.isin(rgb, [0, 255]).all() and np.all(rgb == rgb[:, :, :1])
        mask = rgb[:, :, 0] == 255
        depth = np.load(captures / (stem + "_depth_m.npy"))
        body = json.loads((captures / (stem + "_capture.json")).read_text())
        rotation = np.array(body["body_rotation"])
        camera_r = rotation @ np.array(calibration["rotation_body_from_camera"])
        camera_position = np.array(body["body_position_hado_m"]) + rotation @ np.array(
            calibration["translation_body_from_camera_m"]
        )
        assert (
            np.max(np.abs(np.array(body["body_position_hado_m"]) - view["position"]))
            < 0.01
        )

        def project_ring(ring):
            points = []
            for x, y in ring:
                u, v = int(x), int(y)
                xs, ys = (
                    slice(max(0, u - 1), min(mask.shape[1], u + 1)),
                    slice(max(0, v - 1), min(mask.shape[0], v + 1)),
                )
                values = depth[ys, xs][mask[ys, xs]]
                if not len(values) or not np.isfinite(values).all():
                    raise ValueError("Missing adjacent native water depth")
                ray = np.array(
                    [(x - 0.5 - k["cx"]) / k["fx"], (y - 0.5 - k["cy"]) / k["fy"], 1.0]
                )
                point = camera_position + camera_r @ (ray * float(np.median(values)))
                points.append((point[:2] + origin).tolist())
            return points

        count = 0
        for geometry, value in shapes(mask.astype("uint8"), mask=mask):
            assert value == 1
            rings = [project_ring(r) for r in geometry["coordinates"]]
            polygon = Polygon(rings[0], rings[1:])
            if not polygon.is_valid:
                fixed = make_valid(polygon)
                delta = abs(fixed.area - polygon.area)
                parts = [Polygon(r) for r in rings]
                inside_delta = None
                if delta > plan["nominal_pixel_size_m"] ** 2 and all(
                    p.is_valid for p in parts
                ):
                    signed = parts[0].intersection(domain).area - sum(
                        p.intersection(domain).area for p in parts[1:]
                    )
                    inside_delta = abs(fixed.intersection(domain).area - signed)
                accepted = delta <= plan["nominal_pixel_size_m"] ** 2 or (
                    inside_delta is not None
                    and inside_delta <= plan["nominal_pixel_size_m"] ** 2
                )
                repairs.append(
                    dict(
                        view=stem,
                        original=mapping(polygon),
                        area_change_m2=delta,
                        domain_area_change_m2=inside_delta,
                        accepted=accepted,
                    )
                )
                if not accepted:
                    (output / "topology_rejection.json").write_text(
                        json.dumps(repairs, indent=2)
                    )
                    raise ValueError(
                        "Contour repair exceeds inherited one-pixel area bound"
                    )
                polygon = fixed
            polygons.append(polygon.intersection(domain))
            count += 1
        views.append(dict(view=stem, water_pixels=int(mask.sum()), contours=count))
    footprint = unary_union(polygons)
    if footprint.is_empty or not footprint.is_valid:
        raise ValueError("Empty or invalid evaluator footprint")
    # GIS never supplies or repairs the native-water membership.
    gis_path = DATA / "candidate_inputs_01/water_3067.geojson"
    gis_doc = json.loads(gis_path.read_text())
    gis = shape(gis_doc["geometry"]).intersection(domain)
    representation = "P_TASK" if task_support else "P_RENDER"
    result = dict(
        status="NATIVE_TILED_FOOTPRINT_MEASURED_NOT_GEOGRAPHIC_TRUTH",
        representation=representation,
        views=views,
        area_m2=footprint.area,
        gis_area_m2=gis.area,
        gis_iou=footprint.intersection(gis).area / footprint.union(gis).area,
        gis_without_native_m2=gis.difference(footprint).area,
        native_outside_gis_m2=footprint.difference(gis).area,
        nominal_pixel_size_m=plan["nominal_pixel_size_m"],
        topology_repairs=len(repairs),
        controller_access=False,
        model_inferences=0,
        limitation=(
            "Overhead native mask pixel contours with adjacent water-depth "
            "edge approximation; not surveyed shoreline or bathymetry"
        ),
    )
    (output / "topology_repairs.json").write_text(json.dumps(repairs, indent=2))
    (output / (representation + "_3067.geojson")).write_text(
        json.dumps(dict(type="Feature", properties=result, geometry=mapping(footprint)))
    )
    (output / "result.json").write_text(json.dumps(result, indent=2))
    print(json.dumps({k: v for k, v in result.items() if k != "views"}, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--captures", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--task-support", action="store_true")
    args = parser.parse_args()
    run(args.captures, args.output, args.task_support)
