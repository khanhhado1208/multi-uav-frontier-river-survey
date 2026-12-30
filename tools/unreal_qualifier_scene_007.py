"""Create the isolated kilometre resource qualifier; no semantic tuning or inference.

Source DEM and SYKE widths determine geometry. The 1.5 m bed excavation,
vegetation layout, PBR bank blending and illumination are declared assumptions.
No scientific depth or evaluator mask is supplied to the controller here.
"""

import json
import math
import os
import sys
from pathlib import Path

import unreal as u

ROOT = Path.cwd()
sys.path.insert(0, str(ROOT / "tools"))
from corridor_variant_007 import layout  # noqa: E402

L = layout(os.environ.get("HADO_CORRIDOR_VARIANT", "qualifier"))
DATA = L["inputs"]
OUT = Path(os.environ["HADO_PILOT_AUTHOR_OUTPUT"])
DEST = L["assets"]
E = u.EditorAssetLibrary
M = u.MaterialEditingLibrary
A = u.AssetToolsHelpers.get_asset_tools()


def expression(material, cls, **properties):
    node = M.create_material_expression(material, cls)
    for key, value in properties.items():
        node.set_editor_property(key, value)
    return node


def connect(source, target, pin, output=""):
    if not M.connect_material_expressions(source, output, target, pin):
        raise RuntimeError("Material graph connection failed " + pin)


def terrain_material():
    target = DEST + "/materials/Terrain006"
    if E.does_asset_exist(target):
        mask = E.load_asset(DEST + "/material_maps/terrain_material_weights")
        mask.set_editor_property("srgb", False)
        mask.set_editor_property(
            "compression_settings", u.TextureCompressionSettings.TC_MASKS
        )
        if not E.save_loaded_asset(mask):
            raise RuntimeError("Failed to save fully loaded terrain weight texture")
        return E.load_asset(target)
    material = A.create_asset(
        "Terrain006", DEST + "/materials", u.Material, u.MaterialFactoryNew()
    )
    pos = expression(material, u.MaterialExpressionWorldPosition)
    xy = expression(
        material, u.MaterialExpressionComponentMask, r=True, g=True, b=False, a=False
    )
    connect(pos, xy, "")
    mask_uv = expression(
        material,
        u.MaterialExpressionDivide,
        const_b=float(
            json.loads((DATA / "inputs.json").read_text())["landscape_size"] * 200
        ),
    )
    connect(xy, mask_uv, "A")
    offset = expression(material, u.MaterialExpressionAdd, const_b=0.5)
    connect(mask_uv, offset, "A")
    task = u.AssetImportTask()
    task.filename = str(DATA / "terrain_material_weights.png")
    task.destination_path = DEST + "/material_maps"
    task.automated = True
    task.save = True
    A.import_asset_tasks([task])
    mask = E.load_asset(task.imported_object_paths[0])
    mask.set_editor_property("srgb", False)
    mask.set_editor_property(
        "compression_settings", u.TextureCompressionSettings.TC_MASKS
    )
    weights = expression(
        material,
        u.MaterialExpressionTextureSample,
        texture=mask,
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_MASKS,
    )
    connect(offset, weights, "")
    terms = {kind: [] for kind in ("Diffuse", "nor_gl", "Rough", "AO")}
    for slug, scale, channel in [
        ("aerial_ground_rock", 2000, "R"),
        ("aerial_grass_rock", 1500, "G"),
        ("river_small_rocks", 800, "B"),
    ]:
        uv = expression(material, u.MaterialExpressionDivide, const_b=float(scale))
        connect(xy, uv, "A")
        for kind in terms:
            tex = E.load_asset("/Game/Pilot006/texture/" + slug + "__" + kind + "_1k")
            sampler = u.MaterialSamplerType.SAMPLERTYPE_COLOR
            if kind == "nor_gl":
                tex.set_editor_property("srgb", False)
                tex.set_editor_property(
                    "compression_settings", u.TextureCompressionSettings.TC_NORMALMAP
                )
                tex.set_editor_property("flip_green_channel", True)
                sampler = u.MaterialSamplerType.SAMPLERTYPE_NORMAL
            elif kind != "Diffuse":
                tex.set_editor_property("srgb", False)
                sampler = u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR
            sample = expression(
                material,
                u.MaterialExpressionTextureSample,
                texture=tex,
                sampler_type=sampler,
            )
            connect(uv, sample, "")
            weighted = expression(material, u.MaterialExpressionMultiply)
            connect(sample, weighted, "A", "" if kind in ("Diffuse", "nor_gl") else "R")
            connect(weights, weighted, "B", channel)
            terms[kind].append(weighted)
            E.save_loaded_asset(tex)
    for kind, nodes in terms.items():
        total = expression(material, u.MaterialExpressionAdd)
        connect(nodes[0], total, "A")
        connect(nodes[1], total, "B")
        final = expression(material, u.MaterialExpressionAdd)
        connect(total, final, "A")
        connect(nodes[2], final, "B")
        prop = {
            "Diffuse": u.MaterialProperty.MP_BASE_COLOR,
            "nor_gl": u.MaterialProperty.MP_NORMAL,
            "Rough": u.MaterialProperty.MP_ROUGHNESS,
            "AO": u.MaterialProperty.MP_AMBIENT_OCCLUSION,
        }[kind]
        M.connect_material_property(final, "", prop)
    M.recompile_material(material)
    E.save_loaded_asset(mask)
    E.save_loaded_asset(material)
    return material


def add_plants(world, model):
    """Use corrected frozen mesh units and yaw-only transforms; no mesh edits."""
    report = []
    for slug, count in [("fir_sapling", 3), ("fern_02", 4)]:
        meshes = [
            E.load_asset(p)
            for p in sorted(
                E.list_assets("/Game/Pilot006/variants_units_v2/" + slug, True, False)
            )
        ]
        meshes = [m for m in meshes if isinstance(m, u.StaticMesh)]
        assert len(meshes) == count
        for index, mesh in enumerate(meshes):
            bounds = mesh.get_bounding_box()
            center = (bounds.min + bounds.max) * 0.5
            height = bounds.max.z - bounds.min.z
            diameter = max(bounds.max.x - bounds.min.x, bounds.max.y - bounds.min.y)
            transforms = []
            records = model["trees"] if slug == "fir_sapling" else model["groundcover"]
            for k, row in enumerate(records):
                variant = (
                    row["variant_index"] if slug == "fir_sapling" else k % len(meshes)
                )
                if variant != index:
                    continue
                if slug == "fir_sapling":
                    sx = row["crown_radius_m"] * 200 / diameter
                    sz = row["height_m"] * 100 / height
                else:
                    sx = sz = row["scale"]
                yaw = math.radians(row["yaw_degrees"])
                offset = u.Vector(
                    sx * (math.cos(yaw) * center.x - math.sin(yaw) * center.y),
                    sx * (math.sin(yaw) * center.x + math.cos(yaw) * center.y),
                    bounds.min.z * sz,
                )
                transforms.append(
                    u.Transform(
                        location=u.Vector(*row["unreal_neu_cm"]) - offset,
                        rotation=u.Rotator(pitch=0, yaw=row["yaw_degrees"], roll=0),
                        scale=u.Vector(sx, sx, sz),
                    )
                )
            actual = u.HadoPilotAuthoring.add_foliage(world, mesh, transforms)
            assert actual == len(transforms)
            report.append(dict(mesh=mesh.get_path_name(), instances=actual))
    return report


def add_rocks(world):
    """Reuse the corrected sole-LOD CC0 boulder, buried 10 percent into terrain."""
    mesh = E.load_asset("/Game/Pilot006/rocks/Boulder_pilot_v1")
    bounds = mesh.get_bounding_box()
    center = (bounds.min + bounds.max) * 0.5
    diameter = max(bounds.max.x - bounds.min.x, bounds.max.y - bounds.min.y)
    transforms = []
    for row in json.loads((DATA / "rocks.json").read_text())["rocks"]:
        scale = row["diameter_m"] * 100 / diameter
        yaw = math.radians(row["yaw_degrees"])
        offset = u.Vector(
            scale * (math.cos(yaw) * center.x - math.sin(yaw) * center.y),
            scale * (math.sin(yaw) * center.x + math.cos(yaw) * center.y),
            scale * (bounds.min.z + 0.1 * (bounds.max.z - bounds.min.z)),
        )
        transforms.append(
            u.Transform(
                location=u.Vector(*row["unreal_neu_cm"]) - offset,
                rotation=u.Rotator(pitch=0, yaw=row["yaw_degrees"], roll=0),
                scale=u.Vector(scale, scale, scale),
            )
        )
    count = u.HadoPilotAuthoring.add_foliage(world, mesh, transforms)
    assert count == len(transforms)
    return count


def main():
    inputs = json.loads((DATA / "inputs.json").read_text())
    model = json.loads((DATA / "foliage.json").read_text())
    level = u.get_editor_subsystem(u.LevelEditorSubsystem)
    if E.does_asset_exist(L["map"]):
        raise RuntimeError("Refuse overwrite of authored qualifier")
    level.new_level(L["map"])
    world = u.get_editor_subsystem(u.UnrealEditorSubsystem).get_editor_world()
    land = u.HadoPilotAuthoring.import_landscape(
        world,
        str(DATA / "landscape_height_u16.raw"),
        inputs["landscape_size"],
        200,
        terrain_material(),
    )
    if not land:
        raise RuntimeError("Native landscape import failed")
    components = u.HadoPilotAuthoring.pin_landscape_residency(land)
    zone = u.HadoPilotAuthoring.create_water_zone(world, inputs["water_zone_extent_cm"])
    resolution = inputs["water_info_resolution"]
    assert resolution <= 4096
    zone.set_editor_property(
        "render_target_resolution", u.IntPoint(resolution, resolution)
    )
    for river in inputs["river_splines"]:
        actor = u.HadoPilotAuthoring.create_river(
            world,
            [u.Vector(*x["unreal_neu_cm"]) for x in river],
            [x["width_m"] * 100 for x in river],
        )
        if not actor:
            raise RuntimeError("Native river failed")
        body = actor.get_water_body_component()
        assert not body.get_editor_property("affects_landscape")
        settings = body.get_editor_property("curve_settings")
        settings.set_editor_property("channel_depth", 150.0)
        body.set_editor_property("curve_settings", settings)
    report = dict(
        status="AUTHORING_NOT_QUALIFIED",
        pinned_height_texture_count=components,
        foliage=add_plants(world, model),
        rocks=add_rocks(world),
        water_info_resolution=resolution,
        river_bodies=len(inputs["river_splines"]),
    )
    actors = u.get_editor_subsystem(u.EditorActorSubsystem)
    sun = actors.spawn_actor_from_class(
        u.DirectionalLight, u.Vector(0, 0, 20000), u.Rotator(pitch=-45, yaw=-35, roll=0)
    )
    sun.light_component.set_mobility(u.ComponentMobility.MOVABLE)
    sun.light_component.set_intensity(5.0)
    sky = actors.spawn_actor_from_class(u.SkyLight, u.Vector(0, 0, 15000))
    sky.light_component.set_mobility(u.ComponentMobility.MOVABLE)
    sky.light_component.set_editor_property(
        "source_type", u.SkyLightSourceType.SLS_SPECIFIED_CUBEMAP
    )
    sky.light_component.set_cubemap(
        E.load_asset("/Game/Pilot006/material_maps/belfast_open_field_2k")
    )
    sky.light_component.set_intensity(0.1)
    pp = actors.spawn_actor_from_class(u.PostProcessVolume, u.Vector())
    pp.set_editor_property("unbound", True)
    settings = pp.get_editor_property("settings")
    for key, value in [
        ("override_auto_exposure_min_brightness", True),
        ("override_auto_exposure_max_brightness", True),
        ("auto_exposure_min_brightness", 1.0),
        ("auto_exposure_max_brightness", 1.0),
        ("override_auto_exposure_bias", True),
        ("auto_exposure_bias", 0.0),
    ]:
        settings.set_editor_property(key, value)
    pp.set_editor_property("settings", settings)
    u.HadoPilotAuthoring.finish_asset_compilation()
    assert level.save_current_level()
    E.save_directory(DEST, only_if_is_dirty=True, recursive=True)
    report["status"] = "QUALIFIER_AUTHORED_CAPTURE_AND_RESOURCE_PENDING"
    (OUT / "scene_result.json").write_text(json.dumps(report, indent=2))


try:
    main()
except Exception as error:
    (OUT / "failure.json").write_text(
        json.dumps({"error": str(error), "type": type(error).__name__}, indent=2)
    )
    raise
