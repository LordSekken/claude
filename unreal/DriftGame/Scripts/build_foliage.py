"""Imports our roadside foliage meshes and makes their wind materials (run once, re-run after regenerating).

First build the sources with Python (downloads CC0 Poly Haven textures, writes low-poly GLBs):
    py -3.13 "<project>/Scripts/make_foliage_assets.py"
Then in Unreal (Output Log Cmd box, or headless):
    py "<project>/Scripts/build_foliage.py"

Imports <project>/SourceAssets/Foliage/meshes/*.glb into /Game/Foliage as SM_<name>, imports the
leaf/shrub/grass/bark textures (with normal and roughness maps for bark) into /Game/Foliage/Textures,
and builds the materials:
  M_FoliageLeaves   masked, two-sided foliage, wind sway, per-instance colour variation
  M_FoliageLeaves2  same for the second tree species
  M_FoliageShrub    same for shrub 01
  M_FoliageShrub2   same for shrub 02
  M_FoliageGrass    same, stronger sway
  M_Bark            opaque bark for tree trunks and shrub stems (base colour + normal + roughness)
Re-running replaces the meshes and materials. build_track_level.py then instances them from the
track's foliage_points.json.
"""
import os

import unreal

PROJECT = unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_dir())
SRC = os.path.join(PROJECT, "SourceAssets", "Foliage")
MESH_SRC = os.path.join(SRC, "meshes")
DEST = "/Game/Foliage"
TEX_DEST = DEST + "/Textures"

asset_tools = unreal.AssetToolsHelpers.get_asset_tools()
eal = unreal.EditorAssetLibrary
mel = unreal.MaterialEditingLibrary


def log(msg):
    unreal.log("[DriftGame] " + msg)


def import_texture(path, name, kind="color"):
    existing = TEX_DEST + "/" + name
    if eal.does_asset_exist(existing):
        eal.delete_asset(existing)
    task = unreal.AssetImportTask()
    task.set_editor_property("filename", path)
    task.set_editor_property("destination_path", TEX_DEST)
    task.set_editor_property("destination_name", name)
    task.set_editor_property("automated", True)
    task.set_editor_property("replace_existing", True)
    task.set_editor_property("save", True)
    asset_tools.import_asset_tasks([task])
    tex = eal.load_asset(existing)
    if tex is None:
        return None
    if kind == "normal":
        tex.set_editor_property("compression_settings", unreal.TextureCompressionSettings.TC_NORMALMAP)
        tex.set_editor_property("srgb", False)
        tex.set_editor_property("flip_green_channel", False)
    elif kind == "masks":
        tex.set_editor_property("compression_settings", unreal.TextureCompressionSettings.TC_MASKS)
        tex.set_editor_property("srgb", False)
    else:
        # Colour (RGBA atlases keep alpha for the opacity mask). Mipmaps stay on (default).
        tex.set_editor_property("srgb", True)
    try:
        tex.set_editor_property("lod_group", unreal.TextureGroup.TEXTUREGROUP_WORLD)
    except Exception:
        pass
    eal.save_loaded_asset(tex)
    return tex


def set_prop(obj, name, value):
    try:
        obj.set_editor_property(name, value)
    except Exception:
        pass


def make_material(name, tex, masked, wind_cm, wind_speed, tint_a=None, tint_b=None, normal_tex=None, rough_tex=None):
    path = DEST + "/" + name
    if eal.does_asset_exist(path):
        eal.delete_asset(path)
    mat = asset_tools.create_asset(name, DEST, unreal.Material, unreal.MaterialFactoryNew())
    E = unreal
    node = lambda cls, x, y: mel.create_material_expression(mat, cls, x, y)
    link = mel.connect_material_expressions
    set_prop(mat, "used_with_instanced_static_meshes", True)
    if masked:
        set_prop(mat, "blend_mode", E.BlendMode.BLEND_MASKED)
        set_prop(mat, "two_sided", True)
        set_prop(mat, "shading_model", E.MaterialShadingModel.MSM_TWO_SIDED_FOLIAGE)
        set_prop(mat, "opacity_mask_clip_value", 0.35)
        ts = node(E.MaterialExpressionTextureSample, -1100, -100)
        ts.set_editor_property("texture", tex)
        ts.set_editor_property("sampler_type", E.MaterialSamplerType.SAMPLERTYPE_COLOR)
        if tint_a is not None and tint_b is not None:
            # Per-instance colour variation: each instance blends between a cooler and a warmer tint.
            rnd = node(E.MaterialExpressionPerInstanceRandom, -1150, 180)
            ca = node(E.MaterialExpressionConstant3Vector, -1100, 260)
            ca.set_editor_property("constant", E.LinearColor(tint_a[0], tint_a[1], tint_a[2], 1.0))
            cb = node(E.MaterialExpressionConstant3Vector, -1100, 400)
            cb.set_editor_property("constant", E.LinearColor(tint_b[0], tint_b[1], tint_b[2], 1.0))
            lerp = node(E.MaterialExpressionLinearInterpolate, -850, 220)
            link(ca, "", lerp, "A")
            link(cb, "", lerp, "B")
            link(rnd, "", lerp, "Alpha")
            tintmul = node(E.MaterialExpressionMultiply, -600, -150)
            link(ts, "RGB", tintmul, "A")
            link(lerp, "", tintmul, "B")
            mel.connect_material_property(tintmul, "", E.MaterialProperty.MP_BASE_COLOR)
        else:
            mel.connect_material_property(ts, "RGB", E.MaterialProperty.MP_BASE_COLOR)
        mel.connect_material_property(ts, "A", E.MaterialProperty.MP_OPACITY_MASK)
        rough = node(E.MaterialExpressionConstant, -600, 100)
        rough.set_editor_property("r", 0.72)
        mel.connect_material_property(rough, "", E.MaterialProperty.MP_ROUGHNESS)
        spec = node(E.MaterialExpressionConstant, -600, 200)
        spec.set_editor_property("r", 0.25)
        mel.connect_material_property(spec, "", E.MaterialProperty.MP_SPECULAR)
    else:
        ts = node(E.MaterialExpressionTextureSample, -900, -100)
        ts.set_editor_property("texture", tex)
        ts.set_editor_property("sampler_type", E.MaterialSamplerType.SAMPLERTYPE_COLOR)
        mel.connect_material_property(ts, "RGB", E.MaterialProperty.MP_BASE_COLOR)
        if normal_tex is not None:
            ns = node(E.MaterialExpressionTextureSample, -900, -400)
            ns.set_editor_property("texture", normal_tex)
            ns.set_editor_property("sampler_type", E.MaterialSamplerType.SAMPLERTYPE_NORMAL)
            mel.connect_material_property(ns, "RGB", E.MaterialProperty.MP_NORMAL)
        if rough_tex is not None:
            rs = node(E.MaterialExpressionTextureSample, -900, 100)
            rs.set_editor_property("texture", rough_tex)
            rs.set_editor_property("sampler_type", E.MaterialSamplerType.SAMPLERTYPE_MASKS)
            mel.connect_material_property(rs, "R", E.MaterialProperty.MP_ROUGHNESS)
        else:
            rough = node(E.MaterialExpressionConstant, -600, 100)
            rough.set_editor_property("r", 0.85)
            mel.connect_material_property(rough, "", E.MaterialProperty.MP_ROUGHNESS)

    if wind_cm > 0.0:
        # Wind: two travelling sine waves (world position + time) sway the card sideways and a little back.
        # World Position is in cm; 1/scale gives a ~12 m and ~20 m gust wavelength.
        wp = node(E.MaterialExpressionWorldPosition, -1500, 600)
        wm = node(E.MaterialExpressionComponentMask, -1350, 600)
        wm.set_editor_property("r", True)
        wm.set_editor_property("g", True)
        wm.set_editor_property("b", False)
        wm.set_editor_property("a", False)
        link(wp, "", wm, "")
        mask_x = node(E.MaterialExpressionComponentMask, -1200, 600)
        mask_x.set_editor_property("r", True); mask_x.set_editor_property("g", False); mask_x.set_editor_property("b", False); mask_x.set_editor_property("a", False)
        mask_y = node(E.MaterialExpressionComponentMask, -1200, 720)
        mask_y.set_editor_property("r", False); mask_y.set_editor_property("g", True); mask_y.set_editor_property("b", False); mask_y.set_editor_property("a", False)
        link(wm, "", mask_x, "")
        link(wm, "", mask_y, "")
        time = node(E.MaterialExpressionTime, -1500, 420)

        def wave(pos_node, pos_freq, pos_phase, time_freq, y):
            pm = node(E.MaterialExpressionMultiply, -1050, y)
            pm.set_editor_property("const_b", pos_freq)
            link(pos_node, "", pm, "A")
            pa = node(E.MaterialExpressionAdd, -900, y)
            pa.set_editor_property("const_b", pos_phase)
            link(pm, "", pa, "A")
            tm = node(E.MaterialExpressionMultiply, -1050, y + 80)
            tm.set_editor_property("const_b", time_freq)
            link(time, "", tm, "A")
            ta = node(E.MaterialExpressionAdd, -900, y + 80)
            link(pa, "", ta, "A")
            link(tm, "", ta, "B")
            s = node(E.MaterialExpressionSine, -750, y + 40)
            link(ta, "", s, "")
            return s

        w1 = wave(mask_x, 0.0045, 0.7, wind_speed, 560)
        w2 = wave(mask_y, 0.0031, 2.1, wind_speed * 0.83, 760)
        mix = node(E.MaterialExpressionMultiply, -600, 640)
        link(w1, "", mix, "A")
        link(w2, "", mix, "B")
        amp = node(E.MaterialExpressionMultiply, -450, 640)
        amp.set_editor_property("const_b", wind_cm)
        link(mix, "", amp, "A")
        dirv = node(E.MaterialExpressionConstant3Vector, -450, 780)
        dirv.set_editor_property("constant", E.LinearColor(1.0, 0.55, 0.0, 0.0))
        wpo = node(E.MaterialExpressionMultiply, -250, 700)
        link(amp, "", wpo, "A")
        link(dirv, "", wpo, "B")
        # MP_WorldPositionOffset is hidden from the Material Editing Library's Python enum; our editor
        # module's helper connects it (the node graph above is authored here in Python).
        lib = getattr(E, "DriftEditorLibrary", None)
        if lib is not None and lib.connect_world_position_offset(mat, wpo):
            pass
        else:
            unreal.log_warning("[DriftGame] wind not connected on %s (DriftEditorLibrary missing or failed)" % name)

    mel.recompile_material(mat)
    eal.save_loaded_asset(mat)
    return mat


def make_materials():
    t = {n: eal.load_asset(TEX_DEST + "/" + n) for n in (
        "T_leaf_atlas", "T_leaf_atlas_02", "T_shrub_atlas", "T_shrub_atlas_02",
        "T_grass_atlas", "T_bark", "T_bark_n", "T_bark_r")}
    # Tints multiply the photo texture: cool/dark at 0, warm/bright at 1 (per instance).
    mats = {}
    mats["leaves"] = make_material("M_FoliageLeaves", t["T_leaf_atlas"], True, 5.0, 1.6,
                                   (0.84, 0.92, 0.76), (1.08, 1.03, 0.86))
    mats["leaves2"] = make_material("M_FoliageLeaves2", t["T_leaf_atlas_02"], True, 5.5, 1.7,
                                    (0.82, 0.93, 0.74), (1.07, 1.04, 0.84))
    mats["shrub"] = make_material("M_FoliageShrub", t["T_shrub_atlas"], True, 4.0, 2.0,
                                  (0.80, 0.92, 0.74), (1.08, 1.04, 0.84))
    mats["shrub2"] = make_material("M_FoliageShrub2", t["T_shrub_atlas_02"], True, 4.5, 2.1,
                                   (0.82, 0.93, 0.76), (1.07, 1.03, 0.85))
    mats["grass"] = make_material("M_FoliageGrass", t["T_grass_atlas"], True, 7.5, 2.3,
                                  (0.74, 0.90, 0.66), (1.10, 1.04, 0.80))
    mats["bark"] = make_material("M_Bark", t["T_bark"], False, 0.0, 0.0,
                                 normal_tex=t["T_bark_n"], rough_tex=t["T_bark_r"])
    return mats


def import_mesh(glb, name, mats):
    path = DEST + "/" + name
    if eal.does_asset_exist(path):
        eal.delete_asset(path)
    task = unreal.AssetImportTask()
    task.set_editor_property("filename", glb)
    task.set_editor_property("destination_path", DEST)
    task.set_editor_property("destination_name", name)
    task.set_editor_property("automated", True)
    task.set_editor_property("replace_existing", True)
    task.set_editor_property("save", True)
    asset_tools.import_asset_tasks([task])
    mesh = eal.load_asset(path)
    if mesh is None:
        unreal.log_warning("[DriftGame] foliage: import of %s produced no mesh at %s" % (glb, path))
        return None
    try:
        unreal.get_editor_subsystem(unreal.StaticMeshEditorSubsystem).remove_collisions(mesh)
    except Exception:
        pass
    try:
        s = mesh.get_editor_property("nanite_settings")
        s.set_editor_property("enabled", False)
        mesh.set_editor_property("nanite_settings", s)
    except Exception:
        pass
    names = []
    try:
        for m in mesh.get_editor_property("static_materials"):
            names.append(str(m.get_editor_property("material_slot_name")))
    except Exception:
        names = []
    # The GLB names each slot after its material: leaves, leaves2, shrub, shrub2, grass, bark.
    for i, slot in enumerate(names):
        key = slot.lower()
        if key not in mats:
            key = "bark" if "bark" in key else ("grass" if "grass" in name else "leaves")
        mat = mats.get(key)
        if mat:
            mesh.set_material(i, mat)
    if not names:
        guess = "bark" if "bark" in name else ("grass" if "grass" in name else ("shrub" if "shrub" in name else "leaves"))
        mesh.set_material(0, mats[guess])
    eal.save_loaded_asset(mesh)
    log("foliage mesh %s: %s" % (name, ", ".join(names) if names else "1 slot"))
    return mesh


def main():
    if not os.path.isdir(MESH_SRC):
        unreal.log_error("[DriftGame] no %s - run Scripts/make_foliage_assets.py with Python 3 first" % MESH_SRC)
        return
    for png, tex, kind in (
            ("leaf_atlas.png", "T_leaf_atlas", "color"),
            ("leaf_atlas_02.png", "T_leaf_atlas_02", "color"),
            ("shrub_atlas.png", "T_shrub_atlas", "color"),
            ("shrub_atlas_02.png", "T_shrub_atlas_02", "color"),
            ("grass_atlas.png", "T_grass_atlas", "color"),
            ("bark.png", "T_bark", "color"),
            ("bark_n.png", "T_bark_n", "normal"),
            ("bark_r.png", "T_bark_r", "masks")):
        p = os.path.join(SRC, png)
        if os.path.exists(p):
            if import_texture(p, tex, kind) is None:
                unreal.log_error("[DriftGame] foliage texture %s failed to import" % png)
    mats = make_materials()
    count = 0
    for f in sorted(os.listdir(MESH_SRC)):
        if f.lower().endswith(".glb"):
            if import_mesh(os.path.join(MESH_SRC, f), os.path.splitext(f)[0], mats):
                count += 1
    log("foliage ready: %d meshes in %s" % (count, DEST))


if __name__ == "__main__":
    main()
