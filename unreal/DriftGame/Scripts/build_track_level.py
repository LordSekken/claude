"""Builds a playable DriftGame level from a Drift Lab "Export for Unreal" folder.

In the Unreal editor: Output Log -> switch the input box from "Cmd" to "Python" and run
    py "<project>/Scripts/build_track_level.py" "C:/path/to/shinamoyama"
    py "<project>/Scripts/build_track_level.py" --fix-materials brooklyn_park   (only fix an imported AC track's colours)
(no argument = every folder in <project>/Tracks/). It:
  - imports <id>.glb into /Game/Tracks/<id> with per-triangle collision
  - downloads CC0 photo-scanned PBR textures from Poly Haven (cached in
    <project>/SourceTextures) and builds world-projected materials per surface
  - makes /Game/Maps/<id>: the track, sun/sky/clouds/fog, a PlayerStart on
    the start line, DriftGameMode - and makes it the startup/default map.
Re-running rebuilds the level (handy after re-exporting the track).
"""
import json
import math
import os
import re
import sys
import urllib.request

import unreal

PROJECT = unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_dir())
TEX_CACHE = os.path.join(PROJECT, "SourceTextures")
MAT_DIR = "/Game/DriftMaterials"

# surface -> (Poly Haven asset, resolution, colour tint)
SURFACES = {
    # Worn, cracked road with visible aggregate, not the smooth clean scan.
    "asphalt": ("asphalt_04", "4k", None),
    "grass": ("leafy_grass", "4k", (0.72, 1.0, 0.55)),
    "dirt": ("forest_ground_04", "2k", None),
    "gravel": ("gravel_floor_02", "2k", None),
    "concrete": ("brushed_concrete_03", "2k", None),
}
# Mesh-name word -> surface material ("kerb" = red/white from vertex colours).
WORDS = [("ROAD", "asphalt"), ("KERB", "kerb"), ("GRASS", "grass"), ("DIRT", "dirt"),
         ("GRAVEL", "gravel"), ("SAND", "gravel"), ("WALL", "concrete")]

asset_tools = unreal.AssetToolsHelpers.get_asset_tools()
eal = unreal.EditorAssetLibrary
mel = unreal.MaterialEditingLibrary


def log(msg):
    unreal.log("[DriftGame] " + msg)


def surface_of(name):
    """Last surface word in the name wins (track names may contain words too)."""
    up = name.upper()
    best, at = None, -1
    for word, surf in WORDS:
        i = up.rfind(word)
        if i > at:
            best, at = surf, i
    return best


# --- Textures & materials ----------------------------------------------------

def fetch(url):
    req = urllib.request.Request(url, headers={"User-Agent": "DriftGame-level-builder/1.0"})
    with urllib.request.urlopen(req, timeout=180) as r:
        return r.read()


def download_surface(asset, res):
    """Returns ({tile_m, maps}, fresh) with the real-world tile size in metres."""
    folder = os.path.join(TEX_CACHE, asset)
    os.makedirs(folder, exist_ok=True)
    meta_path = os.path.join(folder, "meta.json")
    meta = None
    if os.path.exists(meta_path):
        with open(meta_path) as f:
            meta = json.load(f)
        # Re-download when the requested resolution (or source) changed.
        if meta.get("res") != res or meta.get("asset") != asset:
            meta = None
        elif not all(os.path.exists(p) for p in meta.get("maps", {}).values()):
            meta = None
    fresh = False
    if meta is None:
        files = json.loads(fetch("https://api.polyhaven.com/files/" + asset))
        info = json.loads(fetch("https://api.polyhaven.com/info/" + asset))
        meta = {"asset": asset, "res": res,
                "tile_m": float((info.get("dimensions") or [2000])[0]) / 1000.0, "maps": {}}
        for key, poly in (("D", "Diffuse"), ("N", "nor_dx"), ("R", "Rough")):
            path = os.path.join(folder, "T_%s_%s.jpg" % (asset, key))
            log("downloading %s %s (%s)..." % (asset, poly, res))
            with open(path, "wb") as f:
                f.write(fetch(files[poly][res]["jpg"]["url"]))
            meta["maps"][key] = path
        with open(meta_path, "w") as f:
            json.dump(meta, f)
        fresh = True
    return meta, fresh


def import_texture(path, dest, normal=False, linear=False, force=False):
    name = os.path.splitext(os.path.basename(path))[0]
    existing = dest + "/" + name
    if eal.does_asset_exist(existing):
        if not force:
            return eal.load_asset(existing)
        eal.delete_asset(existing)
    task = unreal.AssetImportTask()
    task.set_editor_property("filename", path)
    task.set_editor_property("destination_path", dest)
    task.set_editor_property("automated", True)
    task.set_editor_property("replace_existing", True)
    task.set_editor_property("save", True)
    asset_tools.import_asset_tasks([task])
    tex = eal.load_asset(existing)
    if tex and normal:
        tex.set_editor_property("compression_settings", unreal.TextureCompressionSettings.TC_NORMALMAP)
        tex.set_editor_property("srgb", False)
        tex.set_editor_property("flip_green_channel", False)
    elif tex and linear:
        tex.set_editor_property("compression_settings", unreal.TextureCompressionSettings.TC_MASKS)
        tex.set_editor_property("srgb", False)
    if tex:
        eal.save_loaded_asset(tex)
    return tex


def new_material(name):
    path = MAT_DIR + "/" + name
    if eal.does_asset_exist(path):
        eal.delete_asset(path)
    mat = asset_tools.create_asset(name, MAT_DIR, unreal.Material, unreal.MaterialFactoryNew())
    # SM6 turns Nanite on; without the flag a packaged game renders these wrong.
    mat.set_editor_property("used_with_nanite", True)
    return mat


def surface_material(surf):
    asset, res, tint = SURFACES[surf]
    meta, fresh = download_surface(asset, res)
    tex_dir = MAT_DIR + "/Textures"
    d = import_texture(meta["maps"]["D"], tex_dir, force=fresh)
    n = import_texture(meta["maps"]["N"], tex_dir, normal=True, force=fresh)
    r = import_texture(meta["maps"]["R"], tex_dir, linear=True, force=fresh)
    mat = new_material("M_" + surf.capitalize())
    E = unreal
    node = lambda cls, x, y: mel.create_material_expression(mat, cls, x, y)
    link = mel.connect_material_expressions
    # UVs from world position (top-down), scaled to the scan's real size: no
    # stretching however the road mesh is laid out. Four scales:
    #   base   - the scan at real size
    #   detail - ~3.6x denser, faded in within ~14 m: stones/pebbles up close
    #   alt    - 0.81x base, blended in by the macro noise so the base grid never lines up
    #   macro  - ~17x larger, light/dark and dry/wet roughness variation so it doesn't tile
    wp = node(E.MaterialExpressionWorldPosition, -1700, 0)
    mask = node(E.MaterialExpressionComponentMask, -1550, 0)
    mask.set_editor_property("r", True)
    mask.set_editor_property("g", True)
    link(wp, "", mask, "")
    tile = max(meta["tile_m"], 0.5) * 100.0
    def scaled(k, y):
        m = node(E.MaterialExpressionMultiply, -1400, y)
        m.set_editor_property("const_b", k / tile)
        link(mask, "", m, "A")
        return m
    uv_base, uv_detail, uv_alt, uv_macro = scaled(1.0, 0), scaled(3.6, 150), scaled(0.81, 300), scaled(0.06, 450)
    # fade: 0 at the camera .. 1 from 14 m away
    cam = node(E.MaterialExpressionCameraPositionWS, -1700, 700)
    dist = node(E.MaterialExpressionDistance, -1550, 700)
    link(cam, "", dist, "A")
    link(wp, "", dist, "B")
    div = node(E.MaterialExpressionDivide, -1400, 700)
    div.set_editor_property("const_b", 1400.0)
    link(dist, "", div, "A")
    fade = node(E.MaterialExpressionSaturate, -1250, 700)
    link(div, "", fade, "")

    def sample(tex, uv, y, sampler):
        t = node(E.MaterialExpressionTextureSample, -1000, y)
        t.set_editor_property("texture", tex)
        t.set_editor_property("sampler_type", sampler)
        link(uv, "", t, "UVs")
        return t

    def near_far(near, far, out, y, alpha=None):
        l = node(E.MaterialExpressionLinearInterpolate, -650, y)
        link(near, out, l, "A")
        link(far, out, l, "B")
        link(fade if alpha is None else alpha, "", l, "Alpha")
        return l

    color = E.MaterialSamplerType.SAMPLERTYPE_COLOR
    s_detail = sample(d, uv_detail, -500, color)
    s_base = sample(d, uv_base, -300, color)
    s_alt = sample(d, uv_alt, -800, color)
    albedo = near_far(s_detail, s_base, "RGB", -400)
    macro = sample(d, uv_macro, -1050, color)
    # Blend base-scale and alt-scale tiles by smooth macro noise: breaks the visible repeat grid.
    msub = node(E.MaterialExpressionAdd, -800, -1050)
    msub.set_editor_property("const_b", -0.45)
    link(macro, "R", msub, "A")
    mmul = node(E.MaterialExpressionMultiply, -700, -1050)
    mmul.set_editor_property("const_b", 4.0)
    link(msub, "", mmul, "A")
    blend = node(E.MaterialExpressionSaturate, -600, -1050)
    link(mmul, "", blend, "")
    albedo = near_far(albedo, s_alt, "RGB", -400, alpha=blend)
    mscale = node(E.MaterialExpressionMultiply, -800, -700)
    mscale.set_editor_property("const_b", 0.52)
    link(macro, "R", mscale, "A")
    mbias = node(E.MaterialExpressionAdd, -650, -700)
    mbias.set_editor_property("const_b", 0.72)
    link(mscale, "", mbias, "A")
    shaded = node(E.MaterialExpressionMultiply, -450, -500)
    link(albedo, "", shaded, "A")
    link(mbias, "", shaded, "B")
    out_color = shaded
    if tint:
        tn = node(E.MaterialExpressionMultiply, -250, -500)
        c = node(E.MaterialExpressionConstant3Vector, -450, -650)
        c.set_editor_property("constant", unreal.LinearColor(tint[0], tint[1], tint[2], 1.0))
        link(shaded, "", tn, "A")
        link(c, "", tn, "B")
        out_color = tn
    mel.connect_material_property(out_color, "", unreal.MaterialProperty.MP_BASE_COLOR)
    normal = E.MaterialSamplerType.SAMPLERTYPE_NORMAL
    nrm = near_far(sample(n, uv_detail, 0, normal), sample(n, uv_base, 150, normal), "RGB", 75)
    mel.connect_material_property(nrm, "", unreal.MaterialProperty.MP_NORMAL)
    # Sampler type must match the texture's compression (TC_MASKS -> Masks), or
    # the material fails to compile and renders as the default checkerboard.
    masks = E.MaterialSamplerType.SAMPLERTYPE_MASKS
    rough = near_far(sample(r, uv_detail, 350, masks), sample(r, uv_base, 500, masks), "R", 425)
    # Macro wet/dry variation: roughness follows the large-scale noise (0.82 .. 1.16x).
    rw = node(E.MaterialExpressionMultiply, -800, 560)
    rw.set_editor_property("const_b", 0.34)
    link(macro, "R", rw, "A")
    rb = node(E.MaterialExpressionAdd, -700, 560)
    rb.set_editor_property("const_b", 0.82)
    link(rw, "", rb, "A")
    rmul = node(E.MaterialExpressionMultiply, -500, 480)
    link(rough, "", rmul, "A")
    link(rb, "", rmul, "B")
    rsat = node(E.MaterialExpressionSaturate, -350, 480)
    link(rmul, "", rsat, "")
    mel.connect_material_property(rsat, "", unreal.MaterialProperty.MP_ROUGHNESS)
    mel.recompile_material(mat)
    eal.save_loaded_asset(mat)
    return mat


def kerb_material():
    mat = new_material("M_Kerb")
    vc = mel.create_material_expression(mat, unreal.MaterialExpressionVertexColor, -400, 0)
    mel.connect_material_property(vc, "", unreal.MaterialProperty.MP_BASE_COLOR)
    rough = mel.create_material_expression(mat, unreal.MaterialExpressionConstant, -400, 200)
    rough.set_editor_property("r", 0.55)
    mel.connect_material_property(rough, "", unreal.MaterialProperty.MP_ROUGHNESS)
    mel.recompile_material(mat)
    eal.save_loaded_asset(mat)
    return mat


_materials = {}


def material_for(surf):
    if surf not in _materials:
        try:
            _materials[surf] = kerb_material() if surf == "kerb" else surface_material(surf)
        except Exception as e:  # no internet etc: keep the imported material
            unreal.log_warning("[DriftGame] material %s failed (%s) - keeping the imported one" % (surf, e))
            _materials[surf] = None
    return _materials[surf]


# --- Level -------------------------------------------------------------------

def import_track(folder):
    track_id = os.path.basename(os.path.normpath(folder))
    glb = os.path.join(folder, track_id + ".glb")
    if not os.path.exists(glb):
        globs = [f for f in os.listdir(folder) if f.lower().endswith(".glb")]
        if not globs:
            raise RuntimeError("no .glb in " + folder)
        glb = os.path.join(folder, globs[0])
        track_id = os.path.splitext(globs[0])[0]
    dest = "/Game/Tracks/" + track_id
    if eal.does_directory_exist(dest):
        eal.delete_directory(dest)
    task = unreal.AssetImportTask()
    task.set_editor_property("filename", glb)
    task.set_editor_property("destination_path", dest)
    task.set_editor_property("automated", True)
    task.set_editor_property("replace_existing", True)
    task.set_editor_property("save", True)
    asset_tools.import_asset_tasks([task])
    meshes = []
    for p in eal.list_assets(dest, recursive=True):
        a = eal.load_asset(p)
        if isinstance(a, unreal.StaticMesh):
            meshes.append(a)
    if not meshes:
        raise RuntimeError("import of %s produced no static meshes" % glb)
    log("imported %d meshes from %s" % (len(meshes), glb))
    return track_id, meshes


def fix_ac_materials(dest):
    """Assetto Corsa tracks: the texture is the surface colour.

    A kn5 material's ksDiffuse is a light multiplier, not a colour (AC's track shaders light a pixel as
    txDiffuse * (ksAmbient * ambient + ksDiffuse * sun * N.L) under very bright lights). Drift Lab's
    exporter wrote it as the glTF base colour, so a typical 0.2 became 0.033 linear: every surface ~3 %
    as bright as its texture, the sky reflection on top -> washed-out grey. Reset the factor to white
    (alpha kept) on every textured material."""
    fixed = 0
    for p in eal.list_assets(dest, recursive=True):
        a = eal.load_asset(p)
        if not isinstance(a, unreal.MaterialInstanceConstant):
            continue
        textured = any(str(t.get_editor_property("parameter_info").get_editor_property("name")) == "BaseColorTexture"
                       and t.get_editor_property("parameter_value") for t in a.get_editor_property("texture_parameter_values"))
        if not textured:
            continue
        alpha = 1.0
        for v in a.get_editor_property("vector_parameter_values"):
            if str(v.get_editor_property("parameter_info").get_editor_property("name")) == "BaseColorFactor":
                alpha = v.get_editor_property("parameter_value").a
        mel.set_material_instance_vector_parameter_value(a, "BaseColorFactor", unreal.LinearColor(1.0, 1.0, 1.0, alpha))
        eal.save_loaded_asset(a, only_if_is_dirty=False)
        fixed += 1
    log("AC materials: base colour factor -> white on %d textured materials" % fixed)


def set_collision(mesh, enabled):
    try:
        body = mesh.get_editor_property("body_setup")
        if body:
            flag = unreal.CollisionTraceFlag.CTF_USE_COMPLEX_AS_SIMPLE if enabled else unreal.CollisionTraceFlag.CTF_USE_SIMPLE_AS_COMPLEX
            body.set_editor_property("collision_trace_flag", flag)
            eal.save_loaded_asset(mesh)
    except Exception as e:
        unreal.log_warning("[DriftGame] collision setup failed on %s: %s" % (mesh.get_name(), e))


def set_nanite(mesh, enabled):
    # glTF-imported materials (AC tracks keep their own) inherit Unreal's
    # /InterchangeAssets/gltf/M_Default, which isn't flagged "Used with Nanite": the
    # standalone game then draws every Nanite mesh with the default material.
    try:
        s = mesh.get_editor_property("nanite_settings")
        if s.get_editor_property("enabled") != enabled:
            s.set_editor_property("enabled", enabled)
            mesh.set_editor_property("nanite_settings", s)
            eal.save_loaded_asset(mesh)
    except Exception as e:
        unreal.log_warning("[DriftGame] couldn't set Nanite on %s: %s" % (mesh.get_name(), e))


def remove_simple_collision(mesh):
    try:
        unreal.get_editor_subsystem(unreal.StaticMeshEditorSubsystem).remove_collisions(mesh)
        eal.save_loaded_asset(mesh)
    except Exception as e:
        unreal.log_warning("[DriftGame] couldn't strip collision from %s: %s" % (mesh.get_name(), e))


def open_fresh_level(path):
    les = unreal.get_editor_subsystem(unreal.LevelEditorSubsystem)
    eas = unreal.get_editor_subsystem(unreal.EditorActorSubsystem)
    if eal.does_asset_exist(path):
        les.load_level(path)
        actors = eas.get_all_level_actors()
        if actors:
            eas.destroy_actors(actors)
    else:
        les.new_level(path)
    return les, eas


def spawn(eas, cls, loc=None, yaw=0.0, pitch=0.0):
    rot = unreal.Rotator()
    rot.yaw = yaw
    rot.pitch = pitch
    return eas.spawn_actor_from_class(cls, loc or unreal.Vector(0, 0, 0), rot)


def add_sky(eas):
    sun = spawn(eas, unreal.DirectionalLight, unreal.Vector(0, 0, 2000), yaw=35.0, pitch=-38.0)
    sun.root_component.set_mobility(unreal.ComponentMobility.MOVABLE)
    sun.light_component.set_editor_property("atmosphere_sun_light", True)
    sun.light_component.set_editor_property("intensity", 9.0)
    spawn(eas, unreal.SkyAtmosphere)
    sky = spawn(eas, unreal.SkyLight, unreal.Vector(0, 0, 2000))
    sky.root_component.set_mobility(unreal.ComponentMobility.MOVABLE)
    sky.light_component.set_editor_property("real_time_capture", True)
    spawn(eas, unreal.VolumetricCloud)
    fog = spawn(eas, unreal.ExponentialHeightFog)
    fog.component.set_editor_property("fog_density", 0.01)
    ppv = spawn(eas, unreal.PostProcessVolume)
    ppv.set_editor_property("unbound", True)


def place_foliage(eas, folder):
    """Instances the track's roadside vegetation from foliage_points.json (Drift Lab's FoliageScatter).

    Each species is one InstancedStaticMeshActor drawing a few dozen-triangle card mesh from /Game/Foliage
    (built by Scripts/make_foliage_assets.py + Scripts/build_foliage.py); a missing mesh skips that species
    with a warning, so a level builds fine without the foliage assets. Points are in the exported glTF
    frame: (x, y up, z) metres -> Unreal (x, z, y) * 100 cm, yaw flips with the handedness, scale x100."""
    path = os.path.join(folder, "foliage_points.json")
    if not os.path.exists(path):
        log("no foliage_points.json in %s - no vegetation placed" % folder)
        return
    try:
        with open(path) as f:
            data = json.load(f)
    except Exception as e:
        unreal.log_warning("[DriftGame] foliage_points.json unreadable (%s)" % e)
        return
    rows_by_species = data.get("instances", {})
    total = 0
    placed = []
    for sp in data.get("species", []):
        sid = sp.get("id", "")
        rows = rows_by_species.get(sid, [])
        if not rows:
            continue
        mesh_path = sp.get("mesh", "")
        if not mesh_path or not eal.does_asset_exist(mesh_path):
            unreal.log_warning("[DriftGame] foliage %s skipped: %s is not imported (run Scripts/build_foliage.py)" % (sid, mesh_path))
            continue
        mesh = eal.load_asset(mesh_path)
        if not isinstance(mesh, unreal.StaticMesh):
            unreal.log_warning("[DriftGame] foliage %s skipped: %s is not a static mesh" % (sid, mesh_path))
            continue
        cls = unreal.load_class(None, "/Script/DriftGame.DriftFoliageActor")
        if cls is None:
            unreal.log_warning("[DriftGame] foliage %s skipped: DriftFoliageActor class not found (rebuild DriftGame)" % sid)
            continue
        actor = eas.spawn_actor_from_class(cls, unreal.Vector(0, 0, 0), unreal.Rotator())
        actor.set_actor_label("Foliage_" + sid)
        ism = actor.get_editor_property("instances")
        ism.set_static_mesh(mesh)
        ism.set_collision_profile_name("NoCollision")
        cull_start = float(sp.get("cull_start", 0.0)) * 100.0
        cull_end = float(sp.get("cull_end", 0.0)) * 100.0
        if cull_end > cull_start:
            try:
                ism.set_cull_distances(int(cull_start), int(cull_end))
            except Exception:
                pass
        xforms = []
        for row in rows:
            x, y, z, yaw, s = float(row[0]), float(row[1]), float(row[2]), float(row[3]), float(row[4])
            t = unreal.Transform()
            t.translation = unreal.Vector(x * 100.0, z * 100.0, y * 100.0)
            # Unreal 5.5's Transform.rotation is a quaternion (yaw about +Z, flipped by the handedness change).
            yr = math.radians(-yaw) * 0.5
            t.rotation = unreal.Quat(x=0.0, y=0.0, z=math.sin(yr), w=math.cos(yr))
            t.scale3d = unreal.Vector(s * 100.0, s * 100.0, s * 100.0)
            xforms.append(t)
        ism.add_instances(xforms, False, False)
        total += len(xforms)
        placed.append("%s %d" % (sid, len(xforms)))
    log("foliage placed: %d instances (%s)" % (total, ", ".join(placed) if placed else "none"))


def set_default_map(level_path):
    ini = os.path.join(PROJECT, "Config", "DefaultEngine.ini")
    with open(ini) as f:
        text = f.read()
    obj = "%s.%s" % (level_path, level_path.rsplit("/", 1)[-1])
    for key in ("EditorStartupMap", "GameDefaultMap"):
        text = re.sub(r"^%s=.*$" % key, "%s=%s" % (key, obj), text, flags=re.M)
    with open(ini, "w") as f:
        f.write(text)


def build(folder):
    track_id, meshes = import_track(folder)
    info = {}
    info_path = os.path.join(folder, "track.json")
    if os.path.exists(info_path):
        with open(info_path) as f:
            info = json.load(f)
    # Assetto Corsa tracks keep their own textures (keep_materials).
    keep_materials = bool(info.get("keep_materials", False))
    if keep_materials:
        fix_ac_materials("/Game/Tracks/" + track_id)
    level_path = "/Game/Maps/" + track_id
    les, eas = open_fresh_level(level_path)
    markers = {}
    for mesh in meshes:
        name = mesh.get_name()
        upper = name.upper()
        if upper.endswith("START_AHEAD") or upper.endswith("START"):
            markers["ahead" if upper.endswith("START_AHEAD") else "start"] = mesh.get_bounds().origin
            continue
        # Trees, painted lines and AC scenery chunks (VIS_*) are visual only.
        visual_only = "TREE" in upper or "LINE" in upper or upper.startswith("VIS")
        if keep_materials:
            set_nanite(mesh, False)
        set_collision(mesh, not visual_only)
        actor = eas.spawn_actor_from_object(mesh, unreal.Vector(0, 0, 0), unreal.Rotator())
        actor.set_actor_label(name)
        comp = actor.static_mesh_component
        if visual_only:
            # The profile, not set_collision_enabled: StaticMeshActors re-apply
            # their BlockAll profile on load. Merged tree meshes otherwise get one
            # auto box over the whole forest and the car drives on top of it.
            comp.set_collision_profile_name("NoCollision")
            remove_simple_collision(mesh)
            continue
        if "HIDDEN" in upper:
            # AC physics-only surface (e.g. the invisible wall around a track):
            # collides, never drawn.
            comp.set_visibility(False)
            comp.set_editor_property("hidden_in_game", True)
            actor.set_actor_hidden_in_game(True)
        surf = surface_of(name)
        if surf:
            comp.component_tags = [unreal.Name(surf)]
            # AC tracks keep their own kerb/wall/detail textures, but the road gets our world-projected
            # asphalt (normal + roughness, three tiling scales so it never visibly repeats) unless
            # track.json sets "road_material": false.
            override_road = (keep_materials and surf == "asphalt" and "HIDDEN" not in upper and "PIT" not in upper
                             and info.get("road_material", True))
            mat = material_for(surf) if (not keep_materials or override_road) else None
            if mat:
                for i in range(comp.get_num_materials()):
                    comp.set_material(i, mat)
    if "start" in markers and "ahead" in markers:
        s, a = markers["start"], markers["ahead"]
        yaw = math.degrees(math.atan2(a.y - s.y, a.x - s.x))
        spawn(eas, unreal.PlayerStart, unreal.Vector(s.x, s.y, s.z + 60.0), yaw=yaw)
    else:
        unreal.log_warning("[DriftGame] no START markers - placing PlayerStart at the origin")
        spawn(eas, unreal.PlayerStart, unreal.Vector(0, 0, 200))
    add_sky(eas)
    place_foliage(eas, folder)
    try:
        world = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_editor_world()
        world.get_world_settings().set_editor_property("default_game_mode", unreal.load_class(None, "/Script/DriftGame.DriftGameMode"))
    except Exception as e:
        unreal.log_warning("[DriftGame] couldn't set the level's game mode (%s); the project default is DriftGameMode anyway" % e)
    les.save_current_level()
    set_default_map(level_path)
    log("built %s - press Play." % level_path)


def main():
    args = [a for a in sys.argv[1:] if a.strip()]
    if args and args[0] == "--fix-materials":
        # Only repair an already-imported AC track's materials (no re-import): --fix-materials <track id>
        for track_id in args[1:]:
            fix_ac_materials("/Game/Tracks/" + track_id)
        return
    folders = args
    if not folders:
        root = os.path.join(PROJECT, "Tracks")
        if os.path.isdir(root):
            folders = [os.path.join(root, d) for d in sorted(os.listdir(root)) if os.path.isdir(os.path.join(root, d))]
    if not folders:
        unreal.log_error("[DriftGame] pass a Drift Lab export folder, or put export folders in %s" % os.path.join(PROJECT, "Tracks"))
        return
    for folder in folders:
        build(folder)


main()
