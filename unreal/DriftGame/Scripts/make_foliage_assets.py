"""Builds our roadside foliage mesh + texture sources from CC0 Poly Haven textures.

Run with Python 3 (needs Pillow + numpy), from anywhere:
    py -3.13 unreal/DriftGame/Scripts/make_foliage_assets.py
Then in Unreal (headless or editor Output Log):
    py "<project>/Scripts/build_foliage.py"

Output:  <project>/SourceAssets/Foliage/*.glb and *.png   (our own low-poly card meshes + textures)
Inputs:  <project>/SourceTextures/Foliage/*.jpg           (downloaded once from Poly Haven, CC0)

Foliage in shipped games is usually crossed alpha cards, not raw scans: Poly Haven's tree models are
2-17 million triangles each, far too heavy to instance. We keep their CC0 photo textures and build
small meshes around them:
  leaf_atlas.png      jacaranda_tree leaves (4k diffuse + 4k alpha)   -> 2k atlas, 3 frond cells
  leaf_atlas_02.png   searsia_lucida leaves + bare twigs (4k)         -> 2k atlas, leaf cluster + twig
  shrub_atlas.png     shrub_02 leaves (4k diffuse + alpha)            -> 2k atlas, 2 leaf sprays
  shrub_atlas_02.png  shrub_04 leaves (4k diffuse + alpha)            -> 2k atlas, 3 leaf sprays
  grass_atlas.png     grass_medium_01 clumps (4k diffuse + alpha)     -> 2k atlas, 6 clump cells
  bark.png/n/r         bark_brown_02 tileable bark (2k diffuse/normal/roughness)
Each mesh is a few dozen triangles, double-sided and wind-animated in Unreal.
"""
import json
import math
import os
import random
import struct
import urllib.request

import numpy as np
from PIL import Image

try:
    from scipy import ndimage
except Exception:  # optional: only used to drop stray specks and scan stems
    ndimage = None

PROJECT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
SRC_TEX = os.path.join(PROJECT, "SourceTextures", "Foliage")
OUT = os.path.join(PROJECT, "SourceAssets", "Foliage")

# Poly Haven asset -> [(local suffix, Poly Haven files key, resolution)] (all CC0).
# Model textures are 4k diffuse/alpha maps downsampled into our 2k atlases; bark is a tileable 2k texture.
PH_FILES = {
    "jacaranda_tree": [("leaves_diff_4k", "leaves_diff", "4k"), ("leaves_alpha_4k", "leaves_alpha", "4k")],
    "searsia_lucida": [("diff_4k", "Diffuse", "4k"), ("alpha_4k", "Alpha", "4k")],
    "shrub_02": [("diff_4k", "Diffuse", "4k"), ("alpha_4k", "Alpha", "4k")],
    "shrub_04": [("diff_4k", "Diffuse", "4k"), ("alpha_4k", "Alpha", "4k")],
    "grass_medium_01": [("diff_4k", "Diffuse", "4k"), ("alpha_4k", "Alpha", "4k")],
    "bark_brown_02": [("D_2k", "Diffuse", "2k"), ("N_2k", "nor_dx", "2k"), ("R_2k", "Rough", "2k")],
}


def fetch(url, timeout=300):
    req = urllib.request.Request(url, headers={"User-Agent": "DriftGame-foliage-builder/1.0"})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return r.read()


def ensure_downloads():
    os.makedirs(SRC_TEX, exist_ok=True)
    for asset, parts in PH_FILES.items():
        missing = [p for p in parts if not os.path.exists(os.path.join(SRC_TEX, "%s_%s.jpg" % (asset, p[0])))]
        if not missing:
            continue
        files = json.loads(fetch("https://api.polyhaven.com/files/" + asset))
        for suffix, key, res in missing:
            url = files[key][res]["jpg"]["url"]
            print("download", url)
            with open(os.path.join(SRC_TEX, "%s_%s.jpg" % (asset, suffix)), "wb") as f:
                f.write(fetch(url))


def bleed_rgb(rgba, iters=12):
    """Spread opaque edge colours into transparent pixels so mipmaps do not get dark fringes."""
    arr = np.asarray(rgba, dtype=np.float32)
    rgb = arr[:, :, :3].copy()
    alpha = arr[:, :, 3].copy()
    known = alpha > 8.0
    rgb[~known] = 0.0
    for _ in range(iters):
        acc = np.zeros_like(rgb)
        cnt = np.zeros(known.shape, dtype=np.float32)
        for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            sh_rgb = np.roll(rgb, (dy, dx), axis=(0, 1))
            sh_k = np.roll(known, (dy, dx), axis=(0, 1)).astype(np.float32)
            acc += sh_rgb * sh_k[:, :, None]
            cnt += sh_k
        new = (~known) & (cnt > 0)
        if not new.any():
            break
        rgb[new] = acc[new] / cnt[new][:, None]
        known = known | new
    out = np.dstack([np.clip(rgb, 0, 255), alpha]).astype(np.uint8)
    return Image.fromarray(out, "RGBA")


def clean_crop(d, a, drop_columns=True, min_rel=0.02):
    """Zero the alpha of tiny stray fragments and (optionally) full-height brown bark strips from the scan."""
    if ndimage is None:
        return a
    aa = np.asarray(a)
    dd = np.asarray(d.convert("RGB"))
    lab, n = ndimage.label(aa > 32)
    if n == 0:
        return a
    objs = ndimage.find_objects(lab)
    sizes = ndimage.sum(np.ones_like(lab), lab, range(1, n + 1))
    h, w = aa.shape
    mx = float(sizes.max())
    keep = np.zeros(n + 1, dtype=bool)
    for i in range(n):
        if sizes[i] < max(30.0, min_rel * mx):
            continue
        sl = objs[i]
        ch, cw = sl[0].stop - sl[0].start, sl[1].stop - sl[1].start
        if drop_columns and (ch > 0.85 * h or cw > 0.85 * w):
            m = lab[sl] == i + 1
            col = dd[sl][m].mean(axis=0)
            if col[0] > col[1]:  # bark/stem strip, not leaf
                continue
        keep[i + 1] = True
    out = aa.copy()
    out[~keep[lab]] = 0
    return Image.fromarray(out, "L")


def build_atlas(diff_path, alpha_path, regions, size=(2048, 2048)):
    """Crop each region (fractions of the source) and fit it into its atlas rect (pixels).

    The source alpha map gives clean cut-outs (no black-background thresholding).
    Returns (RGBA atlas image, glTF UV rects with v up).
    """
    diff = Image.open(diff_path).convert("RGB")
    alpha = Image.open(alpha_path).convert("L")
    w, h = diff.size
    atlas = Image.new("RGBA", size, (0, 0, 0, 0))
    rects = []
    for box, (rx, ry, rw, rh), drop_columns in regions:
        px0, py0 = int(box[0] * w), int(box[1] * h)
        px1, py1 = int(box[2] * w), int(box[3] * h)
        d = diff.crop((px0, py0, px1, py1))
        a = clean_crop(d, alpha.crop((px0, py0, px1, py1)), drop_columns=drop_columns)
        scale = min(rw / float(d.width), rh / float(d.height))
        nw, nh = max(1, int(round(d.width * scale))), max(1, int(round(d.height * scale)))
        d = d.resize((nw, nh), Image.LANCZOS)
        a = a.resize((nw, nh), Image.LANCZOS)
        rgba = Image.merge("RGBA", (*d.split(), a))
        ox, oy = rx + (rw - nw) // 2, ry + (rh - nh) // 2
        atlas.alpha_composite(rgba, (ox, oy))
        u0, u1 = ox / float(size[0]), (ox + nw) / float(size[0])
        v0, v1 = 1.0 - (oy + nh) / float(size[1]), 1.0 - oy / float(size[1])
        rects.append((u0, v0, u1, v1))
    return bleed_rgb(atlas), rects


# --- Atlas layouts -----------------------------------------------------------
# Each entry: (source crop fractions, atlas rect in pixels, drop full-height brown bark strips).
# Leaf cards: jacaranda fronds fill the top half and the bottom halves at near source resolution.
LEAF_REGIONS = [
    ((0.155, 0.015, 0.995, 0.478), (0, 0, 2048, 1024), True),
    ((0.000, 0.318, 0.435, 0.702), (0, 1024, 1024, 1024), True),
    ((0.238, 0.583, 1.000, 1.000), (1024, 1024, 1024, 1024), True),
]
# Second tree: searsia_lucida leaf cluster (top) plus bare twigs (bottom-left).
SEARSIA_REGIONS = [
    ((0.020, 0.060, 0.605, 0.410), (0, 0, 2048, 1024), True),
    ((0.050, 0.420, 0.560, 1.000), (0, 1024, 1024, 1024), False),
]
# Shrubs: natural leaf sprays cropped from the shrub branch scans.
SHRUB02_REGIONS = [
    ((0.260, 0.060, 0.490, 0.860), (0, 0, 1024, 2048), True),
    ((0.500, 0.020, 0.950, 0.920), (1024, 0, 1024, 2048), True),
]
SHRUB04_REGIONS = [
    ((0.200, 0.040, 0.680, 0.620), (0, 0, 1024, 1024), True),
    ((0.180, 0.400, 0.680, 0.990), (1024, 0, 1024, 1024), True),
    ((0.020, 0.070, 0.300, 0.960), (0, 1024, 512, 1024), True),
]
# Grass: five clumps cropped from the bottom rows of the grass_medium_01 scan.
GRASS_REGIONS = [
    ((0.185, 0.735, 0.500, 0.915), (0, 0, 1024, 512), True),
    ((0.575, 0.744, 0.925, 0.876), (1024, 0, 1024, 512), True),
    ((0.020, 0.862, 0.215, 1.000), (0, 512, 1024, 512), True),
    ((0.225, 0.874, 0.515, 1.000), (1024, 512, 1024, 512), True),
    ((0.565, 0.852, 0.805, 1.000), (0, 1024, 1024, 512), True),
]


def build_textures():
    os.makedirs(OUT, exist_ok=True)
    rects = {}
    jobs = [
        ("leaf_atlas.png", "jacaranda_tree_leaves_diff_4k.jpg", "jacaranda_tree_leaves_alpha_4k.jpg", LEAF_REGIONS),
        ("leaf_atlas_02.png", "searsia_lucida_diff_4k.jpg", "searsia_lucida_alpha_4k.jpg", SEARSIA_REGIONS),
        ("shrub_atlas.png", "shrub_02_diff_4k.jpg", "shrub_02_alpha_4k.jpg", SHRUB02_REGIONS),
        ("shrub_atlas_02.png", "shrub_04_diff_4k.jpg", "shrub_04_alpha_4k.jpg", SHRUB04_REGIONS),
        ("grass_atlas.png", "grass_medium_01_diff_4k.jpg", "grass_medium_01_alpha_4k.jpg", GRASS_REGIONS),
    ]
    for name, diff, alpha, regions in jobs:
        img, r = build_atlas(os.path.join(SRC_TEX, diff), os.path.join(SRC_TEX, alpha), regions)
        img.save(os.path.join(OUT, name))
        rects[name] = r
        print("atlas %-18s %s  %d cells" % (name, img.size, len(r)))
    # Tileable bark (diffuse, normal, roughness) - replaces the old trunk scan atlas.
    Image.open(os.path.join(SRC_TEX, "bark_brown_02_D_2k.jpg")).convert("RGB").save(os.path.join(OUT, "bark.png"))
    Image.open(os.path.join(SRC_TEX, "bark_brown_02_N_2k.jpg")).convert("RGB").save(os.path.join(OUT, "bark_n.png"))
    Image.open(os.path.join(SRC_TEX, "bark_brown_02_R_2k.jpg")).convert("L").save(os.path.join(OUT, "bark_r.png"))
    print("textures ->", OUT)
    return rects


# --- tiny glTF binary writer -------------------------------------------------

class Mesh:
    def __init__(self):
        self.prims = {}   # material name -> dict(pos=[], nrm=[], uv=[], idx=[])

    def prim(self, mat):
        return self.prims.setdefault(mat, {"pos": [], "nrm": [], "uv": [], "idx": []})

    def tri(self, mat, pts, nrm, uvs):
        p = self.prim(mat)
        base = len(p["pos"])
        p["pos"] += pts
        p["nrm"] += [nrm] * 3
        p["uv"] += uvs
        p["idx"] += [base, base + 1, base + 2]

    def quad_uv(self, mat, a, b, c, d, nrm, uvs):
        """Quad a,b,c,d counter-clockwise with explicit per-corner UVs."""
        p = self.prim(mat)
        base = len(p["pos"])
        p["pos"] += [a, b, c, d]
        p["nrm"] += [nrm] * 4
        p["uv"] += list(uvs)
        p["idx"] += [base, base + 1, base + 2, base, base + 2, base + 3]

    def cylinder(self, mat, p0, p1, r0, r1, sides=6, v0=0.0, v1=1.0):
        p0, p1 = np.array(p0, float), np.array(p1, float)
        axis = p1 - p0
        length = float(np.linalg.norm(axis))
        if length < 1e-6:
            return
        axis /= length
        ref = np.array([1.0, 0.0, 0.0]) if abs(axis[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
        bx = np.cross(axis, ref); bx /= np.linalg.norm(bx)
        bz = np.cross(axis, bx)
        p = self.prim(mat)
        base = len(p["pos"])
        for i in range(sides):
            ang = 2 * math.pi * i / sides
            radial = bx * math.cos(ang) + bz * math.sin(ang)
            p["pos"].append(tuple(p0 + radial * r0))
            p["nrm"].append(tuple(radial))
            p["uv"].append((i / sides * 2.0, v0))
            p["pos"].append(tuple(p1 + radial * r1))
            p["nrm"].append(tuple(radial))
            p["uv"].append((i / sides * 2.0, v1))
        for i in range(sides):
            a = base + i * 2
            b = base + ((i + 1) % sides) * 2
            p["idx"] += [a, b, a + 1, b, a + 1, b + 1]

    def to_glb(self, path, materials, textures):
        """materials: {name: {baseColor: png filename}}; textures: {filename: bytes}."""
        bin_parts, views, accessors, primitives, mats = [], [], [], [], []
        offset = 0

        def add_view(data, target=None):
            nonlocal offset
            pad = (4 - len(data) % 4) % 4
            v = {"buffer": 0, "byteOffset": offset, "byteLength": len(data)}
            if target:
                v["target"] = target
            views.append(v)
            bin_parts.append(data + b"\x00" * pad)
            offset += len(data) + pad
            return len(views) - 1

        mat_names = [m for m in materials if m in self.prims]
        tex_index = {}
        images = []
        for m in mat_names:
            png = materials[m]["baseColor"]
            if png not in tex_index:
                tex_index[png] = len(images)
                images.append({"uri": png, "bufferView": add_view(textures[png]), "mimeType": "image/png"})
        for mi, m in enumerate(mat_names):
            p = self.prims[m]
            pos = np.array(p["pos"], dtype=np.float32)
            nrm = np.array(p["nrm"], dtype=np.float32)
            uv = np.array(p["uv"], dtype=np.float32)
            idx = np.array(p["idx"], dtype=np.uint32)
            v_pos = add_view(pos.tobytes(), 34962)
            v_nrm = add_view(nrm.tobytes(), 34962)
            v_uv = add_view(uv.tobytes(), 34962)
            v_idx = add_view(idx.tobytes(), 34963)
            accessors += [
                {"bufferView": v_pos, "componentType": 5126, "count": len(pos), "type": "VEC3",
                 "min": pos.min(axis=0).tolist(), "max": pos.max(axis=0).tolist()},
                {"bufferView": v_nrm, "componentType": 5126, "count": len(nrm), "type": "VEC3"},
                {"bufferView": v_uv, "componentType": 5126, "count": len(uv), "type": "VEC2"},
                {"bufferView": v_idx, "componentType": 5125, "count": len(idx), "type": "SCALAR"},
            ]
            a = len(accessors) - 4
            primitives.append({"attributes": {"POSITION": a, "NORMAL": a + 1, "TEXCOORD_0": a + 2}, "indices": a + 3, "material": mi})
            mats.append({"name": m, "doubleSided": True, "alphaMode": "MASK" if materials[m].get("masked") else "OPAQUE",
                         "pbrMetallicRoughness": {"baseColorTexture": {"index": tex_index[materials[m]["baseColor"]]},
                                                  "metallicFactor": 0.0, "roughnessFactor": 0.85}})
        gltf = {
            "asset": {"version": "2.0", "generator": "DriftGame make_foliage_assets.py"},
            "scene": 0, "scenes": [{"nodes": [0]}], "nodes": [{"mesh": 0}],
            "meshes": [{"primitives": primitives}], "materials": mats,
            "images": images,
            "textures": [{"source": i} for i in range(len(images))],
            "samplers": [{"magFilter": 9729, "minFilter": 9987, "wrapS": 33071, "wrapT": 33071}],
            "buffers": [{"byteLength": offset}],
            "bufferViews": views, "accessors": accessors,
        }
        for t in gltf["textures"]:
            t["sampler"] = 0
        j = json.dumps(gltf, separators=(",", ":")).encode("utf-8")
        j += b" " * ((4 - len(j) % 4) % 4)
        bin_data = b"".join(bin_parts)
        total = 12 + 8 + len(j) + 8 + len(bin_data)
        with open(path, "wb") as f:
            f.write(struct.pack("<III", 0x46546C67, 2, total))
            f.write(struct.pack("<II", len(j), 0x4E4F534A)); f.write(j)
            f.write(struct.pack("<II", len(bin_data), 0x004E4942)); f.write(bin_data)
        tris = sum(len(p["idx"]) // 3 for p in self.prims.values())
        print("mesh %-20s %5d tris  %s  (%.1f KB)" % (os.path.basename(path), tris, "/".join(mat_names), total / 1024.0))


# --- geometry ---------------------------------------------------------------

def unit(v):
    v = np.array(v, float)
    n = float(np.linalg.norm(v))
    return v / n if n > 1e-9 else np.array([1.0, 0.0, 0.0])


def uv_aspect(cell):
    u0, v0, u1, v1 = cell
    return (u1 - u0) / max(v1 - v0, 1e-6)


def fit_size(cell, max_w, max_h):
    """Card width/height that keeps the atlas cell's aspect ratio."""
    a = uv_aspect(cell)
    if a >= 1.0:
        return max_w, max_w / a
    return max_h * a, max_h


def card(mesh, mat, center, w, h, cell, rng, tilt_deg, upright_bias=0.0, bend=0.14):
    """One slightly bowed leaf card at `center` with a random orientation; w,h in metres."""
    yaw = rng.uniform(0, 2 * math.pi)
    face = np.array([math.cos(yaw), 0.0, math.sin(yaw)])
    up0 = np.array([0.0, 1.0, 0.0])
    tilt = math.radians(rng.uniform(-tilt_deg, tilt_deg))
    up = unit(up0 * math.cos(tilt) + face * math.sin(tilt) + np.array([0.0, upright_bias, 0.0]))
    right = unit(np.cross(up, face))
    up = unit(np.cross(right, face))
    nrm = unit(np.cross(right, up))
    c = np.array(center, float)
    u0, v0, u1, v1 = cell
    um = (u0 + u1) * 0.5
    # Two quads: the middle column is pushed out along the card normal so it is not a flat billboard.
    a = c - right * w * 0.5 - up * h * 0.5
    b = c + right * w * 0.5 - up * h * 0.5
    cc = c + right * w * 0.5 + up * h * 0.5
    d = c - right * w * 0.5 + up * h * 0.5
    mb = c - up * h * 0.5 + nrm * (bend * w)
    mt = c + up * h * 0.5 + nrm * (bend * w)
    mesh.quad_uv(mat, tuple(a), tuple(mb), tuple(mt), tuple(d), tuple(nrm),
                 ((u0, v0), (um, v0), (um, v1), (u0, v1)))
    mesh.quad_uv(mat, tuple(mb), tuple(b), tuple(cc), tuple(mt), tuple(nrm),
                 ((um, v0), (u1, v0), (u1, v1), (um, v1)))


def make_tree(path, seed, height, trunk_top, canopy_center, canopy_radii,
              leaf_cells, n_cards, card_w, card_h, branch_cells=None, n_branches=0, branch_size=1.1, bark_h=6.0):
    rng = random.Random(seed)
    m = Mesh()
    # Trunk: 4 tapered segments with a slight lean, then 3 branches into the canopy.
    pts = [(0.0, 0.0, 0.0)]
    for i in range(1, 5):
        t = i / 4.0
        pts.append((math.sin(t * 1.7 + seed) * 0.16, trunk_top * t, math.cos(t * 1.3 + seed * 2) * 0.12))
    radii = [0.24, 0.19, 0.15, 0.115, 0.09]
    for i in range(4):
        m.cylinder("bark", pts[i], pts[i + 1], radii[i], radii[i + 1], sides=6, v0=bark_h * i / 4.0, v1=bark_h * (i + 1) / 4.0)
    for k in range(3):
        ang = k * 2.1 + seed
        tip = (canopy_center[0] + math.cos(ang) * canopy_radii[0] * 0.55,
               canopy_center[1] - canopy_radii[1] * 0.35,
               canopy_center[2] + math.sin(ang) * canopy_radii[2] * 0.55)
        m.cylinder("bark", pts[-1], tip, 0.075, 0.025, sides=5, v0=bark_h * 0.8, v1=bark_h)
    # Optional bare twig cards inside the canopy (second tree species).
    for _ in range(n_branches):
        p = unit([rng.uniform(-1, 1) for _ in range(3)]) * rng.uniform(0.35, 0.85)
        c = (canopy_center[0] + p[0] * canopy_radii[0], canopy_center[1] + p[1] * canopy_radii[1],
             canopy_center[2] + p[2] * canopy_radii[2])
        cell = rng.choice(branch_cells)
        w, h = fit_size(cell, branch_size * rng.uniform(0.85, 1.2), branch_size * rng.uniform(0.85, 1.2))
        card(m, "leaves2", c, w, h, cell, rng, tilt_deg=25.0, bend=0.05)
    # Canopy cards on a shell inside the ellipsoid.
    for _ in range(n_cards):
        while True:
            p = np.array([rng.uniform(-1, 1) for _ in range(3)])
            if 0.12 < np.linalg.norm(p) <= 1.0:
                break
        p = unit(p) * rng.uniform(0.45, 1.0)
        c = (canopy_center[0] + p[0] * canopy_radii[0],
             canopy_center[1] + p[1] * canopy_radii[1],
             canopy_center[2] + p[2] * canopy_radii[2])
        cell = rng.choice(leaf_cells)
        w, h = fit_size(cell, card_w * rng.uniform(0.8, 1.2), card_h * rng.uniform(0.8, 1.2))
        card(m, "leaves", c, w, h, cell, rng, tilt_deg=55.0)
    # Bark material is listed last so the GLB gets one slot per material.
    m.to_glb(path, {"leaves": {"baseColor": "leaf_atlas.png", "masked": True},
                    "leaves2": {"baseColor": "leaf_atlas_02.png", "masked": True},
                    "bark": {"baseColor": "bark.png"}}, textures)


def make_shrub(path, seed, height, width, n_cards, cells, mat_name, max_h, max_w, stems=3):
    rng = random.Random(seed)
    m = Mesh()
    # A few thin woody stems from the base up into the leaf mass.
    for _ in range(stems):
        ang = rng.uniform(0, 2 * math.pi)
        tip = (math.cos(ang) * width * rng.uniform(0.12, 0.35), height * rng.uniform(0.45, 0.8),
               math.sin(ang) * width * rng.uniform(0.12, 0.35))
        m.cylinder("bark", (rng.uniform(-0.05, 0.05), 0.0, rng.uniform(-0.05, 0.05)), tip,
                   0.025, 0.008, sides=5, v0=0.0, v1=max(0.3, tip[1] / 0.9))
    for _ in range(n_cards):
        ang = rng.uniform(0, 2 * math.pi)
        r = math.sqrt(rng.random()) * width * 0.5
        c = (math.cos(ang) * r, rng.uniform(0.28, 1.0) * height, math.sin(ang) * r)
        cell = rng.choice(cells)
        w, h = fit_size(cell, max_w * rng.uniform(0.8, 1.15), max_h * rng.uniform(0.8, 1.15))
        card(m, mat_name, c, w, h, cell, rng, tilt_deg=30.0, bend=0.1)
    m.to_glb(path, {mat_name: {"baseColor": mats_png[mat_name], "masked": True},
                    "bark": {"baseColor": "bark.png"}}, textures)


def make_grass(path, seed, width, height, n_cards, cells):
    rng = random.Random(seed)
    m = Mesh()
    for i in range(n_cards):
        yaw = (i * math.pi / n_cards) + rng.uniform(-0.18, 0.18)
        right = np.array([math.cos(yaw), 0.0, math.sin(yaw)])
        up = unit(np.array([0.0, 1.0, 0.0]) + np.array([-math.sin(yaw), 0.0, math.cos(yaw)]) * rng.uniform(-0.2, 0.2))
        nrm = unit(np.cross(right, up))
        cell = cells[i % len(cells)]
        w, h = fit_size(cell, width * rng.uniform(0.85, 1.2), height * rng.uniform(0.8, 1.25))
        c = np.array([rng.uniform(-0.08, 0.08), h * 0.5, rng.uniform(-0.08, 0.08)])
        a = c - right * w * 0.5 - up * h * 0.5
        b = c + right * w * 0.5 - up * h * 0.5
        cc = c + right * w * 0.5 + up * h * 0.5
        d = c - right * w * 0.5 + up * h * 0.5
        m.quad_uv("grass", tuple(a), tuple(b), tuple(cc), tuple(d), tuple(nrm),
                  ((cell[0], cell[1]), (cell[2], cell[1]), (cell[2], cell[3]), (cell[0], cell[3])))
    m.to_glb(path, {"grass": {"baseColor": "grass_atlas.png", "masked": True}}, textures)


mats_png = {"leaves": "leaf_atlas.png", "leaves2": "leaf_atlas_02.png",
            "shrub": "shrub_atlas.png", "shrub2": "shrub_atlas_02.png", "grass": "grass_atlas.png"}

if __name__ == "__main__":
    ensure_downloads()
    rects = build_textures()
    os.makedirs(os.path.join(OUT, "meshes"), exist_ok=True)
    textures = {}
    for png in ("leaf_atlas.png", "leaf_atlas_02.png", "shrub_atlas.png", "shrub_atlas_02.png",
                "grass_atlas.png", "bark.png"):
        with open(os.path.join(OUT, png), "rb") as f:
            textures[png] = f.read()
    # Textures are written next to the GLBs so their relative URIs resolve on import.
    for name, data in textures.items():
        with open(os.path.join(OUT, "meshes", name), "wb") as f:
            f.write(data)
    meshes = os.path.join(OUT, "meshes")
    leaf = rects["leaf_atlas.png"]
    searsia = rects["leaf_atlas_02.png"]
    shrub02 = rects["shrub_atlas.png"]
    shrub04 = rects["shrub_atlas_02.png"]
    grass = rects["grass_atlas.png"]
    make_tree(os.path.join(meshes, "SM_tree_01.glb"), 1, 10.5, 4.8, (0.0, 7.3, 0.0), (3.5, 2.7, 3.5),
              leaf, 56, 2.4, 1.35)
    make_tree(os.path.join(meshes, "SM_tree_02.glb"), 2, 7.6, 3.0, (0.0, 5.1, 0.0), (2.3, 2.2, 2.3),
              [searsia[0]], 42, 2.0, 1.25, branch_cells=[searsia[1]], n_branches=10, branch_size=1.1)
    make_shrub(os.path.join(meshes, "SM_shrub_01.glb"), 3, 1.35, 1.55, 16, shrub02, "shrub", 1.5, 0.85)
    make_shrub(os.path.join(meshes, "SM_shrub_02.glb"), 4, 1.7, 1.35, 18, shrub04, "shrub2", 1.15, 1.0)
    make_grass(os.path.join(meshes, "SM_grass_01.glb"), 5, 0.95, 0.5, 5, grass)
    make_grass(os.path.join(meshes, "SM_grass_02.glb"), 6, 1.5, 0.85, 6, grass)
    print("done ->", meshes)
