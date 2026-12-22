"""Builds our roadside foliage mesh + texture sources from CC0 Poly Haven textures.

Run with Python 3 (needs Pillow + numpy), from anywhere:
    py -3.13 unreal/DriftGame/Scripts/make_foliage_assets.py
Then in Unreal (headless or editor Output Log):
    py "<project>/Scripts/build_foliage.py"

Output:  <project>/SourceAssets/Foliage/*.glb and *.png   (our own low-poly card meshes + textures)
Inputs:  <project>/SourceTextures/Foliage/*.jpg           (downloaded once from Poly Haven, CC0)

Foliage in shipped games is usually crossed alpha cards, not raw scans: Poly Haven's tree models are
2-17 million triangles each, far too heavy to instance. We keep their CC0 photo textures and build
small meshes around them: a leaf card atlas comes from the jacaranda_tree leaf scan (alpha made from
the black background), grass clumps are cropped from grass_medium_01 (same alpha trick), bark from the
jacaranda trunk. Each mesh is a few dozen triangles, double-sided and wind-animated in Unreal.
"""
import json
import math
import os
import random
import struct
import urllib.request

import numpy as np
from PIL import Image

PROJECT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
SRC_TEX = os.path.join(PROJECT, "SourceTextures", "Foliage")
OUT = os.path.join(PROJECT, "SourceAssets", "Foliage")

# Poly Haven asset id -> files needed (from the 1k glTF package; all CC0).
PH_ASSETS = {
    "jacaranda_tree": ["leaves_diff", "trunk_diff", "trunk_nor_gl"],
    "grass_medium_01": ["diff"],
}
PH_BASE = "https://dl.polyhaven.org/file/ph-assets/Models/jpg/1k/%s/%s_%s_1k.jpg"


def fetch(url, timeout=120):
    req = urllib.request.Request(url, headers={"User-Agent": "DriftGame-foliage-builder/1.0"})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return r.read()


def ensure_downloads():
    os.makedirs(SRC_TEX, exist_ok=True)
    for asset, parts in PH_ASSETS.items():
        for part in parts:
            path = os.path.join(SRC_TEX, "%s_%s_1k.jpg" % (asset, part))
            if os.path.exists(path):
                continue
            url = PH_BASE % (asset, asset, part)
            print("download", url)
            with open(path, "wb") as f:
                f.write(fetch(url))


def alpha_from_black(img, lo=0.035, hi=0.13):
    """RGBA from a photo on a black background: bright pixels opaque, black transparent."""
    rgb = np.asarray(img.convert("RGB"), dtype=np.float32) / 255.0
    lum = rgb.max(axis=2)
    a = np.clip((lum - lo) / (hi - lo), 0.0, 1.0)
    out = np.dstack([rgb, a])
    return Image.fromarray((out * 255.0 + 0.5).astype(np.uint8), "RGBA")


def build_textures():
    os.makedirs(OUT, exist_ok=True)
    # Leaf frond atlas (3 fronds on black -> RGBA) and bark.
    leaf = Image.open(os.path.join(SRC_TEX, "jacaranda_tree_leaves_diff_1k.jpg"))
    alpha_from_black(leaf).save(os.path.join(OUT, "leaf_atlas.png"))
    Image.open(os.path.join(SRC_TEX, "jacaranda_tree_trunk_diff_1k.jpg")).convert("RGB").save(
        os.path.join(OUT, "bark.png"))
    # Grass clump atlas: four clumps cropped from the bottom of the grass_medium_01 scan.
    g = Image.open(os.path.join(SRC_TEX, "grass_medium_01_diff_1k.jpg")).convert("RGB")
    w, h = g.size
    boxes = [(0.13, 0.74, 0.49, 0.98), (0.575, 0.74, 0.93, 0.98),
             (0.01, 0.86, 0.33, 1.0), (0.575, 0.86, 0.92, 1.0)]
    sheet = Image.new("RGBA", (512, 512), (0, 0, 0, 0))
    for i, (x0, y0, x1, y1) in enumerate(boxes):
        crop = g.crop((int(x0 * w), int(y0 * h), int(x1 * w), int(y1 * h))).resize((256, 256), Image.LANCZOS)
        sheet.paste(alpha_from_black(crop), ((i % 2) * 256, (i // 2) * 256))
    sheet.save(os.path.join(OUT, "grass_atlas.png"))
    print("textures ->", OUT)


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

    def quad(self, mat, a, b, c, d, nrm, uv_rect):
        """a,b,c,d counter-clockwise; uv_rect (u0,v0,u1,v1) with v up."""
        u0, v0, u1, v1 = uv_rect
        p = self.prim(mat)
        base = len(p["pos"])
        p["pos"] += [a, b, c, d]
        p["nrm"] += [nrm] * 4
        p["uv"] += [(u0, v0), (u1, v0), (u1, v1), (u0, v1)]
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
            p["idx"] += [a, b, a + 1, b, b + 1, a + 1]

    def to_glb(self, path, materials, textures):
        """materials: {name: {baseColor: png filename}}; textures: {filename: bytes}."""
        bin_parts, views, accessors, primitives, mats = [], [], [], [], []
        offset = 0

        def add_view(data, target=None):
            nonlocal offset
            pad = (4 - len(data) % 4) % 4
            views.append({"buffer": 0, "byteOffset": offset, "byteLength": len(data), **({"target": target} if target else {})})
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

def uv_rect(u0, v0, u1, v1):
    """Top-left pixel fractions -> glTF UV rect (v up)."""
    return (u0, 1.0 - v1, u1, 1.0 - v0)


# The three jacaranda frond cards in the atlas (top-left pixel fractions).
LEAF_CELLS = [uv_rect(0.14, 0.02, 1.0, 0.42), uv_rect(0.0, 0.31, 0.46, 0.72), uv_rect(0.23, 0.61, 1.0, 1.0)]
GRASS_CELLS = [uv_rect(i * 0.5, j * 0.5, i * 0.5 + 0.5, j * 0.5 + 0.5) for j in range(2) for i in range(2)]


def unit(v):
    v = np.array(v, float)
    n = float(np.linalg.norm(v))
    return v / n if n > 1e-9 else np.array([1.0, 0.0, 0.0])


def card(mesh, mat, center, w, h, cell, rng, tilt_deg, upright_bias=0.0, normal_weight=(0.0, 1.0, 0.0)):
    """One leaf card at `center` with a random orientation; w,h in metres."""
    # Base orientation: vertical card facing a random horizontal direction (like a billboard around Y).
    yaw = rng.uniform(0, 2 * math.pi)
    face = np.array([math.cos(yaw), 0.0, math.sin(yaw)])
    right0 = np.array([-math.sin(yaw), 0.0, math.cos(yaw)])
    up0 = np.array([0.0, 1.0, 0.0])
    tilt = math.radians(rng.uniform(-tilt_deg, tilt_deg))
    # Tilt the card around its right axis; upright_bias turns it back towards vertical.
    up = unit(up0 * math.cos(tilt) + face * math.sin(tilt) + np.array([0.0, upright_bias, 0.0]))
    right = unit(np.cross(up, face))
    up = unit(np.cross(right, face))
    nrm = unit(np.cross(right, up))
    c = np.array(center, float)
    a = c - right * w * 0.5 - up * h * 0.5
    b = c + right * w * 0.5 - up * h * 0.5
    cc = c + right * w * 0.5 + up * h * 0.5
    d = c - right * w * 0.5 + up * h * 0.5
    mesh.quad(mat, tuple(a), tuple(b), tuple(cc), tuple(d), tuple(nrm), cell)


def make_tree(path, seed, height, trunk_top, canopy_center, canopy_radii, n_cards, card_w, card_h, bark_h=6.0):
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
    # Canopy cards on a shell inside the ellipsoid.
    for _ in range(n_cards):
        while True:
            p = np.array([rng.uniform(-1, 1) for _ in range(3)])
            if 0.15 < np.linalg.norm(p) <= 1.0:
                break
        p = unit(p) * rng.uniform(0.55, 1.0)
        c = (canopy_center[0] + p[0] * canopy_radii[0],
             canopy_center[1] + p[1] * canopy_radii[1],
             canopy_center[2] + p[2] * canopy_radii[2])
        card(m, "leaves", c, card_w * rng.uniform(0.8, 1.2), card_h * rng.uniform(0.8, 1.2),
             rng.choice(LEAF_CELLS), rng, tilt_deg=55.0)
    m.to_glb(path, {"leaves": {"baseColor": "leaf_atlas.png", "masked": True}, "bark": {"baseColor": "bark.png"}}, textures)


def make_shrub(path, seed, height, width, n_cards, card_size):
    rng = random.Random(seed)
    m = Mesh()
    for _ in range(n_cards):
        ang = rng.uniform(0, 2 * math.pi)
        r = rng.uniform(0.0, width * 0.5)
        c = (math.cos(ang) * r, rng.uniform(0.3, 1.0) * height, math.sin(ang) * r)
        card(m, "leaves", c, card_size * rng.uniform(0.8, 1.2), card_size * rng.uniform(0.8, 1.2),
             rng.choice(LEAF_CELLS), rng, tilt_deg=35.0)
    m.to_glb(path, {"leaves": {"baseColor": "leaf_atlas.png", "masked": True}}, textures)


def make_grass(path, seed, width, height, n_cards):
    rng = random.Random(seed)
    m = Mesh()
    for i in range(n_cards):
        yaw = (i * math.pi / n_cards) + rng.uniform(-0.15, 0.15)
        right = np.array([math.cos(yaw), 0.0, math.sin(yaw)])
        up = unit(np.array([0.0, 1.0, 0.0]) + np.array([-math.sin(yaw), 0.0, math.cos(yaw)]) * rng.uniform(-0.18, 0.18))
        nrm = unit(np.cross(right, up))
        c = np.array([rng.uniform(-0.06, 0.06), height * 0.5, rng.uniform(-0.06, 0.06)])
        w = width * rng.uniform(0.85, 1.15)
        a = c - right * w * 0.5 - up * height * 0.5
        b = c + right * w * 0.5 - up * height * 0.5
        cc = c + right * w * 0.5 + up * height * 0.5
        d = c - right * w * 0.5 + up * height * 0.5
        m.quad("leaves", tuple(a), tuple(b), tuple(cc), tuple(d), tuple(nrm), rng.choice(GRASS_CELLS))
    m.to_glb(path, {"leaves": {"baseColor": "grass_atlas.png", "masked": True}}, textures)


if __name__ == "__main__":
    ensure_downloads()
    build_textures()
    os.makedirs(os.path.join(OUT, "meshes"), exist_ok=True)
    textures = {
        "leaf_atlas.png": open(os.path.join(OUT, "leaf_atlas.png"), "rb").read(),
        "bark.png": open(os.path.join(OUT, "bark.png"), "rb").read(),
        "grass_atlas.png": open(os.path.join(OUT, "grass_atlas.png"), "rb").read(),
    }
    # Textures are written next to the GLBs so their relative URIs resolve on import.
    for name, data in textures.items():
        with open(os.path.join(OUT, "meshes", name), "wb") as f:
            f.write(data)
    meshes = os.path.join(OUT, "meshes")
    make_tree(os.path.join(meshes, "SM_tree_01.glb"), 1, 10.5, 4.8, (0.0, 7.3, 0.0), (3.5, 2.7, 3.5), 30, 2.5, 1.7)
    make_tree(os.path.join(meshes, "SM_tree_02.glb"), 2, 7.6, 3.0, (0.0, 5.1, 0.0), (2.3, 2.2, 2.3), 26, 2.1, 1.5)
    make_shrub(os.path.join(meshes, "SM_shrub_01.glb"), 3, 1.25, 1.5, 9, 1.05)
    make_shrub(os.path.join(meshes, "SM_shrub_02.glb"), 4, 1.7, 1.2, 10, 1.15)
    make_grass(os.path.join(meshes, "SM_grass_01.glb"), 5, 0.62, 0.5, 4)
    make_grass(os.path.join(meshes, "SM_grass_02.glb"), 6, 0.72, 0.85, 4)
    print("done ->", meshes)
