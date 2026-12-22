# Track sources: AC, ACC, Dirt Rally 2.0

Personal project. Everything extracted from the owner's own game installs stays on this PC
(or friends-only): never committed, never published. We reimplement readers from the formats,
we do not copy anyone's code. Outputs go to `C:\Dev\ac_re\...` or `unreal/DriftGame/Tracks`
(gitignored).

## What DriftCore / DriftGame need from any track
| Need | How the game takes it today |
|---|---|
| Road + run-off mesh | glTF merged per surface, node names `ROAD_n`, `KERB_n`, `GRASS_n`, `GRAVEL_n`, `DIRT_n`, `SAND_n`, `CONCRETE_n`, `WALL_n`; `_HIDDEN` = collision only |
| Collision | `build_track_level.py` sets complex collision; `FDriftUnrealWorld` line-traces and reads the surface word from the mesh name |
| Surface friction | not yet: the game uses fixed per-word values. `track.json` now carries the source's own table (`surfaces`, friction per KEY) ready for use |
| Start points | `START` / `START_AHEAD` markers -> PlayerStart |
| Centre line / AI line | none yet. Needed for the minimap, a ghost, lap timing, and (later) AI |
| Props / environment | visual `VIS_n` chunks (150 m cells, merged by material); `keep_materials` keeps the source textures |

## Assetto Corsa (done up to the road)
- Files: `content/tracks/<id>/` : `<id>.kn5` + numbered side `.kn5` files, `models.ini` or
  `models_<layout>.ini` (which files, which offset), `data/surfaces.ini` (+ `<layout>/data/`
  overrides), `ai/fast_lane.ai` (centre/racing line), `map.png` + `data/map.ini`, `ui/`.
- Reader code that exists: `Kn5Loader` (v5/6 kn5, unencrypted), `AcIni`, `ExternalTrackLoader.classify`
  (mesh name `<digits><KEY>` -> surface), `UnrealAcTrackExporter`, and (new) `AcTrackPackage`
  (models*.ini layouts, positions, surfaces.ini).
- Found on a real track (2026-12): Kunos tracks (ks_red_bull_ring) keep the road, kerbs, walls
  in `1.kn5`, not in `<id>.kn5`, and the pit dummies in another file. The old exporter read only the
  main kn5, so it produced visuals and **no road**. Fixed: the exporter now takes the track folder,
  reads the chosen layout's models file and merges every model (road, walls, kerbs, grass, sand...).
  Single-kn5 mode (Brooklyn Park style) still works.
- Racing line: `AcFastLane` reads `ai/fast_lane.ai` (v7). The exporter writes `racing_line.json`, the spawn faces along the line,
  and Drift Lab's reset puts the car back on it.
- Spawn: racing line first; else the start dummy if it lies on the road; else `RoadSpawn` picks a road spot and the heading with the
  longest clear run (on the road, no wall) near it. Pit-lane pads do not count as road (Brooklyn Park's pit dummy sat on an isolated
  pit pad facing a fence). track.json records `spawn` (racing_line / dummy / road / origin).
- Foliage: the exporter writes `foliage_points.json` (Drift Lab `FoliageScatter` + `data/foliage/foliage_species.json`): trees,
  bushes and grass kept off the road/kerbs and walls, dense near the road and thinning out. Unreal builds the card meshes and
  wind materials from CC0 Poly Haven textures (`Scripts/make_foliage_assets.py`, `Scripts/build_foliage.py`) and instances them
  in `build_track_level.py`. AC tracks also get our world-projected tiling asphalt on their ROAD mesh (`road_material: false` in
  track.json keeps the AC texture).
- Still missing: friction table consumed by DriftUnrealWorld,
  ROTATION in models.ini (flagged as a warning), encrypted kn5 files (some paid DLC), multi-layout
  `data/` extras (cameras, ai_hints), AC surface sound/vibration (`SIN_HEIGHT` bumps).
- Risks: very large kn5 (311 MB main file; full visual export takes minutes and a 1 GB glb: use
  `--physics-only` for a fast drivable test); some mods name road meshes outside the `1ROAD` pattern;
  a few tracks position side files with a rotation.

## Racing-line files (`AcFastLane`, AC v7 and ACC v8)
Header 16 bytes: int32 version (7 AC / 8 ACC), int32 count, 2 zero ints. Then `count` points
(AC: 20 bytes, float32 x y z + cumulative length + index; ACC: 36 bytes, float64 x y z + length + index),
an int32 count (ACC: + 16 zero bytes), then `count` extras (AC: 18 x float32, 72 B; ACC: 20 x float32, 80 B):
AC = speed m/s, gas, brake, lat_g, radius, side_left, side_right, camber, direction, normal xyz, length, forward xyz, tag, grade;
ACC = radius, 4 edge distances, small slope-like value, turn side +-1, up xyz, cumulative length, forward xyz, 6 zero words.
ACC files: `AC2/Content/Cache/<track>/fastlane.ai` for 25 tracks, 5.0 m spacing, no per-point speed (derived from radius).
After the extras both versions carry a spatial grid (10 m cells -> point index lists), ignored.

## Assetto Corsa Competizione (next block)
- Files: Unreal Engine 4 `.pak` archives under `ACC/Content/Paks` (not kn5/ini). The track meshes are
  `.uasset/.uexp/.ubulk` inside. Per the research, the paks may be AES-encrypted (a 2018 forum thread
  mentions a key; unverified for current builds).
- Reader needed: a pak reader (UAssetAPI is MIT; pak format is documented) + a mesh/spline reader
  for UE4 static meshes. No open tool was found that exports ACC track meshes or centre lines.
- Reusable: exporter back-end (glTF per surface, `track.json`), `build_track_level.py`, surface naming.
  New: pak reader, UE4 mesh -> glTF, surface from material/physical-material names, spline/centre line.
- Risks: encryption keys change per build; laser-scan meshes are huge; collision meshes may be separate
  from render meshes; legal rule = personal use only, outputs stay private.

## Dirt Rally 2.0 (readable with NeFS Edit's library)
- Archives: `locations/<country>__<stage>.nefs` (NeFS 2.0, encrypted header + zlib chunks) open with NefsLib 0.6.0 (the library behind NeFS Edit,
  MIT, https://github.com/EgoEngineModding/ego.nefsedit) - read-only listing and per-file extraction work headless. `game.dat` has its header
  stripped (it is inside the exe): not touched yet. Extracted data lives on E:\dr2_extract, never in git.
- A stage folder (Wales route 0, 255 files, 5 GB): per route `track_spline.xml` (centre/left/right splines, plain XML), `ai_track.xml` (EGO binary
  XML: 1031 gates with road limits, brake/hold lines with corner speeds), co-driver call file (binary XML), `track.jpk` + `*.cqtc` (collision, boundary,
  reset lines), `route_*.pssg` / `tracksplit.pssg` (visual mesh, ~3 GB), `surface_deg.xml` (surface blend, no friction numbers).
- Our code: `drift-sim/tools/dr2_stage.py` reads the binary XML (format notes in its docstring), and builds `racing_line.json` (open line, per-point speed
  and road limits) + `pacenotes.json`. The stored spline repeats stretches (59 jump-backs on Wales route 0): `dedupe_cps` removes them.
- Not yet: the DR2 world frame -> our glb frame (needs one converted mesh), friction/grip and car physics (probably in game.dat / the exe).

## Order of work
1. (done) AC folder + layouts + surfaces table -> exporter.
2. AC: read `surfaces.ini` friction in `FDriftUnrealWorld`; read `fast_lane.ai` -> centre line.
3. DR2: try EGO File Converter / PSSG editor on one stage archive; decide from the result.
4. ACC: pak reader + one static mesh -> glTF on one track.
