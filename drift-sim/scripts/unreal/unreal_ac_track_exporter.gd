class_name UnrealAcTrackExporter
extends RefCounted
## Exports an Assetto Corsa track (the player's own install) for DriftGame:
##   <out>/<id>/<id>.glb   driving surfaces merged per surface (ROAD_1, KERB_2,
##                         GRASS_3 ...; physics-only ones as ROAD_HIDDEN_4),
##                         everything else as visual-only VIS_<cell> chunks
##                         (merged by material in 150 m cells), plus START /
##                         START_AHEAD markers at the pit spawn (AC_PIT_0)
##   <out>/<id>/track.json  keep_materials: Unreal keeps AC's own textures;
##                         also the layout, the model files used, AC's surfaces.ini
##                         (friction per surface KEY) and any warnings
## AC naming: "<digit><SURFACE>..." meshes are physics surfaces (see
## ExternalTrackLoader.classify). Nothing here may be committed: it is the
## track author's content.

const CELL := 150.0
const UE_WORD := {"asphalt": "ROAD", "kerb": "KERB", "grass": "GRASS", "sand": "SAND",
	"gravel": "GRAVEL", "dirt": "DIRT", "concrete": "CONCRETE", "wall": "WALL",
	"dust": "DUST", "paving": "PAVING", "paint": "PAINT"}


## track_path: a .kn5 (that one model) or an AC track folder (every model of a layout, from
## models*.ini - Kunos tracks keep the road in numbered side files, not in <track>.kn5).
## opts: {layout: "layout_gp", physics_only: true to skip the visual chunks}
static func export_track(track_path: String, out_dir: String, track_name := "", opts := {}) -> Dictionary:
	track_path = track_path.replace("\\", "/")
	var models: Array = []
	var pkg := {}
	if track_path.get_extension().to_lower() == "kn5":
		models.append({"file": track_path.get_file(), "path": track_path, "position": Vector3.ZERO, "rotated": false})
		if track_name == "":
			track_name = track_path.get_file().get_basename()
	else:
		pkg = AcTrackPackage.resolve(track_path, str(opts.get("layout", "")))
		if not pkg.ok:
			return {"ok": false, "message": str(pkg.error)}
		models = pkg.models
		if track_name == "":
			track_name = track_path.rstrip("/").get_file() + ("" if pkg.layout == "" else "_" + str(pkg.layout))
	var physics_only: bool = opts.get("physics_only", false)
	var foliage: bool = opts.get("foliage", true)
	var id := JsonUtil.slugify(track_name)

	UnrealCarExporter.texture_is_colour = true
	var tex_cache := {}
	var out := Node3D.new()
	out.name = id
	var counts := {}
	var n := 0
	var vis := 0
	var start := Transform3D(Basis(), Vector3(0, 2, 0))
	var start_rank := 99
	var warnings: Array = []
	var road_tris := PackedVector3Array()   # road surface triangles, for a spawn when there is no usable start
	var wall_tris := PackedVector3Array()
	var fol_road := PackedVector3Array()     # everything paved (road, kerbs, pavement, pit lane): no vegetation on it
	var fol_ground := PackedVector3Array()   # grass, dirt, sand, gravel: where vegetation may grow
	for model: Dictionary in models:
		var kr := Kn5Loader.load_model(model.path, "", false)
		if not kr.ok:
			UnrealCarExporter.texture_is_colour = false
			out.free()
			return {"ok": false, "message": "Couldn't read %s: %s" % [model.path, kr.error]}
		if model.rotated:
			warnings.append("%s has a ROTATION in models.ini (not applied)" % model.file)
		var root: Node3D = kr.root
		var surfaces := {}   # "ROAD" / "ROAD_HIDDEN" -> [MeshInstance3D]
		var cells := {}      # Vector2i -> [MeshInstance3D]
		var meshes: Array[MeshInstance3D] = []
		_collect(root, meshes)
		for mi in meshes:
			var surf := ExternalTrackLoader.classify(mi.name)
			if surf == "":
				surf = ExternalTrackLoader.classify(str(mi.get_parent().name))
			var renderable: bool = mi.get_meta("ac_renderable", true) and _visible(mi, root)
			if surf != "":
				var key: String = UE_WORD.get(surf, "ROAD") + ("" if renderable else "_HIDDEN")
				if not surfaces.has(key):
					surfaces[key] = []
				(surfaces[key] as Array).append(mi)
			elif renderable and not physics_only:
				var p := AcCarModel._rel(mi, root).origin + mi.get_aabb().get_center()
				var c := Vector2i(floori(p.x / CELL), floori(p.z / CELL))
				if not cells.has(c):
					cells[c] = []
				(cells[c] as Array).append(mi)
		UnrealCarExporter.max_tex = 2048
		for key: String in surfaces:
			var mesh := UnrealCarExporter._merge(surfaces[key], root, model.position, Vector3.ZERO, tex_cache)
			if mesh:
				n += 1
				out.add_child(_mi("%s_%d" % [key, n], mesh))
				counts[key] = int(counts.get(key, 0)) + (surfaces[key] as Array).size()
		for c: Vector2i in cells:
			var mesh := UnrealCarExporter._merge(cells[c], root, model.position, Vector3.ZERO, tex_cache)
			if mesh:
				vis += 1
				out.add_child(_mi("VIS_%d" % vis, mesh))
		UnrealCarExporter.max_tex = 4096
		# Pit-lane pads are not "the road": Brooklyn Park's AC_PIT_0 sits on an isolated pit pad 47 m from the track.
		var spawn_road: Array = (surfaces.get("ROAD", []) + surfaces.get("ROAD_HIDDEN", [])).filter(func(m: MeshInstance3D) -> bool: return not _is_pit(m, pkg.get("surfaces", {})))
		road_tris.append_array(RoadSpawn.collect(spawn_road, root, model.position))
		wall_tris.append_array(RoadSpawn.collect(surfaces.get("WALL", []) + surfaces.get("WALL_HIDDEN", []), root, model.position))
		if foliage:
			for k in ["ROAD", "ROAD_HIDDEN", "KERB", "KERB_HIDDEN", "CONCRETE", "CONCRETE_HIDDEN"]:
				fol_road.append_array(RoadSpawn.collect(surfaces.get(k, []), root, model.position))
			for k in ["GRASS", "GRASS_HIDDEN", "DIRT", "DIRT_HIDDEN", "SAND", "SAND_HIDDEN", "GRAVEL", "GRAVEL_HIDDEN"]:
				fol_ground.append_array(RoadSpawn.collect(surfaces.get(k, []), root, model.position))
		# Spawn at the pit (the start grid if there is no pit box); the best-ranked dummy over all files wins.
		var ranks := ["AC_PIT_0", "AC_START_0", "AC_HOTLAP_START_0"]
		for r in ranks.size():
			if r < start_rank and kr.named.get(ranks[r]) is Node3D:
				start = Transform3D(Basis(), model.position) * AcCarModel._rel(kr.named[ranks[r]], root)
				start_rank = r
				break
		root.free()
	UnrealCarExporter.texture_is_colour = false
	counts["VIS"] = vis
	if start_rank == 99:
		warnings.append("no AC_PIT_0 / AC_START_0 dummy found: spawning at the origin")
	var phys := 0
	for k: String in counts:
		if k != "VIS":
			phys += int(counts[k])
	if phys == 0:
		warnings.append("no physics meshes (1ROAD, 1GRASS, ...) found: the car would have nothing to drive on")
	# The AI racing line (ai/fast_lane.ai of the layout): the car starts facing along it.
	var line: AcFastLane = null
	var lp := ""
	if pkg.get("ok", false):
		for cand in [str(pkg.layout), "layout_" + str(pkg.layout).trim_prefix("layout_")]:
			if cand != "" and FileAccess.file_exists(str(pkg.dir).path_join(cand).path_join("ai/fast_lane.ai")):
				lp = str(pkg.dir).path_join(cand).path_join("ai/fast_lane.ai")
				break
	if lp == "":
		lp = ExternalTrackLoader.find_fast_lane(str(models[0].path))
	if lp != "":
		var lr := AcFastLane.load_file(lp)
		if lr.ok and (lr.line as AcFastLane).validate().is_empty():
			line = lr.line
			var near := line.nearest(start.origin)
			if line.points[near].distance_to(start.origin) < 40.0 or start_rank == 99:
				start = line.transform_at(near, 0.0)
		else:
			warnings.append("fast_lane.ai not used: %s" % (lr.get("error", "failed validation")))
	elif start_rank != 99:
		warnings.append("no ai/fast_lane.ai: no racing line, spawn direction from the pit dummy")
	var spawn_source := "racing_line" if line != null and start_rank != 99 and line.points[line.nearest(start.origin)].distance_to(start.origin) < 40.0 else ("dummy" if start_rank != 99 else "origin")
	if line != null and start_rank == 99:
		spawn_source = "racing_line"
	if spawn_source != "racing_line" and not road_tris.is_empty():
		# No racing line: keep the start dummy only if it lies on the road. AC pit/parking dummies often do not
		# (Brooklyn Park's is 96 m off the track facing a fence); then spawn on the nearest road, facing along it.
		var have := start_rank != 99
		if not have or not RoadSpawn.on_road(road_tris, start.origin):
			var ref := start.origin
			if not have:
				var c := Vector3.ZERO
				for i in range(0, road_tris.size(), maxi(road_tris.size() / 3000, 1)):
					c += road_tris[i]
				ref = c / float(ceili(float(road_tris.size()) / float(maxi(road_tris.size() / 3000, 1))))
			var d := RoadSpawn.derive_clear(road_tris, wall_tris, ref, -start.basis.z if have else Vector3.ZERO)
			if d.ok:
				start = d.transform
				spawn_source = "road"
				warnings.append("start %s: spawn derived from the road surface (%.0f m clear ahead)" % ["dummy is off the road" if have else "dummy missing", d.run])
			else:
				warnings.append("could not derive a spawn from the road: %s" % d.error)
	out.add_child(UnrealTrackExporter._marker("START", start.origin + Vector3.UP * 0.3))
	out.add_child(UnrealTrackExporter._marker("START_AHEAD", start.origin + Vector3.UP * 0.3 - start.basis.z.normalized() * 5.0))

	var dir := out_dir.path_join(id)
	DirAccess.make_dir_recursive_absolute(dir)
	var glb := dir.path_join(id + ".glb")
	var doc := GLTFDocument.new()
	var state := GLTFState.new()
	var err := doc.append_from_scene(out, state)
	if err == OK:
		err = doc.write_to_filesystem(state, glb)
	out.free()
	if err == OK:
		err = UnrealTrackExporter.name_meshes(glb)
	if err != OK:
		return {"ok": false, "message": "glTF export failed (error %d)" % err}
	if line != null:
		line.save_json(dir.path_join("racing_line.json"))
	var foliage_counts := {}
	if foliage and fol_road.size() >= 9 and fol_ground.size() >= 9:
		var species_doc: Variant = JsonUtil.load_file("res://data/foliage/foliage_species.json")
		if species_doc is Dictionary:
			var species: Array = species_doc.species
			var placed := FoliageScatter.scatter(fol_road, wall_tris, fol_ground, species, hash(id))
			var table := []
			for sp: Dictionary in species:
				foliage_counts[sp.id] = (placed[sp.id] as Array).size()
				table.append({"id": sp.id, "kind": sp.kind, "mesh": sp.mesh, "cull_start": sp.cull_start, "cull_end": sp.cull_end})
			JsonUtil.save_file(dir.path_join("foliage_points.json"), {
				"format": "drift_lab_foliage_1", "frame": "glb", "columns": ["x", "y", "z", "yaw_deg", "scale"],
				"species": table, "instances": placed})
		else:
			warnings.append("no foliage species table: no vegetation scattered")
	elif foliage:
		warnings.append("no vegetation scattered: the track has no grass/dirt/sand ground or no road")
	JsonUtil.save_file(dir.path_join("track.json"), {
		"format": "drift_lab_unreal_track_1", "id": id, "name": track_name,
		"source": "assetto_corsa", "keep_materials": true, "meshes": counts,
		"layout": str(pkg.get("layout", "")), "models": models.map(func(m: Dictionary) -> String: return m.file),
		"surfaces": pkg.get("surfaces", {}), "racing_line": line != null, "spawn": spawn_source, "foliage": foliage_counts, "warnings": warnings,
	})
	return {"ok": phys > 0, "id": id, "counts": counts, "warnings": warnings,
		"message": "Exported %s to %s (%s)%s" % [track_name, dir, counts, "" if warnings.is_empty() else " WARNINGS: " + "; ".join(warnings)]}


## A pit-lane mesh: AC's surfaces.ini marks the KEY (IS_PITLANE), else a "PIT" in the name.
static func _is_pit(mi: MeshInstance3D, surfaces: Dictionary) -> bool:
	var up := str(mi.name).to_upper()
	var m := RegEx.create_from_string("^[0-9]+([A-Z]+)").search(up)
	if m and surfaces.has(m.get_string(1)) and surfaces[m.get_string(1)].get("pitlane", false):
		return true
	return up.contains("PIT")


static func _mi(nm: String, mesh: ArrayMesh) -> MeshInstance3D:
	var mi := MeshInstance3D.new()
	mi.name = nm
	mesh.resource_name = nm
	mi.mesh = mesh
	return mi


static func _collect(n: Node, out: Array[MeshInstance3D]) -> void:
	# AC_* objects are AC's helpers (pit boxes, start grid, timing gates...): AC never draws
	# them, but some tracks give them a little mesh - Brooklyn Park's 32 pit boxes became
	# rows of white pyramids in the pit lane.
	if str(n.name).to_upper().begins_with("AC_"):
		return
	if n is MeshInstance3D and (n as MeshInstance3D).mesh != null and (n as MeshInstance3D).skin == null:
		out.append(n)
	for c in n.get_children():
		_collect(c, out)


static func _visible(n: Node, root: Node) -> bool:
	while n != null and n != root:
		if n is Node3D and not (n as Node3D).visible:
			return false
		n = n.get_parent()
	return true
