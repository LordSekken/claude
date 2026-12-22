class_name AcTrackPackage
extends RefCounted
## Reads the layout of an Assetto Corsa track folder from the player's own install:
##   models.ini / models_<layout>.ini   which .kn5 files make the track (and where they sit)
##   data/surfaces.ini                  physics surface KEY -> friction, validity, pit lane
##   <layout folder>/data/              per-layout overrides (e.g. layout_national/data)
## Kunos tracks keep the driving surfaces (1ROAD, 1WALL, ...) in numbered side files
## (1.kn5, 2.kn5 ...) and the pit/start dummies in another (zfrpits.kn5), so the main
## <track>.kn5 alone has no road. Nothing here copies any content.

## {ok, error, dir, layout, layouts: [String], data_dir, models: [{file, path, position: Vector3 (our axes), rotated}], surfaces: {KEY: {...}}}
static func resolve(track_dir: String, layout := "") -> Dictionary:
	var dir := track_dir.replace("\\", "/").rstrip("/")
	if not DirAccess.dir_exists_absolute(dir):
		return {"ok": false, "error": "No such track folder: %s" % dir}
	var layouts := _layouts(dir)
	var models_name := ""
	var layout_id := ""
	if layout != "":
		for cand in [layout, "layout_" + layout, layout.trim_prefix("layout_")]:
			if FileAccess.file_exists(dir.path_join("models_%s.ini" % cand)):
				models_name = "models_%s.ini" % cand
				layout_id = cand
				break
		if models_name == "":
			return {"ok": false, "error": "Layout '%s' not found (have: %s)" % [layout, ", ".join(layouts)], "layouts": layouts}
	elif FileAccess.file_exists(dir.path_join("models.ini")):
		models_name = "models.ini"
	elif not layouts.is_empty():
		layout_id = layouts[0]
		models_name = "models_%s.ini" % layout_id
	var models: Array = []
	if models_name != "":
		var ini := AcIni.load_ini(dir.path_join(models_name))
		var keys := ini.keys().filter(func(k: String) -> bool: return k.begins_with("MODEL_"))
		keys.sort_custom(func(a: String, b: String) -> bool: return a.substr(6).to_int() < b.substr(6).to_int())
		for k: String in keys:
			var file := AcIni.s(ini, k, "FILE")
			if file == "" or not FileAccess.file_exists(dir.path_join(file)):
				continue
			var p := AcIni.s(ini, k, "POSITION", "0,0,0").split(",")
			var r := AcIni.s(ini, k, "ROTATION", "0,0,0").split(",")
			var rot := 0.0
			for v in r:
				rot += absf(v.to_float())
			# AC (x, y, z) -> ours (-x, y, -z), like Kn5Loader.
			var pos := Vector3(-p[0].to_float(), p[1].to_float(), -p[2].to_float()) if p.size() >= 3 else Vector3.ZERO
			models.append({"file": file, "path": dir.path_join(file), "position": pos, "rotated": rot > 0.001})
	else:
		var main := dir.path_join(dir.get_file() + ".kn5")
		if FileAccess.file_exists(main):
			models.append({"file": main.get_file(), "path": main, "position": Vector3.ZERO, "rotated": false})
	if models.is_empty():
		return {"ok": false, "error": "No .kn5 models found in %s (models file: %s)" % [dir, models_name if models_name != "" else "none"], "layouts": layouts}
	var data_dir := dir.path_join("data")
	for cand in [layout_id, "layout_" + layout_id.trim_prefix("layout_")]:
		if cand != "" and DirAccess.dir_exists_absolute(dir.path_join(cand).path_join("data")):
			data_dir = dir.path_join(cand).path_join("data")
			break
	var surf_path := data_dir.path_join("surfaces.ini")
	if not FileAccess.file_exists(surf_path):
		surf_path = dir.path_join("data/surfaces.ini")
	return {"ok": true, "dir": dir, "layout": layout_id, "layouts": layouts, "models_file": models_name,
		"data_dir": data_dir, "models": models, "surfaces": parse_surfaces(AcIni.load_ini(surf_path))}


## [SURFACE_n] sections -> {KEY: {friction, damping, valid, pitlane, wav, sin_height, sin_length}}.
## The key matches the letters after the digits of a physics mesh name (1ROAD -> ROAD).
static func parse_surfaces(ini: Dictionary) -> Dictionary:
	var out := {}
	for sec: String in ini:
		if not sec.begins_with("SURFACE_"):
			continue
		var key := AcIni.s(ini, sec, "KEY").to_upper()
		if key == "":
			continue
		out[key] = {
			"friction": AcIni.f(ini, sec, "FRICTION", 1.0), "damping": AcIni.f(ini, sec, "DAMPING", 0.0),
			"valid": AcIni.f(ini, sec, "IS_VALID_TRACK", 1.0) > 0.5, "pitlane": AcIni.f(ini, sec, "IS_PITLANE", 0.0) > 0.5,
			"wav": AcIni.s(ini, sec, "WAV"), "sin_height": AcIni.f(ini, sec, "SIN_HEIGHT", 0.0), "sin_length": AcIni.f(ini, sec, "SIN_LENGTH", 0.0),
		}
	return out


## Layout names, from models_<name>.ini files.
static func _layouts(dir: String) -> Array:
	var out := []
	for f in DirAccess.get_files_at(dir):
		if f.begins_with("models_") and f.ends_with(".ini"):
			out.append(f.trim_prefix("models_").trim_suffix(".ini"))
	out.sort()
	return out
