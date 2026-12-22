extends SceneTree
## Exports an Assetto Corsa track for DriftGame/Unreal. Give it the track .kn5 (that one model) or the
## track folder (all models of a layout, as AC loads them - Kunos tracks need this):
##   godot --headless --path drift-sim -s tools/export_unreal_ac_track.gd -- <track.kn5 | track folder> <unreal project>/Tracks [name] [--layout=layout_gp] [--physics-only] [--no-foliage]
## Then in Unreal: py "<project>/Scripts/build_track_level.py" (or the headless build).

func _init() -> void:
	await process_frame
	var pos: Array[String] = []
	var opts := {}
	for a in OS.get_cmdline_user_args():
		if a.begins_with("--layout="):
			opts["layout"] = a.substr(9)
		elif a == "--physics-only":
			opts["physics_only"] = true
		elif a == "--no-foliage":
			opts["foliage"] = false
		else:
			pos.append(a.replace("\\", "/"))
	if pos.size() < 2:
		printerr("usage: -- <track.kn5 | track folder> <out_dir> [name] [--layout=<layout>] [--physics-only] [--no-foliage]")
		quit(2)
		return
	var r := UnrealAcTrackExporter.export_track(pos[0], pos[1], pos[2] if pos.size() > 2 else "", opts)
	print(("OK   " if r.ok else "FAIL ") + str(r.message))
	quit(0 if r.ok else 1)
