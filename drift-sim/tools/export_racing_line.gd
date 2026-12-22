extends SceneTree
## Writes racing_line.json for DriftGame from an AC (ai/fast_lane.ai) or ACC (fastlane.ai) racing line, e.g. for a
## track that was exported before the exporter wrote it (drop the file next to the track's .glb):
##   godot --headless --path drift-sim -s tools/export_racing_line.gd -- <fast_lane.ai> <unreal project>/Tracks/<id>/racing_line.json
## The points are in the same frame as the exported glb, so use the AC track the glb came from.

func _init() -> void:
	await process_frame
	var args := OS.get_cmdline_user_args()
	if args.size() < 2:
		printerr("usage: -- <fast_lane.ai> <out racing_line.json>")
		quit(2)
		return
	var r := AcFastLane.load_file(args[0].replace("\\", "/"))
	if not r.ok:
		printerr("FAIL ", r.error)
		quit(1)
		return
	var l: AcFastLane = r.line
	var ok := l.save_json(args[1].replace("\\", "/"))
	print(("OK   " if ok else "FAIL ") + "%d points, %.0f m, %s -> %s" % [l.count, l.total_length, "closed" if l.closed else "open", args[1]])
	quit(0 if ok else 1)
