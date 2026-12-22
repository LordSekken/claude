class_name AcFastLane
extends RefCounted
## Reader for the AI racing line files of Assetto Corsa (ai/fast_lane.ai, version 7) and
## Assetto Corsa Competizione (Content/Cache/<track>/fastlane.ai, version 8). Layouts were
## worked out from the owner's own install files and checked on all 121 AC and 25 ACC files:
##
##   header (16 bytes)    int32 version (7 / 8), int32 count, int32 0, int32 0
##   points               count records
##     v7 (20 bytes)        float32 x, y, z, length (cumulative, m), int32 index
##     v8 (36 bytes)        float64 x, y, z, length (cumulative, m), int32 index
##   extras header        v7: int32 count (4 bytes)   v8: int32 count + 16 zero bytes (20 bytes)
##   extras               count records
##     v7 (72 bytes, 18 x float32)
##        speed (m/s), gas, brake, lat_g, radius (m), side_left, side_right (m to the track edge),
##        camber, direction (-1/0/+1 turn side), normal xyz, length, forward xyz (0 in files), tag, grade
##     v8 (80 bytes, 20 x float32)
##        radius (m, ~9000 = straight), 4 distances to the track edges (left, right, left limit, right limit),
##        slope?, turn side (-1/+1), up xyz, cumulative length, forward xyz, 6 words of flags/0
##   after the extras     a spatial lookup grid (cells of 10 m, point-index lists): not needed here
## v8 has no per-point speed, so a speed profile is derived from the radius (see speed_profile).
## Both versions are Y up and in AC's axes; points convert like Kn5Loader: (x, y, z) -> (-x, y, -z).
## Nothing from the game is copied into the repo; tests build a small made-up file.

const HEADER := 16
const G := 9.81

var version := 0
var count := 0
var points := PackedVector3Array()    # our axes (-x, y, -z), metres
var length := PackedFloat32Array()    # cumulative distance along the line, m
var forward := PackedVector3Array()   # unit direction of travel (from the points)
var up := PackedVector3Array()        # unit up (the track's normal)
var radius := PackedFloat32Array()    # turn radius, m (large = straight)
var turn := PackedFloat32Array()      # -1 / 0 / +1 turn side as stored by the game
var side_left := PackedFloat32Array() # m from the line to the left track edge, looking along travel
var side_right := PackedFloat32Array()
var speed := PackedFloat32Array()     # target speed, m/s (recorded for v7, derived for v8)
var speed_source := ""                # "recorded" | "from_radius"
var total_length := 0.0
var closed := false
var error := ""


## {ok, line (AcFastLane), error}
static func load_file(path: String, mu := 1.1, max_speed := 90.0) -> Dictionary:
	if not FileAccess.file_exists(path):
		return {"ok": false, "error": "No such file: %s" % path}
	var bytes := FileAccess.get_file_as_bytes(path)
	return load_bytes(bytes, mu, max_speed)


static func load_bytes(bytes: PackedByteArray, mu := 1.1, max_speed := 90.0) -> Dictionary:
	var l := AcFastLane.new()
	if not l._parse(bytes):
		return {"ok": false, "error": l.error}
	l._derive(mu, max_speed)
	return {"ok": true, "line": l}


func _parse(b: PackedByteArray) -> bool:
	if b.size() < HEADER + 4:
		error = "File too short"
		return false
	version = b.decode_s32(0)
	count = b.decode_s32(4)
	if version != 7 and version != 8:
		error = "Unsupported fast lane version %d (known: 7 = AC, 8 = ACC)" % version
		return false
	if count < 4 or count > 200000:
		error = "Implausible point count %d" % count
		return false
	var pt := 20 if version == 7 else 36
	var ex := 72 if version == 7 else 80
	var ex_head := 4 if version == 7 else 20
	var ex_off := HEADER + count * pt
	if b.size() < ex_off + ex_head + count * ex:
		error = "File truncated: %d bytes, need %d" % [b.size(), ex_off + ex_head + count * ex]
		return false
	if b.decode_s32(ex_off) != count:
		error = "Extras count %d does not match the point count %d" % [b.decode_s32(ex_off), count]
		return false
	points.resize(count)
	length.resize(count)
	up.resize(count)
	radius.resize(count)
	turn.resize(count)
	side_left.resize(count)
	side_right.resize(count)
	var rec_speed := PackedFloat32Array()
	rec_speed.resize(count)
	for i in count:
		var o := HEADER + i * pt
		var x: float
		var y: float
		var z: float
		var len: float
		if version == 7:
			x = b.decode_float(o)
			y = b.decode_float(o + 4)
			z = b.decode_float(o + 8)
			len = b.decode_float(o + 12)
		else:
			x = b.decode_double(o)
			y = b.decode_double(o + 8)
			z = b.decode_double(o + 16)
			len = b.decode_double(o + 24)
		points[i] = Vector3(-x, y, -z)
		length[i] = len
		var e := ex_off + ex_head + i * ex
		if version == 7:
			rec_speed[i] = b.decode_float(e)
			radius[i] = b.decode_float(e + 16)
			side_left[i] = b.decode_float(e + 20)
			side_right[i] = b.decode_float(e + 24)
			turn[i] = b.decode_float(e + 32)
			up[i] = _ac_dir(b.decode_float(e + 36), b.decode_float(e + 40), b.decode_float(e + 44))
		else:
			radius[i] = b.decode_float(e)
			side_left[i] = b.decode_float(e + 4)
			side_right[i] = b.decode_float(e + 8)
			turn[i] = b.decode_float(e + 24)
			up[i] = _ac_dir(b.decode_float(e + 28), b.decode_float(e + 32), b.decode_float(e + 36))
	speed = rec_speed
	speed_source = "recorded" if version == 7 else ""
	return true


## Our axes from AC's: the x and z mirror, like Kn5Loader.
static func _ac_dir(x: float, y: float, z: float) -> Vector3:
	var v := Vector3(-x, y, -z)
	return v.normalized() if v.length() > 0.01 else Vector3.UP


func _derive(mu: float, max_speed: float) -> void:
	if length[count - 1] < float(count):   # some mod files leave the cumulative length at 0: measure it
		var run := 0.0
		for i in count:
			if i > 0:
				run += points[i].distance_to(points[i - 1])
			length[i] = run
	total_length = length[count - 1]
	var spacing := total_length / float(count - 1)
	closed = points[0].distance_to(points[count - 1]) < spacing * 2.5
	forward.resize(count)
	for i in count:
		var a: Vector3
		var c: Vector3
		if closed:
			a = points[(i - 1 + count) % count]
			c = points[(i + 1) % count]
		else:
			a = points[maxi(i - 1, 0)]
			c = points[mini(i + 1, count - 1)]
		var d := c - a
		forward[i] = d.normalized() if d.length() > 1e-6 else Vector3.FORWARD
	if version == 8 or speed_source != "recorded":
		speed = speed_profile(mu, max_speed)
		speed_source = "from_radius"


## Cornering-limited speed per point, m/s: sqrt(mu g r) capped at max_speed, then limited so the car can
## brake for slow corners (decel) and accelerate out of them (accel). A simple profile for AI/ghost use.
func speed_profile(mu := 1.1, max_speed := 90.0, accel := 4.0, decel := 9.0) -> PackedFloat32Array:
	var v := PackedFloat32Array()
	v.resize(count)
	for i in count:
		v[i] = minf(max_speed, sqrt(mu * G * maxf(absf(radius[i]), 1.0)))
	var step := total_length / float(count - 1)
	for _pass in 2:   # twice round so a closed lap settles at the start/finish
		for i in range(count - 1, -1, -1):
			var nxt: float = v[(i + 1) % count] if closed or i < count - 1 else v[i]
			v[i] = minf(v[i], sqrt(nxt * nxt + 2.0 * decel * step))
		for i in count:
			var prv: float = v[(i - 1 + count) % count] if closed or i > 0 else v[i]
			v[i] = minf(v[i], sqrt(prv * prv + 2.0 * accel * step))
	return v


## Index of the line point closest to p (ignores height unless the track has bridges: uses 3D distance).
func nearest(p: Vector3) -> int:
	var best := 0
	var bd := INF
	for i in count:
		var d := points[i].distance_squared_to(p)
		if d < bd:
			bd = d
			best = i
	return best


## Car transform at line point i: -Z along the direction of travel, lifted `lift` m. Wraps when closed.
func transform_at(i: int, lift := 0.8) -> Transform3D:
	i = posmod(i, count) if closed else clampi(i, 0, count - 1)
	var z := -forward[i]
	var y := up[i]
	var x := y.cross(z).normalized()
	y = z.cross(x).normalized()
	return Transform3D(Basis(x, y, z), points[i] + Vector3.UP * lift)


## Target speed (m/s) at the line point nearest to p.
func speed_at(p: Vector3) -> float:
	return speed[nearest(p)]


## Point `ahead` metres further along the line from index i (for steering targets and ghosts).
func index_ahead(i: int, ahead: float) -> int:
	var step := total_length / float(count - 1)
	var n := int(round(ahead / step))
	return posmod(i + n, count) if closed else clampi(i + n, 0, count - 1)


## Problems with the data, empty when it looks like a sane racing line. A line that does not close
## (point-to-point track) is fine: see `closed`.
func validate() -> Array:
	var out := []
	var step := total_length / float(count - 1)
	var bad := 0
	for i in range(1, count):
		var d := points[i].distance_to(points[i - 1])
		if d < step * 0.5 or d > step * 1.6:
			bad += 1
	if bad > count / 50:
		out.append("%d of %d steps are not close to the %.1f m spacing" % [bad, count, step])
	return out


## Compact form for track.json / the Unreal side: [x, y, z, speed] rows in our axes, every `stride`-th point.
func to_rows(stride := 1) -> Array:
	var out := []
	for i in range(0, count, stride):
		out.append([snappedf(points[i].x, 0.01), snappedf(points[i].y, 0.01), snappedf(points[i].z, 0.01), snappedf(speed[i], 0.1)])
	return out


## Writes the racing_line.json DriftGame reads (Tracks/<map>/racing_line.json): rows [x, y, z, speed m/s] in the
## exported glTF frame (the same frame as the track's .glb), every `stride`-th point.
func save_json(path: String, stride := 2) -> bool:
	return JsonUtil.save_file(path, {
		"format": "drift_lab_racing_line_1", "closed": closed, "length": total_length, "speed_source": speed_source,
		"columns": ["x", "y", "z", "speed_ms"], "points": to_rows(stride)})
