class_name RoadSpawn
extends RefCounted
## Picks a sane car spawn from a track's road triangles when the track has no usable start marker:
## a point on the road surface, facing along the road there. Used by the AC -> Unreal exporter when a
## track has neither a racing line nor a start dummy that lies on the road (Brooklyn Park's AC_PIT_0 is a
## parking-lot spot 96 m off the track and facing a fence).
## Triangles are a flat PackedVector3Array (3 vertices each) in our axes (Y up); only X/Z decide
## "on the road", Y is interpolated on the surface.


## Road triangles of the given meshes, in `root`'s space shifted by `offset`.
static func collect(meshes: Array, root: Node3D, offset: Vector3) -> PackedVector3Array:
	var out := PackedVector3Array()
	for mi: MeshInstance3D in meshes:
		if mi.mesh == null:
			continue
		var xf := Transform3D(Basis(), offset) * AcCarModel._rel(mi, root)
		var faces := mi.mesh.get_faces()
		for v in faces:
			out.append(xf * v)
	return out


## {dist, point}: closest point on the road (XZ distance 0 inside a triangle) to p, with the surface height.
static func closest(tris: PackedVector3Array, p: Vector3) -> Dictionary:
	var best := INF
	var best_pt := Vector3.ZERO
	var n := tris.size() / 3
	for t in n:
		var a := tris[t * 3]
		var b := tris[t * 3 + 1]
		var c := tris[t * 3 + 2]
		# Cheap reject on the triangle's XZ box.
		var dx := maxf(maxf(minf(a.x, minf(b.x, c.x)) - p.x, p.x - maxf(a.x, maxf(b.x, c.x))), 0.0)
		var dz := maxf(maxf(minf(a.z, minf(b.z, c.z)) - p.z, p.z - maxf(a.z, maxf(b.z, c.z))), 0.0)
		if dx * dx + dz * dz >= best * best:
			continue
		var q := _closest_in_triangle(a, b, c, p)
		var d := Vector2(q.x - p.x, q.z - p.z).length()
		if d < best:
			best = d
			best_pt = q
	return {"dist": best, "point": best_pt}


static func _closest_in_triangle(a: Vector3, b: Vector3, c: Vector3, p: Vector3) -> Vector3:
	var d := (b.z - c.z) * (a.x - c.x) + (c.x - b.x) * (a.z - c.z)
	if absf(d) > 1e-9:
		var l1 := ((b.z - c.z) * (p.x - c.x) + (c.x - b.x) * (p.z - c.z)) / d
		var l2 := ((c.z - a.z) * (p.x - c.x) + (a.x - c.x) * (p.z - c.z)) / d
		var l3 := 1.0 - l1 - l2
		if l1 >= 0.0 and l2 >= 0.0 and l3 >= 0.0:
			return Vector3(p.x, l1 * a.y + l2 * b.y + l3 * c.y, p.z)
	var best := a
	var bd := INF
	for e in [[a, b], [b, c], [c, a]]:
		var s: Vector3 = e[0]
		var f: Vector3 = e[1]
		var ab := Vector2(f.x - s.x, f.z - s.z)
		var len2 := ab.length_squared()
		var t := 0.0 if len2 < 1e-12 else clampf(Vector2(p.x - s.x, p.z - s.z).dot(ab) / len2, 0.0, 1.0)
		var q := s.lerp(f, t)
		var dd := Vector2(q.x - p.x, q.z - p.z).length_squared()
		if dd < bd:
			bd = dd
			best = q
	return best


## True when p is on the road (within `tol` m in the XZ plane and `max_dy` m in height of the surface).
static func on_road(tris: PackedVector3Array, p: Vector3, tol := 3.0, max_dy := 6.0) -> bool:
	var r := closest(tris, p)
	return r.dist <= tol and absf((r.point as Vector3).y - p.y) <= max_dy


## {ok, transform, from_dist, elongation, error}: a spawn on the road near `ref` (the start dummy, or the road's
## centre when there is none), -Z along the road, lifted `lift` m. `prefer` (a direction, or ZERO) picks which way
## along the road to face; with none, +X-ish (the axis' positive side) is used.
static func derive(tris: PackedVector3Array, ref: Vector3, prefer := Vector3.ZERO, lift := 0.5, reach := 25.0) -> Dictionary:
	if tris.size() < 9:
		return {"ok": false, "error": "no road triangles"}
	var near := closest(tris, ref)
	var p: Vector3 = near.point
	# The nearest road point is on the road's edge: step in to the middle of the road around it (twice).
	for _i in 2:
		var cen := _road_centre(tris, p, reach * 0.6)
		if cen.is_finite():
			p = closest(tris, cen).point
	# Road direction: principal axis (XZ) of the vertices of the triangles near p. Big triangles contribute their
	# vertices only when those are within 3 x reach, so a long road piece still gives its own direction.
	var pts := PackedVector2Array()
	var n := tris.size() / 3
	for t in n:
		var a := tris[t * 3]
		var b := tris[t * 3 + 1]
		var c := tris[t * 3 + 2]
		var cen := (a + b + c) / 3.0
		if Vector2(cen.x - p.x, cen.z - p.z).length() > reach * 4.0 and closest_tri_dist(a, b, c, p) > reach:
			continue
		for v in [a, b, c]:
			if Vector2(v.x - p.x, v.z - p.z).length() <= reach * 3.0:
				pts.append(Vector2(v.x, v.z))
	if pts.size() < 4:
		return {"ok": false, "error": "too little road around the spawn point"}
	var mean := Vector2.ZERO
	for q in pts:
		mean += q
	mean /= float(pts.size())
	var sxx := 0.0
	var sxz := 0.0
	var szz := 0.0
	for q in pts:
		var d := q - mean
		sxx += d.x * d.x
		sxz += d.x * d.y
		szz += d.y * d.y
	# Eigen decomposition of [[sxx, sxz], [sxz, szz]].
	var tr := sxx + szz
	var det := sxx * szz - sxz * sxz
	var disc := sqrt(maxf(tr * tr / 4.0 - det, 0.0))
	var l1 := tr / 2.0 + disc
	var l2 := maxf(tr / 2.0 - disc, 1e-9)
	var axis := Vector2(l1 - szz, sxz) if absf(sxz) > 1e-9 else (Vector2(1, 0) if sxx >= szz else Vector2(0, 1))
	axis = axis.normalized()
	var dir := Vector3(axis.x, 0, axis.y)
	var pref := Vector3(prefer.x, 0, prefer.z)
	if pref.length() > 0.01 and dir.dot(pref) < 0.0:
		dir = -dir
	var z := -dir
	var x := Vector3.UP.cross(z).normalized()
	var xf := Transform3D(Basis(x, Vector3.UP, z), p + Vector3.UP * lift)
	return {"ok": true, "transform": xf, "from_dist": near.dist, "elongation": sqrt(l1 / l2)}


## Area-weighted centre of the road triangles whose centre is within r (XZ) of p; NAN when none.
static func _road_centre(tris: PackedVector3Array, p: Vector3, r: float) -> Vector3:
	var sum := Vector3.ZERO
	var w := 0.0
	for t in tris.size() / 3:
		var a := tris[t * 3]
		var b := tris[t * 3 + 1]
		var c := tris[t * 3 + 2]
		var cen := (a + b + c) / 3.0
		if absf(cen.x - p.x) > r or absf(cen.z - p.z) > r or Vector2(cen.x - p.x, cen.z - p.z).length() > r:
			continue
		var area := 0.5 * absf((b.x - a.x) * (c.z - a.z) - (c.x - a.x) * (b.z - a.z))
		sum += cen * area
		w += area
	return sum / w if w > 1e-6 else Vector3(NAN, NAN, NAN)


static func closest_tri_dist(a: Vector3, b: Vector3, c: Vector3, p: Vector3) -> float:
	var q := _closest_in_triangle(a, b, c, p)
	return Vector2(q.x - p.x, q.z - p.z).length()


## Uniform grid over triangles (cell 10 m, each triangle listed in every cell its XZ box touches, grown by `margin`).
class Grid extends RefCounted:
	const CELL := 10.0
	var tris := PackedVector3Array()
	var cells := {}   # Vector2i -> Array of triangle indices

	func _init(t: PackedVector3Array, margin := 2.0) -> void:
		tris = t
		for i in t.size() / 3:
			var a := t[i * 3]
			var b := t[i * 3 + 1]
			var c := t[i * 3 + 2]
			var x0 := floori((minf(a.x, minf(b.x, c.x)) - margin) / CELL)
			var x1 := floori((maxf(a.x, maxf(b.x, c.x)) + margin) / CELL)
			var z0 := floori((minf(a.z, minf(b.z, c.z)) - margin) / CELL)
			var z1 := floori((maxf(a.z, maxf(b.z, c.z)) + margin) / CELL)
			if (x1 - x0 + 1) * (z1 - z0 + 1) > 400:   # a huge triangle: skip its cells, it would swamp the grid
				continue
			for cx in range(x0, x1 + 1):
				for cz in range(z0, z1 + 1):
					var k := Vector2i(cx, cz)
					if not cells.has(k):
						cells[k] = []
					cells[k].append(i)

	func near(p: Vector3) -> Array:
		return cells.get(Vector2i(floori(p.x / CELL), floori(p.z / CELL)), [])

	## Surface point (XZ distance <= tol, else null) of the nearest triangle around p.
	func surface_at(p: Vector3, tol: float) -> Variant:
		var best := tol
		var out: Variant = null
		for i in near(p):
			var q := RoadSpawn._closest_in_triangle(tris[i * 3], tris[i * 3 + 1], tris[i * 3 + 2], p)
			var d := Vector2(q.x - p.x, q.z - p.z).length()
			if d <= best:
				best = d
				out = q
		return out

	## True when a triangle within `tol` (XZ) of p reaches between `lo` and `hi` in height.
	func blocks(p: Vector3, tol: float, lo: float, hi: float) -> bool:
		for i in near(p):
			var a := tris[i * 3]
			var b := tris[i * 3 + 1]
			var c := tris[i * 3 + 2]
			if maxf(a.y, maxf(b.y, c.y)) < lo or minf(a.y, minf(b.y, c.y)) > hi:
				continue
			if RoadSpawn.closest_tri_dist(a, b, c, p) <= tol:
				return true
		return false


## How far a car-wide strip (three rays 1.2 m apart) starting at p heading dir stays on the road and clear of walls.
static func clear_run(road: Grid, walls: Grid, p: Vector3, dir: Vector3, max_run := 80.0, step := 1.5) -> float:
	var side := Vector3.UP.cross(dir).normalized()
	var run := 0.0
	var y := p.y
	while run < max_run:
		run += step
		var centre := p + dir * run
		for off in [-1.2, 0.0, 1.2]:
			var q: Vector3 = centre + side * off
			var s: Variant = road.surface_at(q, 0.6)
			if s == null:
				return run - step
			var sy: float = (s as Vector3).y
			if absf(sy - y) > 1.5 * step:   # a step or cliff in the surface
				return run - step
			if walls.blocks(q, 1.0, sy + 0.3, sy + 1.6):
				return run - step
			if off == 0.0:
				y = sy
	return run


## Like derive(), but chooses the road spot and heading with the longest clear run ahead (on the road, no wall),
## so a car never starts nose-first into a wall or in a dead-end pocket. Candidates are road points around the
## nearest road point to `ref`. {ok, transform, run, candidates}
static func derive_clear(road_tris: PackedVector3Array, wall_tris: PackedVector3Array, ref: Vector3, prefer := Vector3.ZERO, lift := 0.5) -> Dictionary:
	var base := derive(road_tris, ref, prefer, lift)
	if not base.ok:
		return base
	var road := Grid.new(road_tris)
	var walls := Grid.new(wall_tris)
	var p0: Vector3 = (base.transform as Transform3D).origin - Vector3.UP * lift
	# Candidate spots: the centred point plus road triangle centres within 60 m, thinned to about 40.
	var cands: Array[Vector3] = [p0]
	var n := road_tris.size() / 3
	var near_list: Array[Vector3] = []
	for t in n:
		var cen := (road_tris[t * 3] + road_tris[t * 3 + 1] + road_tris[t * 3 + 2]) / 3.0
		if Vector2(cen.x - p0.x, cen.z - p0.z).length() < 60.0:
			near_list.append(cen)
	var skip := maxi(near_list.size() / 40, 1)
	for i in range(0, near_list.size(), skip):
		cands.append(near_list[i])
	var pref := Vector3(prefer.x, 0, prefer.z)
	pref = pref.normalized() if pref.length() > 0.01 else Vector3.ZERO
	var best_score := -1.0
	var best_run := 0.0
	var best_pos := p0
	var best_dir := -(base.transform as Transform3D).basis.z
	for c in cands:
		var s: Variant = road.surface_at(c, 0.6)
		if s == null:
			continue
		var pos: Vector3 = s
		for k in 24:
			var ang := TAU * float(k) / 24.0
			var dir := Vector3(cos(ang), 0, sin(ang))
			var run := clear_run(road, walls, pos, dir)
			var score := run + (6.0 if pref != Vector3.ZERO and dir.dot(pref) > 0.7 else 0.0) - Vector2(pos.x - p0.x, pos.z - p0.z).length() * 0.05
			if score > best_score:
				best_score = score
				best_run = run
				best_pos = pos
				best_dir = dir
	var z := -best_dir
	var x := Vector3.UP.cross(z).normalized()
	return {"ok": true, "transform": Transform3D(Basis(x, Vector3.UP, z), best_pos + Vector3.UP * lift), "run": best_run,
		"candidates": cands.size(), "from_dist": base.from_dist, "elongation": base.elongation}
