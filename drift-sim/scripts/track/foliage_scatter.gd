class_name FoliageScatter
extends RefCounted
## Roadside vegetation for an exported track: where trees, bushes and grass go, from the track's own road and wall
## geometry. Pure data out (positions per species), so DriftGame only has to instance them. Steps:
##   1. rasterise the road (+ kerbs) and the walls into a 2 m grid over the track's footprint,
##   2. distance transform -> metres to the nearest road / wall for every cell,
##   3. per species, scatter candidate points over the ground triangles (grass, dirt, sand, gravel) with the
##      species' density profile: none closer than min_road_dist, rising to `density` at peak_dist, thinning
##      beyond with `falloff` metres; never on steep ground or next to a wall; min_spacing between trees/bushes.
## Triangles are flat PackedVector3Array (3 per triangle), in the exporter's frame (Y up). Seeded: same input,
## same output.

const CELL := 2.0
const MAX_CELLS := 2_500_000
const WALL_CLEAR := 2.0           # m kept free beside a wall
const MAX_SLOPE_NORMAL_Y := 0.75  # ground steeper than ~41 degrees gets nothing


## species: Array of species dictionaries (data/foliage/foliage_species.json). -> {species_id: Array[[x, y, z, yaw_deg, scale]]}
static func scatter(road: PackedVector3Array, walls: PackedVector3Array, ground: PackedVector3Array, species: Array, seed_value := 1234) -> Dictionary:
	var out := {}
	if road.size() < 3 or ground.size() < 3:
		return out
	var reach := 0.0
	for sp: Dictionary in species:
		reach = maxf(reach, float(sp.peak_dist) + 3.0 * float(sp.falloff))
	var field := DistanceField.new(road, walls, reach)
	var rng := RandomNumberGenerator.new()
	rng.seed = seed_value
	var areas := PackedFloat32Array()
	var total_area := 0.0
	for t in ground.size() / 3:
		var a := ground[t * 3]
		var b := ground[t * 3 + 1]
		var c := ground[t * 3 + 2]
		var n := (b - a).cross(c - a)
		var ar := 0.5 * n.length()
		areas.append(ar if (ar > 1e-6 and absf(n.normalized().y) >= MAX_SLOPE_NORMAL_Y) else 0.0)
		total_area += areas[t]
	for sp: Dictionary in species:
		out[str(sp.id)] = _species(sp, ground, areas, field, rng)
	return out


static func _species(sp: Dictionary, ground: PackedVector3Array, areas: PackedFloat32Array, field: DistanceField, rng: RandomNumberGenerator) -> Array:
	var min_d := float(sp.min_road_dist)
	var peak := float(sp.peak_dist)
	var falloff := maxf(float(sp.falloff), 1.0)
	var dens := float(sp.density) / 100.0   # per m2 at the peak
	var spacing := float(sp.get("min_spacing", 0.0))
	var smin: float = sp.scale[0]
	var smax: float = sp.scale[1]
	var cap := int(sp.get("max_count", 100000))
	var cand: Array = []
	var taken := {}   # spacing hash: Vector2i -> true
	for t in ground.size() / 3:
		var area := areas[t]
		if area <= 0.0:
			continue
		var a := ground[t * 3]
		var b := ground[t * 3 + 1]
		var c := ground[t * 3 + 2]
		var expected := area * dens
		var n := int(expected)
		if rng.randf() < expected - float(n):
			n += 1
		for _i in n:
			var u := rng.randf()
			var v := rng.randf()
			if u + v > 1.0:
				u = 1.0 - u
				v = 1.0 - v
			var p := a + (b - a) * u + (c - a) * v
			var dr := field.road_distance(p.x, p.z)
			if dr < min_d or field.wall_distance(p.x, p.z) < WALL_CLEAR:
				continue
			# Rises from 0 at min_d to 1 at peak, then thins.
			var w := 1.0
			if dr < peak:
				w = (dr - min_d) / maxf(peak - min_d, 0.01)
			else:
				w = exp(-(dr - peak) / falloff)
			if rng.randf() > w:
				continue
			if spacing > 0.0:
				var key := Vector2i(floori(p.x / spacing), floori(p.z / spacing))
				var clash := false
				for dx in range(-1, 2):
					for dz in range(-1, 2):
						var k := Vector2i(key.x + dx, key.y + dz)
						if taken.has(k) and (taken[k] as Vector3).distance_to(p) < spacing:
							clash = true
				if clash:
					continue
				taken[key] = p
			cand.append([snappedf(p.x, 0.01), snappedf(p.y, 0.01), snappedf(p.z, 0.01), snappedf(rng.randf() * 360.0, 0.1), snappedf(rng.randf_range(smin, smax), 0.01)])
	if cand.size() > cap:   # thin evenly, keeping the spatial pattern
		var keep: Array = []
		var step := float(cand.size()) / float(cap)
		for i in cap:
			keep.append(cand[int(float(i) * step)])
		cand = keep
	return cand


## Metres to the nearest road / wall for each cell of a grid over the track.
class DistanceField extends RefCounted:
	var x0 := 0.0
	var z0 := 0.0
	var cell := 2.0
	var w := 0
	var h := 0
	var road := PackedFloat32Array()
	var wall := PackedFloat32Array()

	func _init(road_tris: PackedVector3Array, wall_tris: PackedVector3Array, reach: float) -> void:
		var mn := Vector2(INF, INF)
		var mx := Vector2(-INF, -INF)
		for v in road_tris:
			mn = Vector2(minf(mn.x, v.x), minf(mn.y, v.z))
			mx = Vector2(maxf(mx.x, v.x), maxf(mx.y, v.z))
		mn -= Vector2(reach, reach)
		mx += Vector2(reach, reach)
		cell = FoliageScatter.CELL
		while ((mx.x - mn.x) / cell) * ((mx.y - mn.y) / cell) > FoliageScatter.MAX_CELLS:
			cell *= 1.5
		x0 = mn.x
		z0 = mn.y
		w = int(ceil((mx.x - mn.x) / cell)) + 1
		h = int(ceil((mx.y - mn.y) / cell)) + 1
		road = _raster(road_tris, 0.0)
		wall = _raster(wall_tris, 1.0)
		_chamfer(road)
		_chamfer(wall)

	## 0 inside a triangle's footprint (grown by `grow` m), a large number elsewhere.
	func _raster(tris: PackedVector3Array, grow: float) -> PackedFloat32Array:
		var f := PackedFloat32Array()
		f.resize(w * h)
		f.fill(1e9)
		for t in tris.size() / 3:
			var a := tris[t * 3]
			var b := tris[t * 3 + 1]
			var c := tris[t * 3 + 2]
			var i0 := maxi(int(floor((minf(a.x, minf(b.x, c.x)) - grow - x0) / cell)), 0)
			var i1 := mini(int(floor((maxf(a.x, maxf(b.x, c.x)) + grow - x0) / cell)), w - 1)
			var j0 := maxi(int(floor((minf(a.z, minf(b.z, c.z)) - grow - z0) / cell)), 0)
			var j1 := mini(int(floor((maxf(a.z, maxf(b.z, c.z)) + grow - z0) / cell)), h - 1)
			for j in range(j0, j1 + 1):
				for i in range(i0, i1 + 1):
					var p := Vector3(x0 + (float(i) + 0.5) * cell, 0, z0 + (float(j) + 0.5) * cell)
					if grow <= 0.0:
						if _inside(a, b, c, p):
							f[j * w + i] = 0.0
					elif RoadSpawn.closest_tri_dist(a, b, c, p) <= grow:
						f[j * w + i] = 0.0
		return f

	static func _inside(a: Vector3, b: Vector3, c: Vector3, p: Vector3) -> bool:
		var d := (b.z - c.z) * (a.x - c.x) + (c.x - b.x) * (a.z - c.z)
		if absf(d) < 1e-9:
			return false
		var l1 := ((b.z - c.z) * (p.x - c.x) + (c.x - b.x) * (p.z - c.z)) / d
		var l2 := ((c.z - a.z) * (p.x - c.x) + (a.x - c.x) * (p.z - c.z)) / d
		return l1 >= 0.0 and l2 >= 0.0 and (1.0 - l1 - l2) >= 0.0

	## Two-pass 3-4 chamfer distance transform, in metres.
	func _chamfer(f: PackedFloat32Array) -> void:
		var d1 := cell
		var d2 := cell * 1.4142
		for j in h:
			for i in w:
				var k := j * w + i
				var v := f[k]
				if i > 0:
					v = minf(v, f[k - 1] + d1)
				if j > 0:
					v = minf(v, f[k - w] + d1)
					if i > 0:
						v = minf(v, f[k - w - 1] + d2)
					if i < w - 1:
						v = minf(v, f[k - w + 1] + d2)
				f[k] = v
		for j in range(h - 1, -1, -1):
			for i in range(w - 1, -1, -1):
				var k := j * w + i
				var v := f[k]
				if i < w - 1:
					v = minf(v, f[k + 1] + d1)
				if j < h - 1:
					v = minf(v, f[k + w] + d1)
					if i < w - 1:
						v = minf(v, f[k + w + 1] + d2)
					if i > 0:
						v = minf(v, f[k + w - 1] + d2)
				f[k] = v

	func _at(f: PackedFloat32Array, x: float, z: float) -> float:
		var i := int(floor((x - x0) / cell))
		var j := int(floor((z - z0) / cell))
		if i < 0 or j < 0 or i >= w or j >= h:
			return 1e9
		return f[j * w + i]

	func road_distance(x: float, z: float) -> float:
		return _at(road, x, z)

	func wall_distance(x: float, z: float) -> float:
		return _at(wall, x, z)
