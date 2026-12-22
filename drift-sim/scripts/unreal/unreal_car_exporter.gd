class_name UnrealCarExporter
extends RefCounted
## Exports an Assetto Corsa car (the player's own install/download) for DriftGame:
##   <project>/Cars/<id>/<id>.glb   BODY, WHEEL_LF/RF/LR/RR, SUSP_* (steer, don't
##                                  spin), STEER (steering wheel), in DriftCore's
##                                  body frame: origin at axle height midway
##                                  between the axles, -Z forward, metres
##   <project>/Content/DriftData/Cars/ac_<id>.json
##                                  DriftCore spec: a Drift Lab base build (or the
##                                  car's own physics once unpacked) with the
##                                  wheelbase/track/wheel sizes/eye measured from
##                                  the model, plus a "model" block for the pawn.
## Unreal's Scripts/build_car.py imports the glb. Nothing here is meant for git:
## the meshes and textures are the car author's.

const WHEELS := AcCarModel.WHEELS  # LF, RF, LR, RR = DriftCore wheel order
static var max_tex := 4096   # tracks export smaller (many more textures)
static var max_normal_tex := 1024
## Tracks: in AC the texture IS the surface colour - ksDiffuse (the loader's albedo_color) only scales the
## sunlight in AC's shaders, and exported as a glTF base colour it made every surface ~3 % as bright.
static var texture_is_colour := false


static func export_car(car_dir: String, project_dir: String, skin := "", base_build := "miata_na_bp_turbo") -> Dictionary:
	var model := AcCarModel.load_for({"path": car_dir, "skin": skin})
	if model.is_empty():
		return {"ok": false, "message": "Couldn't load the car model in %s (needs a .kn5 with WHEEL_LF/RF/LR/RR)." % car_dir}
	var id := JsonUtil.slugify(car_dir.trim_suffix("/").trim_suffix("\\").get_file())
	# AC physics is either loose in data/ or encrypted in data.acd. Skip encrypted cars
	# instead of exporting them with a stand-in base build.
	if not FileAccess.file_exists(car_dir.path_join("data/engine.ini")) and (FileAccess.file_exists(car_dir.path_join("data.acd")) or FileAccess.file_exists(car_dir.path_join("data/data.acd"))):
		return {"ok": false, "message": "Skipped %s: AC car data is encrypted (data.acd only). Unpack the car data first (Content Manager: select the car > 'Unpack data'), then import again." % id}
	var root: Node3D = model.root
	var named: Dictionary = model.named
	var offset: Vector3 = model.geo.offset

	# Which group each visible mesh belongs to.
	var groups := {"BODY": []}
	var owners := {}  # node instance id -> group
	for w: String in WHEELS:
		groups["WHEEL_" + w] = []
		groups["SUSP_" + w] = []
		for key in ["WHEEL_" + w, "SUSP_" + w]:
			if named.get(key) is Node3D:
				owners[(named[key] as Node).get_instance_id()] = key
	groups["STEER"] = []
	if named.get("STEER_HR") is Node3D:
		owners[(named.STEER_HR as Node).get_instance_id()] = "STEER"
	_gather(root, root, "BODY", owners, groups)

	# Pivots, in the body frame.
	var pivots := {"BODY": Vector3.ZERO}
	for w: String in WHEELS:
		var c: Vector3 = (model.centres[w] as Vector3) + offset
		pivots["WHEEL_" + w] = c
		pivots["SUSP_" + w] = c
	var steer_axis := Vector3(0, 0, 1)
	if named.get("STEER_HR") is Node3D:
		var st := AcCarModel._rel(named.STEER_HR, root)
		pivots["STEER"] = st.origin + offset
		steer_axis = st.basis.z.normalized()

	# Wheels: AC's wheel meshes sit tilted by the car's static camber (BDC Miata front 4.6 deg, rear 0.8), but the game
	# spins a wheel about the body X axis, so a tilted mesh wobbles as it turns. Turn each wheel's mesh (and its hub
	# carrier SUSP_*, so they stay together) so the axle lies exactly along X; the game adds the camber back at run time.
	var untilt := {}
	var camber_deg := {}
	for w: String in WHEELS:
		var t := axle_untilt(groups["WHEEL_" + w], root)
		untilt["WHEEL_" + w] = t.basis
		untilt["SUSP_" + w] = t.basis
		camber_deg[w] = snappedf(t.camber_deg * (1.0 if w.begins_with("L") else -1.0), 0.01)   # + = top out on either side

	var out := Node3D.new()
	out.name = id
	var tex_cache := {}
	var counts := {}
	var body_mesh: ArrayMesh = null
	for g: String in groups:
		var mesh := _merge(groups[g], root, offset, pivots.get(g, Vector3.ZERO), tex_cache, untilt.get(g, Basis()))
		if mesh == null:
			continue
		var mi := MeshInstance3D.new()
		mi.name = g
		mesh.resource_name = g
		mi.mesh = mesh
		out.add_child(mi)
		counts[g] = (groups[g] as Array).size()
		if g == "BODY":
			body_mesh = mesh
	var hood_cam := _hood_cam(body_mesh, pivots.get("STEER", Vector3(0, 0.3, 0)))
	root.free()
	if not counts.has("BODY") or not counts.has("WHEEL_LF"):
		out.free()
		return {"ok": false, "message": "The model has no visible body or wheel meshes."}

	var dir := project_dir.path_join("Cars").path_join(id)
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

	# Physics: the base build, resized to the model.
	var spec_r := _spec(car_dir, base_build, model)
	if not spec_r.ok:
		return spec_r
	var spec: Dictionary = spec_r.spec
	var steer_ratio := 8.0
	if FileAccess.file_exists(car_dir.path_join("data/car.ini")):
		var ratio := absf(AcIni.f(AcIni.load_ini(car_dir.path_join("data/car.ini")), "CONTROLS", "STEER_RATIO", 0.0))
		if ratio > 1.0:
			steer_ratio = ratio
	spec["model"] = {
		"steer_ratio": steer_ratio,
		"id": id,
		"skin": str(model.skin),
		"steer_pivot": _arr(pivots.get("STEER", Vector3.ZERO)),
		"steer_axis": _arr(steer_axis),
		"has_steer": pivots.has("STEER"),
		# Where the model draws its wheels (its pivots). AC's physics TRACK can be wider than the body (BDC kit:
		# 1.625 / 1.535 against a model of 1.49 / 1.40), so the game draws the wheels here, not at the physics track.
		"visual_track_f": snappedf(model.geo.track_f, 0.0001),
		"visual_track_r": snappedf(model.geo.track_r, 0.0001),
		"wheel_rest_camber_deg": camber_deg,
		"hood_cam": _arr(hood_cam),
		"parts": counts.keys(),
	}
	var spec_id := "ac_" + id
	var cars_dir := project_dir.path_join("Content/DriftData/Cars")
	DirAccess.make_dir_recursive_absolute(cars_dir)
	var f := FileAccess.open(cars_dir.path_join(spec_id + ".json"), FileAccess.WRITE)
	f.store_string(CarBuilder.spec_json(spec, spec_id))
	f.close()
	return {"ok": true, "id": id, "spec_id": spec_id, "glb": glb, "parts": counts, "physics": spec_r.physics,
		"message": "Exported %s (%s) - in Unreal run Scripts/build_car.py." % [id, ", ".join(counts.keys())]}


## Hood camera: on the centreline just ahead of the windshield (~0.7 m in
## front of the steering wheel), 10 cm above the highest body point there.
static func _hood_cam(body: ArrayMesh, steer: Vector3) -> Vector3:
	var z := steer.z - 0.7
	var top := -INF
	if body:
		for si in body.get_surface_count():
			for v: Vector3 in body.surface_get_arrays(si)[Mesh.ARRAY_VERTEX]:
				if absf(v.x) < 0.3 and absf(v.z - z) < 0.1 and v.y > top:
					top = v.y
	if top == -INF:
		top = steer.y + 0.15
	return Vector3(0, top + 0.1, z)


static func _gather(n: Node, root: Node3D, group: String, owners: Dictionary, groups: Dictionary) -> void:
	if n is Node3D and not (n as Node3D).visible:
		return
	var g := str(owners.get(n.get_instance_id(), group))
	if n is MeshInstance3D and (n as MeshInstance3D).mesh != null and (n as MeshInstance3D).skin == null:
		(groups[g] as Array).append(n)
	for c in n.get_children():
		_gather(c, root, g, owners, groups)


## The rotation that puts a wheel's axle exactly along the body X axis. The axle is the direction the wheel's
## vertices spread least along (a wheel is a disc: ~0.25 m wide, ~0.56 m across), found as the smallest-spread
## eigenvector of the vertices' covariance. -> {basis, camber_deg} (camber + = top out, from the body-frame tilt about Z).
static func axle_untilt(nodes: Array, root: Node3D) -> Dictionary:
	var pts := PackedVector3Array()
	for mi: MeshInstance3D in nodes:
		var xf := AcCarModel._rel(mi, root)
		for v in mi.mesh.get_faces():
			pts.append(xf * v)
	if pts.size() < 12:
		return {"basis": Basis(), "camber_deg": 0.0}
	var mean := Vector3.ZERO
	for p in pts:
		mean += p
	mean /= float(pts.size())
	var c := [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]   # xx, xy, xz, yy, yz, zz
	for p in pts:
		var d := p - mean
		c[0] += d.x * d.x
		c[1] += d.x * d.y
		c[2] += d.x * d.z
		c[3] += d.y * d.y
		c[4] += d.y * d.z
		c[5] += d.z * d.z
	var tr: float = c[0] + c[3] + c[5]
	# Power iteration on (tr I - C): its biggest eigenvector is C's smallest.
	var a := Vector3.RIGHT
	for _i in 60:
		var n := Vector3(tr * a.x - (c[0] * a.x + c[1] * a.y + c[2] * a.z), tr * a.y - (c[1] * a.x + c[3] * a.y + c[4] * a.z), tr * a.z - (c[2] * a.x + c[4] * a.y + c[5] * a.z))
		a = n.normalized()
	if a.x < 0.0:
		a = -a
	if a.dot(Vector3.RIGHT) < 0.9:   # not a disc we understand: leave it alone
		return {"basis": Basis(), "camber_deg": 0.0}
	var q := Quaternion(a, Vector3.RIGHT)
	var tilt_z := rad_to_deg(atan2(a.y, a.x))   # + = the axle's outer end is up (local +X side)
	return {"basis": Basis(q), "camber_deg": tilt_z}


## Merges a group's meshes into one mesh, one surface per material, with
## vertices in the body frame minus the group's pivot.
static func _merge(nodes: Array, root: Node3D, offset: Vector3, pivot: Vector3, tex_cache: Dictionary, untilt := Basis()) -> ArrayMesh:
	if nodes.is_empty():
		return null
	var by_mat := {}  # material -> SurfaceTool
	var order: Array = []
	for mi: MeshInstance3D in nodes:
		var xf := Transform3D(untilt, Vector3.ZERO) * Transform3D(Basis(), offset - pivot) * AcCarModel._rel(mi, root)
		for s in mi.mesh.get_surface_count():
			if mi.mesh.surface_get_primitive_type(s) != Mesh.PRIMITIVE_TRIANGLES:
				continue
			var mat: Material = mi.material_override if mi.material_override else mi.mesh.surface_get_material(s)
			if not by_mat.has(mat):
				var st := SurfaceTool.new()
				st.begin(Mesh.PRIMITIVE_TRIANGLES)
				by_mat[mat] = st
				order.append(mat)
			(by_mat[mat] as SurfaceTool).append_from(mi.mesh, s, xf)
	var mesh := ArrayMesh.new()
	for mat: Material in order:
		var st: SurfaceTool = by_mat[mat]
		st.set_material(_gltf_material(mat, tex_cache))
		st.commit(mesh)
	return mesh if mesh.get_surface_count() > 0 else null


## glTF-friendly copy: plain StandardMaterial3D, uncompressed textures.
static func _gltf_material(mat: Material, tex_cache: Dictionary) -> Material:
	var m := StandardMaterial3D.new()
	if mat is ShaderMaterial:  # AC multimap (paint/decals over a detail map)
		m.albedo_texture = _plain(mat.get_shader_parameter("tx_diffuse"), tex_cache)
		m.roughness = float(mat.get_shader_parameter("rough"))
	elif mat is StandardMaterial3D:
		var s := mat as StandardMaterial3D
		m.albedo_color = s.albedo_color
		m.albedo_texture = _plain(s.albedo_texture, tex_cache)
		m.roughness = s.roughness
		m.metallic = 0.0
		m.transparency = s.transparency
		m.alpha_scissor_threshold = s.alpha_scissor_threshold
		m.cull_mode = s.cull_mode
		m.emission_enabled = s.emission_enabled
		m.emission = s.emission
		# AC often enables alpha test through the shader (ksTree, ksGrass, *AT)
		# rather than the material flag: a "solid" material whose texture is
		# largely see-through is a cut-out (fences, foliage), not a white quad.
		if m.transparency == BaseMaterial3D.TRANSPARENCY_DISABLED and m.albedo_texture and float(tex_cache.get("clear_%d" % m.albedo_texture.get_instance_id(), 0.0)) > 0.05:
			m.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA_SCISSOR
			m.alpha_scissor_threshold = 0.5
			m.cull_mode = BaseMaterial3D.CULL_DISABLED
	if texture_is_colour and m.albedo_texture:
		m.albedo_color = Color(1, 1, 1, m.albedo_color.a)
	if mat and mat.has_meta("ac_normal"):
		var nt := _normal_plain(mat.get_meta("ac_normal"), tex_cache)
		if nt:
			m.normal_enabled = true
			m.normal_texture = nt
	m.resource_name = mat.resource_name if mat else ""
	return m


## AC normal map -> standard glTF one (tangent space, OpenGL: +Y up). AC ships plain RGB ones and DXT5nm
## ones (X in alpha, Y in green, red/blue filler); the layout is detected from the pixels. AC is a DirectX
## renderer, so green is flipped for glTF.
static func _normal_plain(tex: Variant, cache: Dictionary) -> Texture2D:
	if not (tex is Texture2D):
		return null
	var key := "n_%d" % (tex as Texture2D).get_instance_id()
	if cache.has(key):
		return cache[key]
	var img := (tex as Texture2D).get_image()
	var out: Texture2D = null
	if img:
		img = img.duplicate()
		if img.is_compressed():
			img.decompress()
		img.clear_mipmaps()
		img.convert(Image.FORMAT_RGBA8)
		if img.get_width() > max_normal_tex or img.get_height() > max_normal_tex:
			var k := float(max_normal_tex) / maxf(img.get_width(), img.get_height())
			img.resize(maxi(1, int(img.get_width() * k)), maxi(1, int(img.get_height() * k)), Image.INTERPOLATE_LANCZOS)
		var data := img.get_data()
		var n := data.size() / 4
		# DXT5nm: red barely varies (filler) while alpha carries X.
		var step := maxi(1, n / 4096)
		var r_min := 255
		var r_max := 0
		var a_min := 255
		var a_max := 0
		for i in range(0, n, step):
			r_min = mini(r_min, data[i * 4])
			r_max = maxi(r_max, data[i * 4])
			a_min = mini(a_min, data[i * 4 + 3])
			a_max = maxi(a_max, data[i * 4 + 3])
		var swizzled := (r_max - r_min) < 24 and (a_max - a_min) > 48
		for i in n:
			var o := i * 4
			var x := (float(data[o + 3]) if swizzled else float(data[o])) / 127.5 - 1.0
			var y := -(float(data[o + 1]) / 127.5 - 1.0)
			var z := sqrt(maxf(0.0, 1.0 - x * x - y * y))
			data[o] = clampi(int((x * 0.5 + 0.5) * 255.0 + 0.5), 0, 255)
			data[o + 1] = clampi(int((y * 0.5 + 0.5) * 255.0 + 0.5), 0, 255)
			data[o + 2] = clampi(int((z * 0.5 + 0.5) * 255.0 + 0.5), 0, 255)
			data[o + 3] = 255
		out = ImageTexture.create_from_image(Image.create_from_data(img.get_width(), img.get_height(), false, Image.FORMAT_RGBA8, data))
	cache[key] = out
	return out


static func _plain(tex: Variant, cache: Dictionary) -> Texture2D:
	if not (tex is Texture2D):
		return null
	var key := (tex as Texture2D).get_instance_id()
	if cache.has(key):
		return cache[key]
	var img := (tex as Texture2D).get_image()
	var out: Texture2D = null
	if img:
		img = img.duplicate()
		if img.is_compressed():
			img.decompress()
		img.clear_mipmaps()
		if img.get_width() > max_tex or img.get_height() > max_tex:
			var k := float(max_tex) / maxf(img.get_width(), img.get_height())
			img.resize(int(img.get_width() * k), int(img.get_height() * k), Image.INTERPOLATE_LANCZOS)
		out = ImageTexture.create_from_image(img)
		# Share of clearly transparent pixels (sampled), for cut-out detection.
		var clear := 0
		var total := 0
		if img.detect_alpha() != Image.ALPHA_NONE:
			var step := maxi(1, img.get_width() / 64)
			for y in range(0, img.get_height(), step):
				for x in range(0, img.get_width(), step):
					total += 1
					if img.get_pixel(x, y).a < 0.5:
						clear += 1
		cache["clear_%d" % out.get_instance_id()] = float(clear) / maxf(total, 1.0)
	cache[key] = out
	return out


## The car's physics: its own unpacked data/*.ini when present, else a Drift
## Lab build. Either way resized to the model's wheels.
static func _spec(car_dir: String, base_build: String, model: Dictionary) -> Dictionary:
	if not FileAccess.file_exists(car_dir.path_join("data/engine.ini")) and (FileAccess.file_exists(car_dir.path_join("data.acd")) or FileAccess.file_exists(car_dir.path_join("data/data.acd"))):
		return {"ok": false, "message": "Skipped %s: AC car data is encrypted (data.acd only). Unpack the car data first (Content Manager: select the car > 'Unpack data'), then import again." % car_dir.trim_suffix("/").trim_suffix("\\").get_file()}
	var lib := PartsLibrary.new()
	lib.reload()
	var build: Dictionary = {}
	var physics := ""
	if FileAccess.file_exists(car_dir.path_join("data/car.ini")):
		var imp := AcCarImporter.import_folder(car_dir)
		if imp.ok:
			# The importer registers its parts in the user library.
			lib.reload()
			build = imp.build
			physics = "AC data (unpacked)"
	if build.is_empty():
		var path := "res://data/cars/%s.json" % base_build
		var b: Variant = JsonUtil.load_file(path)
		if not (b is Dictionary):
			return {"ok": false, "message": "Base build %s not found." % base_build}
		build = b
		physics = "stand-in: " + str(build.get("name", base_build))
	var r := CarBuilder.assemble(build, lib)
	if not r.ok:
		return {"ok": false, "message": "Couldn't assemble %s: %s" % [build.get("id", "?"), ", ".join(r.errors)]}
	var spec: Dictionary = r.spec
	var keep := {}
	for k in ["radius_f", "radius_r", "track_f", "track_r", "wheelbase"]:
		keep[k] = spec.get(k)
	AcCarModel.apply_geometry(spec, model)
	if physics.begins_with("AC data"):
		# AC's physics geometry (suspensions/tyres.ini) wins; the model only
		# places the body. The model's wheel pivots can sit inboard of the
		# physics track (the BDC kit: 1.49 vs AC's 1.625 m).
		for k in keep:
			spec[k] = keep[k]
	if spec.get("eye") is Vector3:
		spec["eye"] = _arr(spec.eye)
	var ui: Variant = JsonUtil.load_file(car_dir.path_join("ui/ui_car.json"))
	if ui is Dictionary and str(ui.get("name", "")) != "":
		spec["name"] = str(ui.name).strip_edges().trim_prefix("-").strip_edges()
	return {"ok": true, "spec": spec, "physics": physics}


static func _arr(v: Vector3) -> Array:
	return [snappedf(v.x, 0.0001), snappedf(v.y, 0.0001), snappedf(v.z, 0.0001)]
