class_name AcCarImporter
extends RefCounted
## Imports an Assetto Corsa car's physics from its *unpacked* data folder
## (content/cars/<car>/data/*.ini) into Drift Lab parts + a build.
## Packed cars (data.acd only) must be unpacked first - Content Manager can
## do this ("Unpack data" for the car).

## --- AC engine data helpers ------------------------------------------------

## First numeric value of any key across all sections of an AC ini (keys are upper-case). -1 if missing.
static func _ini_num_any(ini: Dictionary, keys: Array) -> float:
	for key: String in keys:
		for sec: Variant in ini.values():
			if sec is Dictionary and (sec as Dictionary).has(key):
				var t := str((sec as Dictionary)[key]).split(",")[0].strip_edges()
				if t.is_valid_float():
					return t.to_float()
	return -1.0


static func _ini_str_any(ini: Dictionary, keys: Array) -> String:
	for key: String in keys:
		for sec: Variant in ini.values():
			if sec is Dictionary and (sec as Dictionary).has(key):
				return str((sec as Dictionary)[key]).strip_edges()
	return ""


## Common firing order (1-based cylinder numbers) for a 4-stroke engine.
static func default_firing_order(cyl: int) -> Array[int]:
	match cyl:
		1: return [1]
		2: return [1, 2]
		3: return [1, 2, 3]
		4: return [1, 3, 4, 2]
		5: return [1, 2, 4, 5, 3]
		6: return [1, 5, 3, 6, 2, 4]
		8: return [1, 8, 4, 3, 6, 5, 7, 2]
		10: return [1, 10, 9, 4, 3, 6, 5, 8, 7, 2]
		12: return [1, 7, 5, 11, 3, 9, 6, 12, 2, 8, 4, 10]
	return range(1, cyl + 1)


static func valid_firing_order(order: Array, cyl: int) -> bool:
	if order.size() != cyl or cyl < 1:
		return false
	var seen := {}
	for v: Variant in order:
		var c := int(v)
		if c < 1 or c > cyl or seen.has(c):
			return false
		seen[c] = true
	return true


## "1-3-4-2", "1,5,3,6,2,4", "153624", "1 10 9 4 3 6 5 8 7 2" -> [1, 3, 4, 2] ...
static func parse_firing_order(text: String, cyl: int) -> Array[int]:
	var compact := ""
	for ch in text:
		if ch >= "0" and ch <= "9":
			compact += ch
	var out: Array[int] = []
	if cyl > 1 and compact.length() == cyl:
		for ch in compact:
			out.append(int(ch))
		if valid_firing_order(out, cyl):
			return out
	out.clear()
	var run := ""
	for ch in text:
		if ch >= "0" and ch <= "9":
			run += ch
		elif run != "":
			out.append(int(run))
			run = ""
	if run != "":
		out.append(int(run))
	return out if valid_firing_order(out, cyl) else default_firing_order(cyl)


static func guess_cylinders(text: String) -> int:
	var u := text.to_upper()
	for pair in [["V12", 12], ["V10", 10], ["V8", 8], ["LS3", 8], ["V6", 6], ["I6", 6], ["2JZ", 6], ["1JZ", 6], ["RB2", 6], ["M52", 6], ["FLAT6", 6], ["ROTARY", 2], ["13B", 2], ["I3", 3]]:
		if u.contains(pair[0]):
			return int(pair[1])
	return 4


static func import_folder(dir: String) -> Dictionary:
	var data := dir
	if not FileAccess.file_exists(data.path_join("car.ini")) and FileAccess.file_exists(dir.path_join("data/car.ini")):
		data = dir.path_join("data")
	if not FileAccess.file_exists(data.path_join("car.ini")):
		if FileAccess.file_exists(dir.path_join("data.acd")) or FileAccess.file_exists(dir.get_base_dir().path_join("data.acd")):
			return {"ok": false, "error": "This car's physics are packed in data.acd. Unpack them first (Content Manager: select the car > 'Unpack data'), then pick the car folder again."}
		return {"ok": false, "error": "No car.ini found. Pick the car folder (content/cars/<car>) or its data folder."}
	var car_dir := data.get_base_dir() if data.ends_with("data") else data
	var car_id := JsonUtil.slugify(car_dir.get_file())
	var car := AcIni.load_ini(data.path_join("car.ini"))
	var eng := AcIni.load_ini(data.path_join("engine.ini"))
	var drv := AcIni.load_ini(data.path_join("drivetrain.ini"))
	var sus := AcIni.load_ini(data.path_join("suspensions.ini"))
	var tyr := AcIni.load_ini(data.path_join("tyres.ini"))
	var brk := AcIni.load_ini(data.path_join("brakes.ini"))
	var ui: Variant = JsonUtil.load_file(car_dir.path_join("ui/ui_car.json"))
	var name := AcIni.s(car, "INFO", "SCREEN_NAME", car_dir.get_file())
	var year := 0
	var brand := ""
	if ui is Dictionary:
		name = str(ui.get("name", name))
		year = int(ui.get("year", 0))
		brand = str(ui.get("brand", ""))

	# --- Engine ------------------------------------------------------------
	var lut_name := AcIni.s(eng, "HEADER", "POWER_CURVE", "power.lut")
	var lut := AcIni.parse_lut(FileAccess.get_file_as_string(data.path_join(lut_name))) if FileAccess.file_exists(data.path_join(lut_name)) else []
	if lut.size() < 3:
		return {"ok": false, "error": "Couldn't read the engine torque curve (%s)." % lut_name}
	var boost := 0.0
	for sec_name: String in eng:
		if not sec_name.begins_with("TURBO_"):
			continue
		var mx := AcIni.f(eng, sec_name, "MAX_BOOST", 0.0)
		var wg := AcIni.f(eng, sec_name, "WASTEGATE", 0.0)
		boost = maxf(boost, minf(mx, wg) if wg > 0.0 else mx)
	var limiter := AcIni.f(eng, "ENGINE_DATA", "LIMITER", 0.0)
	if limiter <= 0.0:   # AC: LIMITER=0 means no limiter; use the damage threshold or a sane redline.
		limiter = AcIni.f(eng, "DAMAGE", "RPM_THRESHOLD", 7500.0)
		if limiter <= 0.0:
			limiter = 7500.0
	var idle := AcIni.f(eng, "ENGINE_DATA", "MINIMUM", 900.0)
	if idle <= 0.0:
		idle = 900.0

	# Engine geometry for the sound model. Stock AC engine.ini has no cylinder count,
	# firing order or bore/stroke, but some mods add them: read them when present,
	# otherwise infer cylinders from the name and use that engine's common firing order.
	var eng_cyl := int(_ini_num_any(eng, ["CYLINDERS", "NUM_CYLINDERS", "CYLINDER_COUNT", "N_CYLINDERS", "NUMBER_OF_CYLINDERS"]))
	if eng_cyl < 1:
		eng_cyl = guess_cylinders(name + " " + car_dir.get_file())
	eng_cyl = clampi(eng_cyl, 1, 12)
	var firing_order: Array[int] = default_firing_order(eng_cyl)
	var fo_text := _ini_str_any(eng, ["FIRING_ORDER", "FIRINGORDER"])
	if fo_text != "":
		var parsed := parse_firing_order(fo_text, eng_cyl)
		if valid_firing_order(parsed, eng_cyl):
			firing_order = parsed
	var bore_mm := _ini_num_any(eng, ["BORE_MM", "BORE"])
	if bore_mm > 0.0 and bore_mm <= 20.0:
		bore_mm *= 10.0 if bore_mm >= 1.0 else 1000.0   # cm or m -> mm
	var stroke_mm := _ini_num_any(eng, ["STROKE_MM", "STROKE"])
	if stroke_mm > 0.0 and stroke_mm <= 20.0:
		stroke_mm *= 10.0 if stroke_mm >= 1.0 else 1000.0
	var displacement_l := _ini_num_any(eng, ["DISPLACEMENT_L", "SWEPT_VOLUME_L"])
	if displacement_l <= 0.0:
		var cc := _ini_num_any(eng, ["DISPLACEMENT_CC", "ENGINE_DISPLACEMENT", "DISPLACEMENT"])
		if cc > 0.0:
			displacement_l = cc / 1000.0 if cc > 30.0 else cc
	if displacement_l <= 0.0 and bore_mm > 0.0 and stroke_mm > 0.0:
		displacement_l = PI * 0.25 * pow(bore_mm / 1000.0, 2.0) * (stroke_mm / 1000.0) * float(eng_cyl) * 1000.0
	if displacement_l <= 0.0:
		displacement_l = 2.0
	displacement_l = clampf(displacement_l, 0.3, 10.0)
	# AC's power.lut is the naturally-aspirated curve; AC's physics applies it as
	# lut x (1 + boost) at the engine with no drivetrain losses, and neither of
	# our models has losses either - so take it as is (a /0.87 "crank" conversion
	# made the car 15% stronger than in AC).
	var curve := []
	for p: Array in lut:
		if float(p[0]) < idle * 0.8 or float(p[0]) > limiter + 600.0:
			continue
		curve.append([float(p[0]), snappedf(float(p[1]) * (1.0 + boost), 0.1)])
	if curve.size() < 3:
		curve = lut
	var engine := {
		"id": car_id + "_engine", "name": name + " engine (AC import)",
		"mass_kg": 160.0, "idle_rpm": idle, "limiter_rpm": limiter, "max_safe_rpm": limiter + 300.0,
		"aspiration": "turbo" if boost > 0.0 else "na", "boost_bar": boost, "max_boost_bar": maxf(boost * 1.4, boost + 0.2),
		"spool_rpm": AcIni.f(eng, "TURBO_0", "REFERENCE_RPM", 3500.0) * 0.8,
		# AC blends boost by LAG_UP per 333 Hz physics step: time constant -1 / (333 ln LAG_UP).
		"turbo_lag_s": clampf(-1.0 / (333.0 * log(clampf(AcIni.f(eng, "TURBO_0", "LAG_UP", 0.985), 0.5, 0.9999))), 0.05, 3.0),
		"inertia": AcIni.f(eng, "ENGINE_DATA", "INERTIA", 0.18),
		"cylinders": eng_cyl,
		"firing_order": firing_order,
		"displacement_l": snappedf(displacement_l, 0.001),
		# AC's engine braking: linear from 0 to COAST_REF TORQUE at COAST_REF RPM (NON_LINEARITY 0).
		"coast_torque_nm": AcIni.f(eng, "COAST_REF", "TORQUE", 0.0) * limiter / maxf(AcIni.f(eng, "COAST_REF", "RPM", limiter), 1.0),
		# AC cuts fuel in pulses of 1 / LIMITER_HZ at the limiter.
		"limiter_hz": AcIni.f(eng, "ENGINE_DATA", "LIMITER_HZ", 0.0),
		"torque_curve": curve,
		"notes": "Imported from Assetto Corsa %s/%s." % [car_dir.get_file(), lut_name],
	}

	# --- Gearbox ------------------------------------------------------------
	var count := int(AcIni.f(drv, "GEARS", "COUNT", 5))
	var gears := []
	for i in range(1, count + 1):
		gears.append(AcIni.f(drv, "GEARS", "GEAR_%d" % i, 1.0))
	var trans := {
		"id": car_id + "_gearbox", "name": name + " gearbox (AC import)",
		"gear_ratios": gears, "final_drive": AcIni.f(drv, "GEARS", "FINAL", 4.0),
		"reverse_ratio": absf(AcIni.f(drv, "GEARS", "GEAR_R", -3.3)),
		"max_torque_nm": 0, "mass_kg": 50.0,
		"shift_time_s": AcIni.f(drv, "GEARBOX", "CHANGE_UP_TIME", 180.0) / 1000.0,
		"clutch_max_torque_nm": AcIni.f(drv, "CLUTCH", "MAX_TORQUE", 0.0),
		# Clutchless H-shift: how far off a rev match the gear still goes in.
		"shift_window_rpm": AcIni.f(drv, "GEARBOX", "VALID_SHIFT_RPM_WINDOW", 900.0),
	}

	# --- Chassis ------------------------------------------------------------
	var inertia := AcIni.s(car, "BASIC", "INERTIA", "1.8,1.3,4.4").split(",")
	var w := float(inertia[0]) if inertia.size() > 0 else 1.8
	var h := float(inertia[1]) if inertia.size() > 1 else 1.3
	var l := float(inertia[2]) if inertia.size() > 2 else 4.4
	var lock_wheel := AcIni.f(car, "CONTROLS", "STEER_LOCK", 450.0)
	# AC writes the ratio signed (e.g. -8.5); the sign is only a direction convention.
	var ratio := maxf(absf(AcIni.f(car, "CONTROLS", "STEER_RATIO", 13.0)), 1.0)
	var road_lock := clampf(lock_wheel / ratio, 20.0, 75.0)
	var traction := AcIni.s(drv, "TRACTION", "TYPE", "RWD").to_upper()
	if traction.begins_with("AWD"):
		traction = "AWD"
	elif traction != "FWD":
		traction = "RWD"
	# The compound AC fits by default (tyres.ini [COMPOUND_DEFAULT] INDEX; 0 = [FRONT]/[REAR],
	# n = [FRONT_n]/[REAR_n]) - the first section is often a different, harder tyre.
	var compound := int(AcIni.f(tyr, "COMPOUND_DEFAULT", "INDEX", 0.0))
	var tyre_front := "FRONT" if compound <= 0 or not tyr.has("FRONT_%d" % compound) else "FRONT_%d" % compound
	var tyre_rear := "REAR" if compound <= 0 or not tyr.has("REAR_%d" % compound) else "REAR_%d" % compound
	var radius := AcIni.f(tyr, tyre_front, "RADIUS", AcIni.f(tyr, "FRONT", "RADIUS", 0.31))
	# AC: BASEY is the wheel centre's height relative to the CG at the hardpoint
	# ("design") position, so CG = radius - BASEY there (BASEY < 0: wheels below the
	# CG). AC's springs carry no load at that position, so the car then sits
	# load / wheel rate further down (BDC Miata: 51 / 41 mm). Checked against the
	# owner's AC telemetry: lateral load transfer vs lateral g gives 0.338 m
	# (radius + BASEY gave 0.175 - half). Cars without BASEY fall back to a guess.
	var cg_height := clampf(h * 0.36, 0.35, 0.7)
	if sus.has("FRONT") and (sus.FRONT as Dictionary).has("BASEY"):
		var wf := AcIni.f(sus, "BASIC", "CG_LOCATION", 0.52)
		var r_rear := AcIni.f(tyr, tyre_rear, "RADIUS", radius)
		var total := AcIni.f(car, "BASIC", "TOTALMASS", 1300.0) + AcIni.f(car, "FUEL", "FUEL", 0.0) * 0.74
		var sag := func(axle: String, share: float) -> float:
			var k := AcIni.f(sus, axle, "SPRING_RATE", 0.0)
			var sprung := total * 9.81 * share * 0.5 - AcIni.f(sus, axle, "HUB_MASS", 40.0) * 9.81
			return clampf(sprung / k, 0.0, 0.15) if k > 0.0 else 0.0
		cg_height = clampf(wf * (radius - AcIni.f(sus, "FRONT", "BASEY", 0.0) - sag.call("FRONT", wf))
			+ (1.0 - wf) * (r_rear - AcIni.f(sus, "REAR", "BASEY", 0.0) - sag.call("REAR", 1.0 - wf)), 0.1, 1.0)
	var chassis := {
		"id": car_id, "name": name, "make": brand, "year": year, "body_style": "coupe", "color": "#c8c8c8",
		# AC: TOTALMASS includes the driver; the tank adds ~0.74 kg per litre of starting fuel.
		"mass_kg": AcIni.f(car, "BASIC", "TOTALMASS", 1300.0) + AcIni.f(car, "FUEL", "FUEL", 0.0) * 0.74,
		"stock_drivetrain": traction, "stock_engine": engine.id, "stock_transmission": trans.id,
		"wheelbase_m": AcIni.f(sus, "BASIC", "WHEELBASE", 2.5),
		"track_front_m": AcIni.f(sus, "FRONT", "TRACK", 1.5), "track_rear_m": AcIni.f(sus, "REAR", "TRACK", 1.5),
		"length_m": clampf(l, 2.5, 6.5), "width_m": clampf(w, 1.4, 2.3), "height_m": clampf(h, 1.0, 2.2),
		"cg_height_m": cg_height, "weight_front": AcIni.f(sus, "BASIC", "CG_LOCATION", 0.52),
		"engine_cg_from_front_axle_m": 0.1, "wheel_radius_m": radius,
		"tire_width_mm": AcIni.f(tyr, tyre_front, "WIDTH", AcIni.f(tyr, "FRONT", "WIDTH", 0.225)) * 1000.0,
		"steer_lock_deg": road_lock, "max_steer_lock_deg": maxf(road_lock, 68.0),
		"brake_torque_nm": AcIni.f(brk, "DATA", "MAX_TORQUE", 3000.0) * 2.0,
		"brake_bias_front": AcIni.f(brk, "DATA", "FRONT_SHARE", 0.65),
		# AC brake torques are per wheel; Drift Lab/DriftCore store the axle total.
		"handbrake_torque_nm": AcIni.f(brk, "DATA", "HANDBRAKE_TORQUE", 500.0) * 2.0,
		"cd": 0.34, "frontal_area_m2": w * h * 0.82,
		"suspension": {
			"spring_front_n_mm": AcIni.f(sus, "FRONT", "SPRING_RATE", 60000.0) / 1000.0,
			"spring_rear_n_mm": AcIni.f(sus, "REAR", "SPRING_RATE", 50000.0) / 1000.0,
			"damp_bump_front": AcIni.f(sus, "FRONT", "DAMP_BUMP", 3000.0),
			"damp_rebound_front": AcIni.f(sus, "FRONT", "DAMP_REBOUND", 5000.0),
			"damp_bump_rear": AcIni.f(sus, "REAR", "DAMP_BUMP", 3000.0),
			"damp_rebound_rear": AcIni.f(sus, "REAR", "DAMP_REBOUND", 5000.0),
			"arb_front_n_mm": AcIni.f(sus, "ARB", "FRONT", 20000.0) / 1000.0,
			"arb_rear_n_mm": AcIni.f(sus, "ARB", "REAR", 10000.0) / 1000.0,
			"travel_m": 0.18,
		},
		"notes": "Imported from Assetto Corsa (%s). CG height and engine mass are estimates." % car_dir.get_file(),
	}

	var lib: PartsLibrary = Engine.get_main_loop().root.get_node("App").parts
	for pair in [["chassis", chassis], ["engines", engine], ["transmissions", trans]]:
		var errs := lib.save_user_part(pair[0], pair[1])
		if errs.size() > 0:
			return {"ok": false, "error": "Imported %s looks wrong: %s" % [pair[0], ", ".join(errs)]}

	var tire := func(sec: String) -> Dictionary:
		var d := {"compound": "sport", "size": null}
		# Grip at DriftCore's 3.5 kN reference load. Older AC tyres give
		# mu = D0 + D1 * Fz / 2000 N (per 2 kN, not per kN); newer ones DY_REF/DX_REF.
		var mu := func(prefix: String) -> float:
			var d0 := AcIni.f(tyr, sec, prefix + "0", 0.0)
			if d0 > 0.0:
				return d0 + AcIni.f(tyr, sec, prefix + "1", 0.0) * 1.75
			return AcIni.f(tyr, sec, prefix + "_REF", 0.0)
		var dy: float = mu.call("DY")
		var dx: float = mu.call("DX")
		if dy > 0.0:
			d["mu_lat"] = dy
		if dx > 0.0:
			d["mu_long"] = dx
		# AC's tyres reach most of their grip well before FRICTION_LIMIT_ANGLE
		# (flex/camber gain sharpen them): the owner's AC telemetry (BDC Miata,
		# front slip vs lateral g) matches a peak at ~0.75x the file value.
		var fla := AcIni.f(tyr, sec, "FRICTION_LIMIT_ANGLE", 0.0)
		if fla > 0.0:
			d["peak_slip_angle_deg"] = fla * 0.75
		return d
	var dtype := "lsd"
	var dp := AcIni.f(drv, "DIFFERENTIAL", "POWER", 0.0)
	var dc := AcIni.f(drv, "DIFFERENTIAL", "COAST", 0.0)
	if dp >= 0.99 and dc >= 0.99:
		dtype = "welded"
	elif dp <= 0.01 and dc <= 0.01 and AcIni.f(drv, "DIFFERENTIAL", "PRELOAD", 0.0) < 5.0:
		dtype = "open"
	var build := {
		"id": car_id, "name": name, "chassis": car_id, "engine": null, "transmission": null, "drivetrain": null,
		"color": "#c8c8c8",
		"tune": {
			"diff": {"type": dtype, "power": dp, "coast": dc, "preload_nm": AcIni.f(drv, "DIFFERENTIAL", "PRELOAD", 0.0)},
			"awd_front_split": AcIni.f(drv, "AWD", "FRONT_SHARE", 0.4),
			"tire_front": tire.call(tyre_front), "tire_rear": tire.call(tyre_rear),
		},
		"notes": "Imported from Assetto Corsa: %s" % car_dir,
	}
	JsonUtil.save_file("user://cars/%s.json" % car_id, build)
	return {"ok": true, "build": build}
