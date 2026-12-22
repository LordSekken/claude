#include "drift/CarSpec.h"

namespace drift {

double CarSpec::TorqueAt(double rpm) const {
	size_t n = curve_rpm.size();
	if (n == 0 || curve_nm.size() != n) return 0.0;
	if (rpm <= curve_rpm[0]) return curve_nm[0] * Clamp(rpm / (curve_rpm[0] > 1.0 ? curve_rpm[0] : 1.0), 0.0, 1.0);
	for (size_t i = 1; i < n; ++i) {
		if (rpm <= curve_rpm[i]) {
			double t = (rpm - curve_rpm[i - 1]) / (curve_rpm[i] - curve_rpm[i - 1]);
			return Lerp(curve_nm[i - 1], curve_nm[i], t);
		}
	}
	return curve_nm[n - 1];
}

static void ReadTire(const JsonValue& t, TireParams& p) {
	if (!t.IsObject()) return;
	p.mu_long = t.Num("mu_long", p.mu_long);
	p.mu_lat = t.Num("mu_lat", p.mu_lat);
	p.peak_slip_ratio = t.Num("peak_slip_ratio", p.peak_slip_ratio);
	p.peak_slip_angle = Deg2Rad(t.Num("peak_slip_angle_deg", Rad2Deg(p.peak_slip_angle)));
	p.tail = t.Num("tail", p.tail);
	p.load_sens = t.Num("load_sens", p.load_sens);
	p.fz_ref = t.Num("fz_ref", p.fz_ref);
	p.relax_len = t.Num("relax_len", p.relax_len);
	p.camber_thrust = t.Num("camber_thrust", p.camber_thrust);
	p.camber_opt = Deg2Rad(t.Num("camber_opt_deg", Rad2Deg(p.camber_opt)));
	p.camber_grip_k = t.Num("camber_grip_k", p.camber_grip_k);
	p.camber_mu = t.Num("camber_mu", p.camber_mu);
	p.pneumatic_trail = t.Num("pneumatic_trail", p.pneumatic_trail);
	p.fric_v_peak = t.Num("fric_v_peak", p.fric_v_peak);
	p.fric_width = t.Num("fric_width", p.fric_width);
	p.fric_shift = t.Num("fric_shift", p.fric_shift);
	p.fric_t_ref = t.Num("fric_t_ref", p.fric_t_ref);
	p.grip_t_opt = t.Num("grip_t_opt", p.grip_t_opt);
	p.grip_t_width = t.Num("grip_t_width", p.grip_t_width);
	p.grip_t_loss = t.Num("grip_t_loss", p.grip_t_loss);
	p.cold_pressure = t.Num("cold_pressure", p.cold_pressure);
	p.pressure_opt = t.Num("pressure_opt", p.pressure_opt);
	p.tread_heat_cap = t.Num("tread_heat_cap", p.tread_heat_cap);
	p.carcass_heat_cap = t.Num("carcass_heat_cap", p.carcass_heat_cap);
	p.tread_share = t.Num("tread_share", p.tread_share);
}

static Vec3 ReadVec(const JsonValue& o, const char* key) {
	const JsonValue& a = o[key];
	if (!a.IsArray() || a.arr.size() < 3) return {};
	return {a.arr[0].num, a.arr[1].num, a.arr[2].num};
}

// "geom_f": {"type": "dwb"|"strut", "car_lower_front": [x, y, z], ...} - left wheel, metres, relative to the
// wheel centre at the design pose, body axes (+X towards the car centre, +Y up, -Z forward).
static void ReadGeom(const JsonValue& o, SuspGeom& g) {
	if (!o.IsObject()) return;
	g.strut = o.Str("type", "dwb") == "strut";
	g.car_lower_front = ReadVec(o, "car_lower_front");
	g.car_lower_rear = ReadVec(o, "car_lower_rear");
	g.car_upper_front = ReadVec(o, "car_upper_front");
	g.car_upper_rear = ReadVec(o, "car_upper_rear");
	g.hub_lower = ReadVec(o, "hub_lower");
	g.hub_upper = ReadVec(o, "hub_upper");
	g.car_strut = ReadVec(o, "car_strut");
	g.car_steer = ReadVec(o, "car_steer");
	g.hub_steer = ReadVec(o, "hub_steer");
	g.toe_out = o.Num("toe_out", 0.0);
	g.static_camber = Deg2Rad(o.Num("static_camber_deg", 0.0));
	g.valid = true;
}

static void ReadSusp(const JsonValue& o, CarSpec::Susp& s) {
	if (!o.IsObject()) return;
	s.prog = o.Num("prog", s.prog);
	s.bumpstop_up = o.Num("bumpstop_up", s.bumpstop_up);
	s.bumpstop_dn = o.Num("bumpstop_dn", s.bumpstop_dn);
	s.packer_range = o.Num("packer_range", s.packer_range);
	s.stop_rate = o.Num("stop_rate", s.stop_rate);
	s.stop_damp = o.Num("stop_damp", s.stop_damp);
	s.bump_fast = o.Num("bump_fast", s.bump_fast);
	s.rebound_fast = o.Num("rebound_fast", s.rebound_fast);
	s.bump_thr = o.Num("bump_thr", s.bump_thr);
	s.rebound_thr = o.Num("rebound_thr", s.rebound_thr);
}

static void ReadCurve(const JsonValue& a, std::vector<double>& x, std::vector<double>& y) {
	if (!a.IsArray()) return;
	for (const JsonValue& p : a.arr) {
		if (!p.IsArray() || p.arr.size() < 2) continue;
		x.push_back(p.arr[0].num);
		y.push_back(p.arr[1].num);
	}
}

static bool ValidFiringOrder(const std::vector<int>& order, int cyl) {
	if (cyl < 1 || cyl > 12 || static_cast<int>(order.size()) != cyl) return false;
	bool seen[12] = {};
	for (int c : order) {
		if (c < 1 || c > cyl || seen[c - 1]) return false;
		seen[c - 1] = true;
	}
	return true;
}

static std::vector<double> ReadNums(const JsonValue& a) {
	std::vector<double> out;
	if (!a.IsArray()) return out;
	for (const JsonValue& e : a.arr) {
		if (e.IsNumber()) out.push_back(e.num);
	}
	return out;
}

void CarSpec::FromJsonValue(const JsonValue& root, CarSpec& c) {
	const JsonValue& v = root.Has("spec") ? root["spec"] : root;
	c.name = v.Str("name", c.name);
	c.mass = v.Num("mass", c.mass);
	c.length = v.Num("length", c.length);
	c.yaw_inertia_scale = v.Num("yaw_inertia_scale", c.yaw_inertia_scale);
	c.width = v.Num("width", c.width);
	c.height = v.Num("height", c.height);
	c.wheelbase = v.Num("wheelbase", c.wheelbase);
	c.track_f = v.Num("track_f", c.track_f);
	c.track_r = v.Num("track_r", c.track_r);
	c.com_from_front = v.Num("com_from_front", c.com_from_front);
	c.cg_height = v.Num("cg_height", c.cg_height);
	c.ride_offset = v.Num("ride_offset", c.ride_offset);
	c.radius_f = v.Num("radius_f", c.radius_f);
	c.radius_r = v.Num("radius_r", c.radius_r);
	c.wheel_inertia_f = v.Num("wheel_inertia_f", c.wheel_inertia_f);
	c.wheel_inertia_r = v.Num("wheel_inertia_r", c.wheel_inertia_r);
	c.spring_f = v.Num("spring_f", c.spring_f);
	c.spring_r = v.Num("spring_r", c.spring_r);
	c.bump_f = v.Num("bump_f", c.bump_f);
	c.rebound_f = v.Num("rebound_f", c.rebound_f);
	c.bump_r = v.Num("bump_r", c.bump_r);
	c.rebound_r = v.Num("rebound_r", c.rebound_r);
	c.arb_f = v.Num("arb_f", c.arb_f);
	c.arb_r = v.Num("arb_r", c.arb_r);
	c.travel = v.Num("travel", c.travel);
	ReadTire(v["tire_f"], c.tire_f);
	ReadTire(v["tire_r"], c.tire_r);
	ReadGeom(v["geom_f"], c.geom_f);
	ReadSusp(v["susp_f"], c.susp_f);
	ReadSusp(v["susp_r"], c.susp_r);
	ReadGeom(v["geom_r"], c.geom_r);
	c.rim_lock_deg = v.Num("rim_lock_deg", c.rim_lock_deg);
	c.ffb_torque_ref = v.Num("ffb_torque_ref", c.ffb_torque_ref);
	c.ffb_torque_exp = v.Num("ffb_torque_exp", c.ffb_torque_exp);
	c.driveline_k = v.Num("driveline_k", c.driveline_k);
	if (v["wings"].IsArray()) {
		for (const JsonValue& o : v["wings"].arr) {
			CarSpec::Wing wg;
			wg.pos = ReadVec(o, "pos");
			wg.area = o.Num("area", wg.area);
			wg.angle = o.Num("angle", wg.angle);
			wg.cl_gain = o.Num("cl_gain", wg.cl_gain);
			wg.cd_gain = o.Num("cd_gain", wg.cd_gain);
			ReadCurve(o["cl"], wg.cl_aoa, wg.cl);
			ReadCurve(o["cd"], wg.cd_aoa, wg.cd);
			c.wings.push_back(wg);
		}
	}
	c.driveline_c = v.Num("driveline_c", c.driveline_c);
	c.steer_lock = v.Num("steer_lock", c.steer_lock);
	c.ackermann = v.Num("ackermann", c.ackermann);
	c.brake_torque = v.Num("brake_torque", c.brake_torque);
	c.brake_bias = v.Num("brake_bias", c.brake_bias);
	c.handbrake_torque = v.Num("handbrake_torque", c.handbrake_torque);
	std::string layout = v.Str("drivetrain", "RWD");
	c.layout = layout == "FWD" ? Layout::FWD : (layout == "AWD" ? Layout::AWD : Layout::RWD);
	c.awd_front_split = v.Num("awd_front_split", c.awd_front_split);
	c.center_lock_nm = v.Num("center_lock_nm", c.center_lock_nm);
	std::string diff = v.Str("diff_type", "lsd");
	c.diff_type = diff == "open" ? DiffType::Open : ((diff == "welded" || diff == "locked") ? DiffType::Welded : DiffType::Lsd);
	c.diff_power = v.Num("diff_power", c.diff_power);
	c.diff_coast = v.Num("diff_coast", c.diff_coast);
	c.diff_preload = v.Num("diff_preload", c.diff_preload);
	std::vector<double> rpm = ReadNums(v["curve_rpm"]);
	std::vector<double> nm = ReadNums(v["curve_nm"]);
	if (!rpm.empty() && rpm.size() == nm.size()) {
		c.curve_rpm = rpm;
		c.curve_nm = nm;
	}
	c.idle_rpm = v.Num("idle_rpm", c.idle_rpm);
	c.limiter_rpm = v.Num("limiter_rpm", c.limiter_rpm);
	c.limiter_hz = v.Num("limiter_hz", c.limiter_hz);
	c.engine_inertia = v.Num("engine_inertia", c.engine_inertia);
	c.cylinders = static_cast<int>(v.Num("cylinders", c.cylinders));
	if (c.cylinders < 1) c.cylinders = 1;
	if (c.cylinders > 12) c.cylinders = 12;
	std::vector<int> firing;
	const JsonValue& fo = v["firing_order"];
	if (fo.IsArray()) {
		for (const JsonValue& e : fo.arr) {
			if (e.IsNumber()) firing.push_back(static_cast<int>(e.num));
		}
	}
	if (ValidFiringOrder(firing, c.cylinders)) {
		c.firing_order = firing;
	} else if (!ValidFiringOrder(c.firing_order, c.cylinders)) {
		// No usable order: 1-3-4-2 for a four, even 1..N for other counts.
		c.firing_order.clear();
		if (c.cylinders == 4) {
			c.firing_order = {1, 3, 4, 2};
		} else {
			for (int i = 1; i <= c.cylinders; ++i) c.firing_order.push_back(i);
		}
	}
	if (v.Has("displacement_l")) {
		c.displacement_l = Clamp(v.Num("displacement_l", c.displacement_l), 0.3, 10.0);
	} else if (v.Has("displacement_cc")) {
		c.displacement_l = Clamp(v.Num("displacement_cc", c.displacement_l * 1000.0) / 1000.0, 0.3, 10.0);
	} else if (v.Has("bore_mm") && v.Has("stroke_mm")) {
		const double bore = v.Num("bore_mm", 0.0), stroke = v.Num("stroke_mm", 0.0);
		if (bore > 0.0 && stroke > 0.0) {
			const double disp = 3.14159265358979323846 * 0.25 * (bore / 1000.0) * (bore / 1000.0) * (stroke / 1000.0) * c.cylinders * 1000.0;
			c.displacement_l = Clamp(disp, 0.3, 10.0);
		}
	}
	c.coast_nm = v.Num("coast_nm", c.coast_nm);
	c.turbo = v.Bool("turbo", c.turbo);
	c.boost_stock = v.Num("boost_stock", c.boost_stock);
	c.boost_target = v.Num("boost_target", c.boost_target);
	c.spool_rpm = v.Num("spool_rpm", c.spool_rpm);
	c.turbo_lag_s = v.Num("turbo_lag_s", c.turbo_lag_s);
	c.power_mult = v.Num("power_mult", c.power_mult);
	std::vector<double> gears = ReadNums(v["gears"]);
	if (!gears.empty()) c.gears = gears;
	c.reverse = v.Num("reverse", c.reverse);
	c.final_drive = v.Num("final", c.final_drive);
	c.shift_time = v.Num("shift_time", c.shift_time);
	c.dog_box = v.Bool("dog_box", c.dog_box);
	c.synchro_nm = v.Num("synchro_nm", c.synchro_nm);
	c.gearbox_inertia = v.Num("gearbox_inertia", c.gearbox_inertia);
	c.shift_window_rpm = v.Num("shift_window_rpm", c.shift_window_rpm);
	c.dog_window_rpm = v.Num("dog_window_rpm", c.dog_window_rpm);
	c.clutch_nm = v.Num("clutch_nm", c.clutch_nm);
	c.cda = v.Num("cda", c.cda);
	const JsonValue& eye = v["eye"];
	if (eye.IsArray() && eye.arr.size() == 3) {
		c.has_eye = true;
		for (int k = 0; k < 3; ++k) c.eye[k] = eye.arr[static_cast<size_t>(k)].num;
	}
	if (c.curve_rpm.empty()) {
		// No curve: a gentle generic 150 kW four-cylinder.
		c.curve_rpm = {1000, 2500, 4000, 5500, 7000};
		c.curve_nm = {150, 210, 240, 225, 190};
	}
}

bool CarSpec::FromJson(const std::string& text, CarSpec& out, std::string* err) {
	JsonValue v;
	if (!JsonValue::Parse(text, v, err)) return false;
	FromJsonValue(v, out);
	return true;
}

}  // namespace drift
