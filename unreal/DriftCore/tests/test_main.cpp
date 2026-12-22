// DriftCore behaviour tests: a flat world (optionally with a wall) stands in
// for Unreal, and each test drives the car the way a player would.
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "drift/CarSpec.h"
#include "drift/Vehicle.h"

using namespace drift;

namespace {

int g_failed = 0;
int g_checks = 0;

#define CHECK(cond, ...)                                                   \
	do {                                                                   \
		++g_checks;                                                        \
		if (!(cond)) {                                                     \
			++g_failed;                                                    \
			std::printf("  FAIL %s:%d: %s -- ", __FILE__, __LINE__, #cond); \
			std::printf(__VA_ARGS__);                                      \
			std::printf("\n");                                             \
		}                                                                  \
	} while (0)

// Flat ground at y = 0. Optional wall: the plane z = wall_z, facing +Z
// (the car drives toward -Z and hits it). Ground beyond |x| > grass_x is grass.
class FlatWorld : public World {
public:
	bool has_wall = false;
	double wall_z = -60.0;
	double grass_x = 1e9;
	Surface outer = Surface::Grass;   // surface past |x| > grass_x

	GroundHit Raycast(const Vec3& from, const Vec3& to) override {
		GroundHit h;
		if (from.y < 0.0 || to.y > 0.0) return h;
		const double t = from.y / (from.y - to.y);
		h.hit = true;
		h.point = from + (to - from) * t;
		h.normal = {0, 1, 0};
		h.surface = std::fabs(h.point.x) > grass_x ? outer : Surface::Asphalt;
		return h;
	}

	void BodyContacts(const Vec3& c, const Mat3& r, const Vec3& he, std::vector<BodyContact>& out) override {
		if (!has_wall) return;
		// Deepest box corner past the wall plane.
		double best = 0.0;
		Vec3 best_p;
		for (int i = 0; i < 8; ++i) {
			Vec3 l((i & 1) ? he.x : -he.x, (i & 2) ? he.y : -he.y, (i & 4) ? he.z : -he.z);
			Vec3 p = c + r * l;
			const double d = wall_z - p.z;
			if (d > best) {
				best = d;
				best_p = p;
			}
		}
		if (best > 0.0) {
			BodyContact bc;
			bc.point = best_p;
			bc.normal = {0, 0, 1};
			bc.depth = best;
			bc.wall = true;
			out.push_back(bc);
		}
	}
};

CarSpec TestCar() {
	CarSpec c;
	c.name = "Test RWD";
	c.mass = 1250.0;
	c.curve_rpm = {1000, 3000, 5000, 6500, 7500};
	c.curve_nm = {180, 260, 300, 290, 250};
	c.limiter_rpm = 7400;
	c.diff_type = DiffType::Lsd;
	c.diff_power = 0.6;
	c.diff_coast = 0.4;
	return c;
}

// Car at rest on the ground at the origin facing -Z.
Vehicle Settled(const CarSpec& spec, World& w, double seconds = 2.0) {
	Vehicle v(spec);
	const double rmean = (spec.radius_f + spec.radius_r) * 0.5;
	v.Reset(Vec3(0, rmean + 0.05, 0), Mat3::Identity());
	v.Step(0.0, w);
	for (int i = 0; i < static_cast<int>(seconds * 60); ++i) v.Step(1.0 / 60.0, w);
	return v;
}

void Run(double seconds, Vehicle& v, World& w, const std::function<void(double)>& each = nullptr, double dt = 1.0 / 60.0) {
	const int n = static_cast<int>(std::lround(seconds / dt));
	for (int i = 0; i < n; ++i) {
		if (each) each(i * dt);
		v.Step(dt, w);
	}
}

void TestJsonParse() {
	JsonValue v;
	std::string err;
	CHECK(JsonValue::Parse(R"({"a": 1.5, "b": [1, 2, 3], "c": {"d": "xé"}, "e": true, "f": null})", v, &err), "%s", err.c_str());
	CHECK(v.Num("a", 0) == 1.5, "a=%g", v.Num("a", 0));
	CHECK(v["b"].arr.size() == 3, "b size");
	CHECK(v["c"].Str("d", "") == "x\xc3\xa9", "utf8 escape");
	CHECK(v.Bool("e", false), "bool");
	CHECK(v["missing"]["deeper"].Num("x", 7.0) == 7.0, "missing keys fall back");
	CHECK(!JsonValue::Parse("{\"a\": }", v, &err), "bad json rejected");
	CHECK(!JsonValue::Parse("[1, 2] x", v, &err), "trailing junk rejected");
}

void TestSpecFromJson() {
	const std::string text = R"({
		"spec": {
			"name": "Legacy RWD", "mass": 1380, "wheelbase": 2.63,
			"drivetrain": "RWD", "diff_type": "welded",
			"curve_rpm": [1000, 4000, 7000], "curve_nm": [150, 300, 260],
			"gears": [3.45, 2.06, 1.45, 1.09, 0.78], "final": 4.44,
			"turbo": true, "boost_target": 1.1,
			"tire_r": {"mu_lat": 1.0, "peak_slip_angle_deg": 7.0},
			"eye": [-0.37, 0.71, 0.15]
		}
	})";
	CarSpec c;
	std::string err;
	CHECK(CarSpec::FromJson(text, c, &err), "%s", err.c_str());
	CHECK(c.name == "Legacy RWD", "name %s", c.name.c_str());
	CHECK(c.mass == 1380.0 && c.wheelbase == 2.63, "mass/wb");
	CHECK(c.layout == Layout::RWD && c.diff_type == DiffType::Welded, "layout/diff");
	CHECK(c.gears.size() == 5 && c.final_drive == 4.44, "gears/final");
	CHECK(c.turbo && c.boost_target == 1.1, "turbo");
	CHECK(std::fabs(c.tire_r.peak_slip_angle - Deg2Rad(7.0)) < 1e-9, "tire angle");
	CHECK(c.has_eye && c.eye[0] == -0.37, "eye");
	CHECK(std::fabs(c.TorqueAt(5500) - 280.0) < 1e-9, "torque interp %g", c.TorqueAt(5500));
	CHECK(c.tire_f.mu_lat == TireParams().mu_lat, "untouched fields keep defaults");
}

void TestTireCurve() {
	TireModel t;
	const TireParams& tp = t.Params();
	const double fz = tp.fz_ref;
	CHECK(std::fabs(t.Compute(0.0, 0.0, fz).y) < 1e-9, "zero slip, zero force");
	// Lateral force peaks near the spec's peak slip angle at about mu_lat * Fz.
	double best = 0.0, best_a = 0.0;
	for (double a = 0.002; a < 0.5; a += 0.002) {
		const double fy = -t.Compute(0.0, a, fz).y;
		if (fy > best) { best = fy; best_a = a; }
	}
	CHECK(std::fabs(best_a - tp.peak_slip_angle) < Deg2Rad(1.5), "peak slip %g deg", Rad2Deg(best_a));
	CHECK(std::fabs(best / fz - tp.mu_lat) < 0.08, "peak mu %g", best / fz);
	// Sliding fast: friction law drops grip to about `tail` of the peak.
	TireState s;
	t.Reset(s, tp.fric_t_ref);
	s.pressure = tp.pressure_opt;
	const double slide = -t.Compute(0.0, 0.6, fz, 1.0, 8.0, s).y / (-t.Compute(0.0, 0.6, fz, 1.0, tp.fric_v_peak, s).y);
	CHECK(std::fabs(slide - tp.tail) < 0.05, "sliding / peak %g (tail %g)", slide, tp.tail);
	// Thermal: hard sliding heats the tread and raises the pressure; it cools back towards air.
	t.Reset(s, 20.0);
	const double p0 = s.pressure;
	TireStepInput in;
	in.contact = true; in.fz = 4000; in.fy = -3600; in.v_lat = 8.0; in.v_long = 15.0; in.omega = 15.0 / 0.3; in.radius = 0.3;
	for (int i = 0; i < 480 * 20; ++i) t.Step(s, in, 1.0 / 480);
	CHECK(s.surface_t > 70.0 && s.surface_t < 160.0, "20 s drifting: tread %g C", s.surface_t);
	CHECK(s.carcass > 30.0, "carcass warms: %g C", s.carcass);
	CHECK(s.pressure > p0 + 1.0, "pressure rises: %g -> %g psi", p0, s.pressure);
	CHECK(s.depth < tp.tread_depth, "tread wears: %g mm", s.depth);
	in.fy = 0; in.v_lat = 0; in.contact = true; in.fz = 3000;
	const double hot = s.surface_t;
	for (int i = 0; i < 480 * 60; ++i) t.Step(s, in, 1.0 / 480);
	CHECK(s.surface_t < hot - 10.0, "cools when rolling: %g -> %g C", hot, s.surface_t);
	Vec2 drive = t.Compute(0.1, 0.0, 3500);
	CHECK(drive.x > 3000 && std::fabs(drive.y) < 1e-6, "pure drive %g %g", drive.x, drive.y);
	Vec2 corner = t.Compute(0.0, Deg2Rad(8.0), 3500);
	CHECK(corner.y < -3000, "slip angle + -> Fy - (%g)", corner.y);
	Vec2 both = t.Compute(0.5, Deg2Rad(8.0), 3500);
	CHECK(std::fabs(both.y) < std::fabs(corner.y) * 0.6, "wheelspin eats lateral grip %g vs %g", both.y, corner.y);
}

void TestSettles() {
	FlatWorld w;
	CarSpec spec = TestCar();
	Vehicle v = Settled(spec, w, 3.0);
	double fz = 0.0;
	int contacts = 0;
	for (int i = 0; i < 4; ++i) {
		fz += v.Wheel(i).fz;
		contacts += v.Wheel(i).contact ? 1 : 0;
	}
	CHECK(contacts == 4, "all wheels down (%d)", contacts);
	CHECK(std::fabs(fz - spec.mass * Vehicle::kGravity) < spec.mass * 0.03, "wheel loads carry the weight: %g", fz);
	CHECK(v.Speed() < 0.05, "at rest: %g", v.Speed());
	CHECK(std::fabs(v.Origin().x) < 0.02 && std::fabs(v.Origin().z) < 0.05, "doesn't creep: %g %g", v.Origin().x, v.Origin().z);
	CHECK(v.Up().y > 0.999, "level");
	// Front heavier than rear for a car with COM ahead of the middle.
	double front = v.Wheel(0).fz + v.Wheel(1).fz, rear = v.Wheel(2).fz + v.Wheel(3).fz;
	double expect_front = spec.mass * Vehicle::kGravity * (1.0 - spec.com_from_front / spec.wheelbase);
	CHECK(std::fabs(front - expect_front) < spec.mass * 0.4, "weight distribution f %g r %g (expect f %g)", front, rear, expect_front);
}

void TestAccelerates() {
	FlatWorld w;
	Vehicle v = Settled(TestCar(), w);
	v.in.throttle = 1.0;
	v.in.auto_shift = true;
	double t60 = -1.0;
	Run(12.0, v, w, [&](double t) {
		if (t60 < 0.0 && v.Speed() > 26.8) t60 = t;   // 60 mph
	});
	CHECK(t60 > 3.0 && t60 < 11.0, "0-60 mph in %.2f s", t60);
	CHECK(v.Origin().z < -100.0, "went forward (-Z): z=%g", v.Origin().z);
	CHECK(std::fabs(v.Origin().x) < 2.0, "straight: x=%g", v.Origin().x);
	CHECK(v.Gear() >= 3, "auto shifted up: gear %d", v.Gear());
	CHECK(v.Up().y > 0.99, "stays upright");
}

void TestBrakes() {
	FlatWorld w;
	Vehicle v = Settled(TestCar(), w);
	v.in.throttle = 1.0;
	v.in.auto_shift = true;
	Run(6.0, v, w);
	const double v0 = v.Speed();
	const double z0 = v.Origin().z;
	v.in.throttle = 0.0;
	v.in.brake = 1.0;
	double t = 0.0;
	while (v.Speed() > 0.5 && t < 10.0) {
		v.Step(1.0 / 60.0, w);
		t += 1.0 / 60.0;
	}
	const double dist = z0 - v.Origin().z;
	// Ideal on ~1.1 mu: v^2 / (2 mu g). Allow ABS-less inefficiency.
	const double ideal = v0 * v0 / (2.0 * 1.1 * 9.81);
	CHECK(v.Speed() < 0.5, "stopped (%g)", v.Speed());
	CHECK(dist > ideal * 0.9 && dist < ideal * 2.0, "braking distance %g from %g m/s (ideal %g)", dist, v0, ideal);
}

void TestTurnsRight() {
	FlatWorld w;
	Vehicle v = Settled(TestCar(), w);
	v.in.throttle = 0.6;
	v.in.auto_shift = true;
	Run(4.0, v, w);
	v.in.throttle = 0.25;
	v.in.steer = 0.4;
	const double x0 = v.Origin().x;
	Run(1.5, v, w);
	CHECK(v.Origin().x > x0 + 2.0, "steer + goes right: dx=%g", v.Origin().x - x0);
	CHECK(v.Forward().x > 0.2, "heading turned right: fwd.x=%g", v.Forward().x);
	CHECK(v.AngularVelocity().y < 0.0, "yaw rate clockwise from above: %g", v.AngularVelocity().y);
	CHECK(v.Wheel(1).steer > v.Wheel(0).steer, "ackermann: inner (right) wheel turns more");
}

void TestPowerOversteer() {
	FlatWorld w;
	Vehicle v = Settled(TestCar(), w);
	v.in.throttle = 0.5;
	v.in.auto_shift = false;
	Run(3.0, v, w);   // first gear ~ 12-15 m/s
	if (v.Gear() == 1) v.ShiftUp();
	Run(1.0, v, w);
	// Flick in, handbrake tap, then full throttle with counter-steer.
	double max_drift = 0.0;
	v.in.steer = 0.8;
	v.in.handbrake = 1.0;
	v.in.throttle = 1.0;
	Run(0.4, v, w, [&](double) { max_drift = std::fmax(max_drift, std::fabs(v.DriftAngleDeg())); });
	v.in.handbrake = 0.0;
	v.in.steer = -0.3;
	double sustained = 0.0;
	Run(2.0, v, w, [&](double) {
		max_drift = std::fmax(max_drift, std::fabs(v.DriftAngleDeg()));
		if (std::fabs(v.DriftAngleDeg()) > 15.0) sustained += 1.0 / 60.0;
	});
	CHECK(max_drift > 20.0, "gets sideways: max drift %g deg", max_drift);
	CHECK(sustained > 0.4, "holds a slide on power: %g s past 15 deg", sustained);
	CHECK(v.Up().y > 0.9, "doesn't roll over");
}

void TestWall() {
	FlatWorld w;
	w.has_wall = true;
	w.wall_z = -40.0;
	Vehicle v = Settled(TestCar(), w);
	v.in.throttle = 1.0;
	v.in.auto_shift = true;
	double max_impact = 0.0, deepest = 1e9;
	bool touched = false;
	Run(8.0, v, w, [&](double) {
		max_impact = std::fmax(max_impact, v.LastImpact());
		touched = touched || v.WallContact();
		// Furthest body corner toward the wall (the car may have spun).
		const Vec3 he = v.CollisionHalfExtents();
		for (int k = 0; k < 8; ++k) {
			Vec3 l((k & 1) ? he.x : -he.x, (k & 2) ? he.y : -he.y, (k & 4) ? he.z : -he.z);
			deepest = std::fmin(deepest, (v.Origin() + v.Rotation() * (v.CollisionCenterLocal() + l)).z);
		}
	});
	CHECK(touched, "hit the wall");
	CHECK(deepest > w.wall_z - 0.25, "doesn't tunnel through: deepest corner z %g", deepest);
	CHECK(max_impact > 5.0, "impact registered: %g m/s", max_impact);
	CHECK(v.Up().y > 0.9, "upright after the hit");
}

void TestGrassSlowsCar() {
	FlatWorld road, grass;
	grass.grass_x = -1.0;   // everything is grass
	CarSpec spec = TestCar();
	Vehicle a = Settled(spec, road), b = Settled(spec, grass);
	for (Vehicle* v : {&a, &b}) {
		v->in.throttle = 1.0;
		v->in.auto_shift = true;
	}
	Run(6.0, a, road);
	Run(6.0, b, grass);
	CHECK(b.Speed() < a.Speed() * 0.92, "grass slower: %g vs %g", b.Speed(), a.Speed());
	CHECK(b.OnRoadWheels() == 0 && a.OnRoadWheels() == 4, "surface tracking");
}

void TestFrameRateIndependent() {
	FlatWorld w;
	CarSpec spec = TestCar();
	Vehicle a = Settled(spec, w), b = Settled(spec, w);
	for (Vehicle* v : {&a, &b}) {
		v->in.throttle = 0.8;
		v->in.auto_shift = true;
	}
	Run(3.0, a, w, nullptr, 1.0 / 30.0);
	Run(3.0, b, w, nullptr, 1.0 / 144.0);
	const double dz = std::fabs(a.Origin().z - b.Origin().z);
	CHECK(dz < 1.5, "30 vs 144 fps differ by %g m", dz);
}

void TestFfbDirection() {
	FlatWorld w;
	Vehicle v = Settled(TestCar(), w);
	v.in.throttle = 0.5;
	v.in.auto_shift = true;
	Run(4.0, v, w);
	v.in.throttle = 0.3;
	v.in.direct_steer = true;
	v.in.steer = 0.15;
	double sum = 0.0;
	Run(0.8, v, w, [&](double) { sum += v.FfbForce(); });
	// Turning right, self-aligning torque pulls the wheel back left.
	CHECK(sum < 0.0, "aligning torque opposes steer: %g", sum);
	CHECK(v.FfbDamper() < 0.2, "light damper at speed");
}

void TestFfbParked() {
	// Stopped with the wheel turned: no tyre torque shoving the wheel, a centring spring instead.
	FlatWorld w;
	Vehicle v = Settled(TestCar(), w);
	v.in.direct_steer = true;
	v.in.steer = 0.4;
	double worst = 0.0;
	Run(1.0, v, w, [&](double) { worst = std::fmax(worst, std::fabs(v.FfbForce())); });
	CHECK(worst < 0.05, "parked steering force %g", worst);
	CHECK(v.FfbSpring() > 0.1, "parked spring %g", v.FfbSpring());
}

// A plain double wishbone (our own numbers): KPI ~6 deg, caster ~4 deg, short upper arm (camber gain in
// bump), tie rod behind the axle.
SuspGeom TestGeom(double camber_deg) {
	SuspGeom g;
	g.valid = true;
	g.car_lower_front = {0.38, -0.12, -0.16};
	g.car_lower_rear = {0.38, -0.12, 0.16};
	g.hub_lower = {0.03, -0.14, 0.0};
	g.car_upper_front = {0.22, 0.17, -0.12};
	g.car_upper_rear = {0.22, 0.17, 0.12};
	g.hub_upper = {0.06, 0.15, 0.02};
	g.car_steer = {0.38, -0.06, 0.14};
	g.hub_steer = {0.08, -0.06, 0.14};
	g.static_camber = Deg2Rad(camber_deg);
	return g;
}

CarSpec KinCar() {
	CarSpec c = TestCar();
	c.geom_f = TestGeom(-1.5);
	c.geom_r = TestGeom(-1.0);
	c.geom_r.car_steer.x = c.geom_r.hub_steer.x + 0.3;   // fixed toe link
	return c;
}

void TestKinematics() {
	KinTable kt;
	CHECK(kt.Build(TestGeom(-1.5)), "linkage solves");
	const KinSample d = kt.Sample(0.0, 0.0, false);
	CHECK(std::fabs(Rad2Deg(d.camber) + 1.5) < 0.05, "static camber %g deg", Rad2Deg(d.camber));
	CHECK(std::fabs(Rad2Deg(d.steer)) < 0.2, "no toe at design: %g deg", Rad2Deg(d.steer));
	const KinSample b = kt.Sample(0.06, 0.0, false);
	CHECK(b.camber < d.camber - Deg2Rad(0.2), "camber gain in bump: %g -> %g deg", Rad2Deg(d.camber), Rad2Deg(b.camber));
	CHECK(d.kp_axis.y > 0.98 && d.kp_axis.x > 0.0 && d.kp_axis.z > 0.0, "kingpin leans in and back");
	CHECK(kt.MaxSteer() > Deg2Rad(20.0), "steer range %g deg", Rad2Deg(kt.MaxSteer()));
	const double rack = kt.RackForSteer(Deg2Rad(15.0));
	const KinSample l = kt.Sample(0.0, rack, false), r = kt.Sample(0.0, rack, true);
	CHECK(l.steer > 0.0 && r.steer > 0.0, "both wheels steer right: %g %g", Rad2Deg(l.steer), Rad2Deg(r.steer));
	CHECK(std::fabs(0.5 * (l.steer + r.steer) - Deg2Rad(15.0)) < Deg2Rad(0.3), "average = request");
	CHECK(r.steer > l.steer, "inner (right) wheel turns more: %g vs %g", Rad2Deg(r.steer), Rad2Deg(l.steer));
	// A geometry car drives, self-aligns and pulls into countersteer.
	FlatWorld w;
	Vehicle v = Settled(KinCar(), w);
	CHECK(v.Up().y > 0.99, "kinematic car sits level");
	v.in.throttle = 0.5;
	v.in.auto_shift = true;
	Run(4.0, v, w);
	v.in.throttle = 0.3;
	v.in.direct_steer = true;
	v.in.steer = 0.15;
	double sum = 0.0;
	Run(0.8, v, w, [&](double) { sum += v.FfbForce(); });
	CHECK(sum < 0.0, "kingpin torque aligns: %g", sum);
	CHECK(std::fabs(v.SteerTorque()) > 1.0, "real column torque %g N m", v.SteerTorque());
	// Drift with the wheel held straight: the kingpin torque pulls into countersteer.
	FlatWorld w2;
	Vehicle d2 = Settled(KinCar(), w2);
	d2.in.throttle = 0.5;
	d2.in.direct_steer = true;
	Run(3.0, d2, w2);
	if (d2.Gear() == 1) d2.ShiftUp();
	Run(1.0, d2, w2);
	d2.in.steer = 0.8; d2.in.handbrake = 1.0; d2.in.throttle = 1.0;
	Run(0.4, d2, w2);
	d2.in.handbrake = 0.0; d2.in.steer = -0.3;
	Run(0.6, d2, w2);
	d2.in.steer = 0.0;
	double mean = 0.0;
	int n = 0;
	Run(1.2, d2, w2, [&](double) {
		if (std::fabs(d2.DriftAngleDeg()) < 10.0) return;
		mean += d2.FfbForce() * (d2.DriftAngleDeg() > 0 ? 1.0 : -1.0);
		++n;
	});
	CHECK(n > 30 && mean / n > 0.02, "kingpin FFB pulls into countersteer while sliding: mean %g (%d samples)", n ? mean / n : 0.0, n);
}

void TestAcSuspension() {
	CarSpec c = TestCar();
	for (CarSpec::Susp* su : {&c.susp_f, &c.susp_r}) {
		su->bumpstop_up = 0.08; su->bumpstop_dn = 0.05; su->packer_range = 0.0;
		su->bump_fast = 1500; su->rebound_fast = 3000; su->bump_thr = 0.1; su->rebound_thr = 0.1;
	}
	FlatWorld w;
	Vehicle v = Settled(c, w);
	const double load = 0.5 * c.mass * Vehicle::kGravity * (1.0 - c.com_from_front / c.wheelbase);
	const double expect = c.susp_f.bumpstop_dn + load / c.spring_f;
	CHECK(std::fabs(v.Wheel(0).compression - expect) < 0.012, "rests load/k into bump: %g (expect %g)", v.Wheel(0).compression, expect);
	// Dropped from 1 m: the damped bump stops catch it - no bottoming through, settles again.
	v.Reset(v.Origin() + Vec3(0, 1.0, 0), v.Rotation());
	double low = 1e9;
	Run(3.0, v, w, [&](double) { low = std::fmin(low, v.Origin().y); });
	CHECK(low > 0.05 && v.Up().y > 0.99, "drop caught: lowest origin %g, up %g", low, v.Up().y);
	CHECK(std::fabs(v.Wheel(0).compression - expect) < 0.012, "settles again: %g", v.Wheel(0).compression);
}

void TestDrivelineFlex() {
	auto run = [](double k, double* peak, double* settle) {
		CarSpec c = TestCar();
		c.driveline_k = k;
		c.driveline_c = 40.0;
		FlatWorld w;
		Vehicle v = Settled(c, w);
		v.in.throttle = 1.0;
		v.in.auto_shift = false;
		double pk = 0.0, late = 0.0;
		int n = 0;
		Run(4.0, v, w, [&](double t) {
			pk = std::fmax(pk, std::fabs(v.ShaftTorque()));
			if (t > 3.0) { late += std::fabs(v.ShaftTorque()); ++n; }
		});
		if (peak) *peak = pk;
		if (settle) *settle = n ? late / n : 0.0;
		return v.Speed();
	};
	const double rigid = run(0.0, nullptr, nullptr);
	double peak = 0, settle = 0;
	const double flex = run(9000.0, &peak, &settle);
	CHECK(std::isfinite(flex) && std::fabs(flex - rigid) < 0.03 * rigid, "flex accelerates like rigid: %g vs %g m/s", flex, rigid);
	CHECK(peak > settle * 1.1, "launch shunt: peak shaft torque %g vs steady %g", peak, settle);
}

void TestAero() {
	CarSpec c = TestCar();
	CarSpec::Wing wg;
	wg.pos = {0.0, 0.4, 1.9};   // behind the CoM
	wg.area = 1.0;
	wg.cl_aoa = {-10, 10};
	wg.cl = {1.0, 1.0};
	wg.cd_aoa = {-10, 10};
	wg.cd = {0.3, 0.3};
	c.wings.push_back(wg);
	auto rear_load = [&](const CarSpec& spec, double side) {
		FlatWorld w;
		Vehicle v = Settled(spec, w);
		double sum = 0.0;
		int n = 0;
		v.SetMotion(v.Forward() * 40.0 * std::cos(side) + v.Right() * 40.0 * std::sin(side), Vec3());
		Run(0.15, v, w, [&](double t) {
			if (t < 0.1) return;
			sum += v.Wheel(2).fz + v.Wheel(3).fz;
			++n;
		});
		return sum / n;
	};
	CarSpec plain = c;
	plain.wings.clear();
	const double base = rear_load(plain, 0.0), winged = rear_load(c, 0.0);
	const double sideways = rear_load(c, Deg2Rad(50.0)) - rear_load(plain, Deg2Rad(50.0));
	const double q = 0.5 * 1.225 * 40.0 * 40.0;
	CHECK(winged - base > 0.6 * q && winged - base < 1.6 * q, "rear downforce %g N (q A = %g)", winged - base, q);
	CHECK(sideways < 0.6 * (winged - base), "sideways loses downforce: %g vs %g N", sideways, winged - base);
}

void TestFfbDriftSelfSteer() {
	// Sliding with the wheel held straight, the rim pulls firmly toward countersteer.
	FlatWorld w;
	Vehicle v = Settled(TestCar(), w);
	v.in.throttle = 0.5;
	v.in.direct_steer = true;
	Run(3.0, v, w);
	if (v.Gear() == 1) v.ShiftUp();
	Run(1.0, v, w);
	v.in.steer = 0.8;
	v.in.handbrake = 1.0;
	v.in.throttle = 1.0;
	Run(0.4, v, w);
	v.in.handbrake = 0.0;
	v.in.steer = -0.3;
	Run(0.6, v, w);
	v.in.steer = 0.0;
	double weakest = 1.0;
	int samples = 0;
	Run(1.2, v, w, [&](double) {
		if (std::fabs(v.DriftAngleDeg()) < 10.0) return;
		++samples;
		// +drift: velocity right of the nose, so countersteer is to the right (+).
		weakest = std::fmin(weakest, v.FfbForce() * (v.DriftAngleDeg() > 0 ? 1.0 : -1.0));
	});
	CHECK(samples > 30, "got sideways (%d samples past 10 deg)", samples);
	// AC (owner's runs): ~0.5 into countersteer while sliding, scaled by front load.
	CHECK(weakest > 0.25, "pulls into countersteer while sliding: weakest %g", weakest);   // legacy curve FFB (no geometry)
}

// The wheel force must follow the kingpin torque the same way wherever the rim is: AC's does (ac_replay's
// wheel table, BDC Miata and RX-7), so nothing may scale it by steering angle unless the switch is on.
void TestFfbAcrossSteeringRange() {
	FlatWorld w;
	Vehicle base = Settled(KinCar(), w);
	base.in.throttle = 0.5;
	base.in.auto_shift = true;
	base.in.direct_steer = true;
	Run(4.0, base, w);
	for (const double steer : {0.02, 0.05, 0.08, 0.1, 0.2, 0.4, 0.7, 1.0}) {
		double force[2] = {0.0, 0.0};
		for (int side = 0; side < 2; ++side) {
			Vehicle v = base;
			v.in.steer = side == 0 ? steer : -steer;
			Vehicle shaped = v;
			shaped.ffb_steer_shape = true;
			Run(0.5, v, w);
			Run(0.5, shaped, w);
			const double x = v.SteerTorque() / v.ffb_torque_ref;
			const double expected = x / std::sqrt(std::sqrt(1.0 + x * x * x * x));
			force[side] = v.FfbForce();
			CHECK(std::fabs(force[side] - expected) < 0.01, "steer %+.2f: force %.3f, column torque says %.3f", v.in.steer, force[side], expected);
			const double scale = Clamp(0.25 + 1.85 * steer, 0.3, 1.0);
			CHECK(std::fabs(shaped.FfbForce() - expected * scale) < 0.01, "switch on, steer %+.2f: %.3f, want %.3f", v.in.steer, shaped.FfbForce(), expected * scale);
		}
		CHECK(std::fabs(force[0] + force[1]) < 0.02, "steer %.2f: left and right mirror: %.3f %.3f", steer, force[0], force[1]);
		CHECK(steer > 0.2 || std::fabs(force[0]) > 0.02, "steer %.2f: force reaches the rim near centre: %.3f", steer, force[0]);
	}
}

void TestFfbLightOnCentre() {
	// AC: ~0.1 at half a degree of front slip, ~0.4 at 2.5 deg - light around centre.
	FlatWorld w;
	Vehicle v = Settled(TestCar(), w);
	v.in.direct_steer = true;
	v.in.throttle = 0.5;
	v.in.auto_shift = true;
	Run(4.0, v, w);
	v.in.throttle = 0.3;
	v.in.steer = 0.01;
	Run(1.0, v, w);
	CHECK(std::fabs(v.FfbForce()) < 0.2, "near-straight steering is light: %g", v.FfbForce());
}

void TestFfbLowSpeedFade() {
	// ACC: the whole force fades in from 1 to 6 km/h; full by walking-plus pace.
	FlatWorld w;
	Vehicle v = Settled(TestCar(), w);
	Run(0.5, v, w);
	CHECK(v.FfbFade() < 0.01, "parked fade %g", v.FfbFade());
	v.in.throttle = 0.5;
	v.in.auto_shift = true;
	Run(4.0, v, w);
	CHECK(v.FfbFade() > 0.99, "fade at %g km/h: %g", v.Speed() * 3.6, v.FfbFade());
}

void TestFfbKerbRumble() {
	// Every wheel on a kerb surface: a sawtooth rumble whose rate follows speed (0.6 m stripes).
	FlatWorld w;
	w.grass_x = -1.0;   // everything is "outer"
	w.outer = Surface::Kerb;
	Vehicle v = Settled(TestCar(), w);
	v.in.throttle = 0.5;
	v.in.auto_shift = true;
	Run(3.0, v, w);
	const Vehicle::FfbVib& k = v.FfbVibration(Vehicle::kVibKerb);
	CHECK(k.amp > 0.05 && k.wave == Vehicle::FfbWave::Saw, "kerb rumble amp %g", k.amp);
	CHECK(std::fabs(k.hz - v.Speed() / 0.6) < 1.0, "kerb rate %g Hz at %g m/s", k.hz, v.Speed());
	FlatWorld road;
	Vehicle r = Settled(TestCar(), road);
	r.in.throttle = 0.5;
	r.in.auto_shift = true;
	Run(3.0, r, road);
	CHECK(r.FfbVibration(Vehicle::kVibKerb).amp == 0.0, "no kerb rumble on asphalt");
}

void TestFfbSlipBuzz() {
	// Tyre slip buzz (AC: 0.4 x (0.75 x normalised slip)^2, 19 Hz): quiet driving straight, strong sliding.
	FlatWorld w;
	Vehicle v = Settled(TestCar(), w);
	v.in.throttle = 0.4;
	v.in.auto_shift = true;
	Run(4.0, v, w);
	const double straight = v.FfbVibration(Vehicle::kVibSlip).amp;
	v.in.direct_steer = true;
	v.in.steer = 0.8;
	v.in.handbrake = 1.0;
	v.in.throttle = 1.0;
	double peak = 0.0;
	Run(0.6, v, w, [&](double) { peak = std::fmax(peak, v.FfbVibration(Vehicle::kVibSlip).amp); });
	CHECK(straight < 0.01, "straight-line slip buzz %g", straight);
	CHECK(peak > 0.03, "sliding slip buzz %g", peak);
	CHECK(std::fabs(v.FfbVibration(Vehicle::kVibSlip).hz - 19.1) < 0.1, "slip buzz %g Hz", v.FfbVibration(Vehicle::kVibSlip).hz);
}

void TestFfbGyroOffByDefault() {
	// AC's gyro is off for the owner (ENABLE_GYRO=0): steering quickly at speed must not add resistance
	// unless the gain is set; with it set the force opposes the steering motion.
	FlatWorld w;
	auto quick_turn = [&](double gain) {
		Vehicle v = Settled(TestCar(), w);
		v.ffb_fx.gyro = gain;
		v.in.direct_steer = true;
		v.in.throttle = 0.5;
		v.in.auto_shift = true;
		Run(4.0, v, w);
		v.in.throttle = 0.3;
		double sum = 0.0;
		Run(0.15, v, w, [&](double t) {
			v.in.steer = 0.3 * t / 0.15;   // steering right quickly
			sum += v.FfbForce();
		});
		return sum;
	};
	const double off = quick_turn(0.0), on = quick_turn(0.2);
	CHECK(on < off - 0.05, "gyro resists steering right: off %g on %g", off, on);
}

void TestStallRestart() {
	FlatWorld w;
	Vehicle v = Settled(TestCar(), w);
	v.in.auto_clutch = false;
	v.in.anti_stall = false;
	v.in.clutch = 0.0;   // in gear, clutch out, brakes on: stalls (anti-stall off)
	v.in.brake = 1.0;
	Run(2.0, v, w);
	CHECK(v.Rpm() < 200.0, "stalled: %g rpm", v.Rpm());
	v.in.clutch = 1.0;   // clutch in: the starter brings it back
	Run(1.0, v, w);
	CHECK(v.Rpm() > v.Spec().idle_rpm * 0.8, "restarted: %g rpm", v.Rpm());
}

// A world with one flat floor plus a fixed overlap against "another car".
class CarContactWorld : public FlatWorld {
public:
	Vec3 other_vel;
	void BodyContacts(const Vec3& center, const Mat3&, const Vec3&, std::vector<BodyContact>& out) override {
		BodyContact c;
		c.point = center + Vec3(0.8, 0, 0);
		c.normal = Vec3(-1, 0, 0);   // pushed to the left
		c.depth = 0.01;
		c.wall = false;
		c.other_vel = other_vel;
		c.other_mass = 1200.0;
		out.push_back(c);
	}
};

void TestCarContact() {
	// Side by side at the same speed: no bounce. Other car sliding into us: we get pushed.
	for (int moving = 0; moving < 2; ++moving) {
		CarContactWorld w;
		Vehicle v = Settled(TestCar(), w, 0.5);
		w.other_vel = moving ? Vec3(-4.0, 0, 0) : Vec3(0, 0, 0);
		Run(0.05, v, w);
		const double side = v.Velocity().x;
		if (moving) CHECK(side < -0.5, "car sliding into us pushes us sideways: %g m/s", side);
		else CHECK(std::fabs(side) < 0.5, "touching a stationary car barely moves us: %g m/s", side);
	}
}

void TestSetGear() {
	Vehicle v(TestCar());
	v.SetGear(3);
	CHECK(v.Gear() == 3, "gear %d", v.Gear());
	v.SetGear(-1);
	CHECK(v.Gear() == -1, "reverse");
	v.SetGear(99);
	CHECK(v.Gear() == v.GearCount(), "clamped to top gear %d", v.Gear());
	v.SetGear(0);
	CHECK(v.Gear() == 0, "neutral");
}

// Rolling at 20 m/s in `gear` with the engine on that gear's speed.
Vehicle Rolling(const CarSpec& spec, World& w, int gear) {
	Vehicle v = Settled(spec, w, 1.0);
	v.SetGear(gear, true);
	v.SetMotion(Vec3(0, 0, -20.0), Vec3());
	for (int i = 0; i < 4; ++i) v.SetWheelOmega(i, 20.0 / v.Wheel(i).radius);
	v.SetEngineRpm(20.0 / v.Wheel(2).radius * spec.gears[static_cast<size_t>(gear - 1)] * spec.final_drive * 60.0 / kTau);
	return v;
}

void TestSynchro() {
	FlatWorld w;
	const double dt = 1.0 / 240.0;
	// Clutch in, 3rd -> 2nd at 20 m/s (~1800 rpm to spin up): the synchro takes ~0.1 s.
	{
		Vehicle v = Rolling(TestCar(), w, 3);
		v.in.auto_clutch = false;
		v.in.clutch = 1.0;
		v.SelectGear(2);
		CHECK(v.Gear() == 0, "out of gear at once (%d)", v.Gear());
		double t_in = -1.0;
		Run(0.6, v, w, [&](double t) { if (t_in < 0.0 && v.Gear() == 2) t_in = t; }, dt);
		CHECK(t_in > 0.05 && t_in < 0.25, "synchro downshift took %.3f s", t_in);
		CHECK(!v.Grinding(), "no grind with the clutch in");
	}
	// Clutch out, 2nd -> 4th with ~2800 rpm mismatch: the box refuses (grind), stays neutral.
	{
		Vehicle v = Rolling(TestCar(), w, 2);
		v.in.auto_clutch = false;
		v.in.clutch = 0.0;
		v.SelectGear(4);
		Run(0.1, v, w, nullptr, dt);
		CHECK(v.Gear() == 0 && v.Grinding(), "clutchless unmatched shift refused (gear %d grind %d)", v.Gear(), v.Grinding() ? 1 : 0);
		v.in.clutch = 1.0;
		Run(0.3, v, w, nullptr, dt);
		CHECK(v.Gear() == 4 && !v.Grinding(), "goes in once the clutch is pressed (gear %d)", v.Gear());
	}
	// Clutch out but rev-matched (3rd -> 3rd's speed in 4th +- window): goes in.
	{
		CarSpec spec = TestCar();
		spec.shift_window_rpm = 1200.0;
		Vehicle v = Rolling(spec, w, 3);
		v.in.auto_clutch = false;
		v.SelectGear(4);
		Run(0.1, v, w, nullptr, dt);
		CHECK(v.Gear() == 4, "rev-matched clutchless upshift (gear %d)", v.Gear());
	}
	// Dog box: clutchless 3rd -> 4th in a few ms.
	{
		CarSpec spec = TestCar();
		spec.dog_box = true;
		Vehicle v = Rolling(spec, w, 3);
		v.in.auto_clutch = false;
		v.SelectGear(4);
		double t_in = -1.0;
		Run(0.2, v, w, [&](double t) { if (t_in < 0.0 && v.Gear() == 4) t_in = t; }, dt);
		CHECK(t_in >= 0.0 && t_in < 0.03, "dog box shift took %.3f s", t_in);
	}
}

// Clutch out, 3rd gear, braking to a stop: the anti-stall slips the clutch and the engine keeps idling.
void TestAntiStall() {
	FlatWorld w;
	Vehicle v = Rolling(TestCar(), w, 3);
	v.in.auto_clutch = false;
	v.in.clutch = 0.0;
	v.in.brake = 1.0;
	double min_rpm = 1e9;
	Run(4.0, v, w, [&](double t) { if (t > 0.5) min_rpm = std::min(min_rpm, v.Rpm()); });
	CHECK(v.Speed() < 0.5, "stopped (%.2f m/s)", v.Speed());
	CHECK(min_rpm > v.Spec().idle_rpm * 0.5, "engine kept running: min %.0f rpm", min_rpm);
}

void TestExampleSpecs() {
	const char* files[] = {"legacy_rwd.json", "outback98_stock.json", "s14_sr20_drift.json", "miata_na_drift.json"};
	for (const char* f : files) {
		std::ifstream in(std::string(DRIFT_TEST_DATA) + "/" + f);
		if (!in) {
			CHECK(false, "missing %s", f);
			continue;
		}
		std::stringstream ss;
		ss << in.rdbuf();
		CarSpec spec;
		std::string err;
		CHECK(CarSpec::FromJson(ss.str(), spec, &err), "%s: %s", f, err.c_str());
		FlatWorld w;
		Vehicle v = Settled(spec, w);
		v.in.throttle = 1.0;
		v.in.auto_shift = true;
		Run(8.0, v, w);
		CHECK(v.Speed() > 25.0 && v.Up().y > 0.99, "%s drives: %g m/s", f, v.Speed());
	}
}

}  // namespace


namespace {
struct DriftResult { double duration = 0.0, dist = 0.0, max_up = 1.0, slip_grip_max = 0.0; };
DriftResult BenchDrift(Surface surf, double entry, bool legacy = false) {
	ResetSurfaceModel();
	if (legacy) {
		SurfaceModel m = GetSurfaceModel();
		m.legacy_flat = true;
		SetSurfaceModel(m);
	}
	FlatWorld w;
	w.grass_x = -1.0;
	w.outer = surf;
	Vehicle v = Settled(TestCar(), w, 2.0);
	v.SetMotion(Vec3(0, 0, -entry), Vec3());
	for (int i = 0; i < 4; ++i) v.SetWheelOmega(i, entry / v.Wheel(i).radius);
	v.in.direct_steer = true;
	v.in.steer = 0.8;
	v.in.handbrake = 1.0;
	v.in.throttle = 1.0;
	Run(0.4, v, w);
	v.in.handbrake = 0.0;
	v.in.steer = -0.5;
	DriftResult r;
	bool started = false;
	const double dt = 1.0 / 60.0;
	const Vec3 p0 = v.Origin();
	for (int i = 0; i < 60 * 12; ++i) {
		v.Step(dt, w);
		r.max_up = std::fmin(r.max_up, v.Up().y);
		const double a = std::fabs(v.DriftAngleDeg());
		if (a > 15.0 && v.Speed() > 4.0) {
			r.duration += dt;
			started = true;
			for (int k = 0; k < 4; ++k) r.slip_grip_max = std::fmax(r.slip_grip_max, v.Wheel(k).surface_grip);
		} else if (started) {
			break;
		}
	}
	r.dist = (v.Origin() - p0).Length();
	ResetSurfaceModel();
	return r;
}

void TestSurfaceAsphaltUnchanged() {
	// Asphalt: grip at every sliding speed stays >= 90 % of its standing value, and the car behaves
	// exactly as with the old flat model.
	const double standing = SurfaceFriction(Surface::Asphalt, 0.0);
	CHECK(standing == 1.0, "asphalt standing grip %g (was 1.0)", standing);
	for (double v = 0.5; v <= 20.0; v += 0.5)
		CHECK(SurfaceFriction(Surface::Asphalt, v) >= 0.9 * standing, "asphalt at %g m/s: %g", v, SurfaceFriction(Surface::Asphalt, v));
	const DriftResult now = BenchDrift(Surface::Asphalt, 24.0, false);
	const DriftResult old = BenchDrift(Surface::Asphalt, 24.0, true);
	std::printf("  asphalt drift: %.2f s / %.1f m (old flat model %.2f s / %.1f m)\n", now.duration, now.dist, old.duration, old.dist);
	CHECK(now.duration > 1.0, "asphalt drift holds: %.2f s", now.duration);
	CHECK(std::fabs(now.duration - old.duration) < 1e-6 && std::fabs(now.dist - old.dist) < 1e-6,
	      "asphalt same as old flat model: %.3f s %.2f m vs %.3f s %.2f m", now.duration, now.dist, old.duration, old.dist);
}

void TestSurfaceCurves() {
	// Every surface has its own entry. Loose surfaces gain grip with sliding up to the dynamic value;
	// hard low-grip surfaces lose grip; road paint is very slippery.
	for (Surface s : {Surface::Dirt, Surface::Grass, Surface::Gravel, Surface::Sand, Surface::Mud}) {
		SurfaceModel m = GetSurfaceModel();
		const SurfaceTuning& t = m.surface[static_cast<int>(s)];
		CHECK(t.dynamic_friction > t.static_friction, "loose surface %d gains grip: %g -> %g", (int)s, t.static_friction, t.dynamic_friction);
		CHECK(SurfaceFriction(s, 0.0) == t.static_friction, "surface %d standing", (int)s);
		CHECK(SurfaceFriction(s, t.slip_speed) > SurfaceFriction(s, 0.0), "surface %d slide grip rises at %g m/s", (int)s, t.slip_speed);
		CHECK(SurfaceFriction(s, t.slip_speed * 4.0) == t.dynamic_friction, "surface %d reaches dynamic", (int)s);
	}
	for (Surface s : {Surface::Ice, Surface::Rock, Surface::Paint, Surface::Snow}) {
		SurfaceModel m = GetSurfaceModel();
		const SurfaceTuning& t = m.surface[static_cast<int>(s)];
		CHECK(t.dynamic_friction < t.static_friction, "hard/low-grip surface %d loses grip: %g -> %g", (int)s, t.static_friction, t.dynamic_friction);
		CHECK(SurfaceFriction(s, 5.0) < SurfaceFriction(s, 0.0), "surface %d sliding grip below standing", (int)s);
	}
	CHECK(GetSurfaceModel().surface[static_cast<int>(Surface::Paint)].static_friction <
	      0.5 * GetSurfaceModel().surface[static_cast<int>(Surface::Asphalt)].static_friction, "road paint very slippery");
	// Legacy switch: old flat multipliers and drag come back.
	SurfaceModel m = GetSurfaceModel();
	m.legacy_flat = true;
	SetSurfaceModel(m);
	CHECK(SurfaceFriction(Surface::Gravel, 0.0) == 0.55 && SurfaceFriction(Surface::Gravel, 10.0) == 0.55, "legacy gravel flat 0.55");
	CHECK(GetSurfaceInfo(Surface::Gravel).drag == 0.20, "legacy gravel drag 0.20");
	CHECK(GetSurfaceInfo(Surface::Sand).drag == 0.30, "legacy sand drag 0.30");
	ResetSurfaceModel();
}

void TestSurfaceIni() {
	// Values come from [DriftSurface] in an ini file, and the one switch restores the flat model.
	const char* path = "drift_surface_test.ini";
	{
		std::ofstream f(path);
		f << "[Other]\nGravelDynamic=9.0\n[DriftSurface]\nLegacyFlat=False\n; comment\nGravelStatic=0.40\nGravelDynamic=0.80\nGravelSlipSpeed=3.0\nTarmacStatic=0.99\n";
	}
	std::string err;
	CHECK(LoadSurfaceIni(path, &err), "load ini: %s", err.c_str());
	CHECK(std::fabs(SurfaceFriction(Surface::Gravel, 0.0) - 0.40) < 1e-9, "ini gravel static %g", SurfaceFriction(Surface::Gravel, 0.0));
	CHECK(std::fabs(SurfaceFriction(Surface::Gravel, 1.5) - 0.60) < 1e-9, "ini gravel halfway %g", SurfaceFriction(Surface::Gravel, 1.5));
	CHECK(std::fabs(SurfaceFriction(Surface::Gravel, 5.0) - 0.80) < 1e-9, "ini gravel dynamic %g", SurfaceFriction(Surface::Gravel, 5.0));
	CHECK(std::fabs(SurfaceFriction(Surface::Asphalt, 0.0) - 0.99) < 1e-9, "ini tarmac %g", SurfaceFriction(Surface::Asphalt, 0.0));
	{
		std::ofstream f(path);
		f << "[DriftSurface]\nLegacyFlat=True\n";
	}
	CHECK(LoadSurfaceIni(path, &err), "load legacy ini: %s", err.c_str());
	CHECK(GetSurfaceModel().legacy_flat, "LegacyFlat switch on");
	CHECK(SurfaceFriction(Surface::Gravel, 8.0) == 0.55, "legacy gravel after ini %g", SurfaceFriction(Surface::Gravel, 8.0));
	std::remove(path);
	ResetSurfaceModel();
}

void TestSurfaceGravelDrift() {
	// On gravel, sliding raises the surface grip above its standing value, and a drift at the same
	// entry speed lasts longer than on asphalt. No rollover on either.
	const double standing = SurfaceFriction(Surface::Gravel, 0.0);
	const double sliding = SurfaceFriction(Surface::Gravel, 4.0);
	CHECK(sliding > standing, "gravel slide grip %g > standing %g", sliding, standing);
	const DriftResult asp = BenchDrift(Surface::Asphalt, 24.0);
	const DriftResult grv = BenchDrift(Surface::Gravel, 24.0);
	std::printf("  gravel drift: %.2f s / %.1f m vs asphalt %.2f s / %.1f m\n", grv.duration, grv.dist, asp.duration, asp.dist);
	CHECK(grv.duration > 1.0, "gravel drift holds: %.2f s", grv.duration);
	CHECK(grv.slip_grip_max > standing + 0.05, "gravel drift grip rises above standing: %g > %g", grv.slip_grip_max, standing);
	CHECK(grv.duration > asp.duration, "gravel drift lasts longer than asphalt: %.2f s vs %.2f s", grv.duration, asp.duration);
	CHECK(asp.max_up > 0.9 && grv.max_up > 0.9, "no rollover: up %.3f / %.3f", asp.max_up, grv.max_up);
}

// Flat road with a kerb strip between z1 (near) and z0 (far, more negative).
class StripWorld : public FlatWorld {
public:
	double kerb_z0 = 0.0, kerb_z1 = 0.0;
	GroundHit Raycast(const Vec3& from, const Vec3& to) override {
		GroundHit h = FlatWorld::Raycast(from, to);
		if (h.hit && kerb_z1 > kerb_z0 && h.point.z <= kerb_z1 && h.point.z >= kerb_z0) h.surface = Surface::Kerb;
		return h;
	}
};

// Smooth road hump (a crest): y = hump_h * 0.5 (1 + cos(pi (z - hump_z) / hump_half)).
class HumpWorld : public FlatWorld {
public:
	double hump_z = -28.0, hump_h = 0.07, hump_half = 2.5;
	double Height(double z) const {
		const double d = (z - hump_z) / hump_half;
		return std::fabs(d) < 1.0 ? hump_h * 0.5 * (1.0 + std::cos(3.14159265358979323846 * d)) : 0.0;
	}
	double Slope(double z) const {
		const double d = (z - hump_z) / hump_half;
		if (std::fabs(d) >= 1.0) return 0.0;
		return hump_h * 0.5 * (-std::sin(3.14159265358979323846 * d)) * 3.14159265358979323846 / hump_half;
	}
	GroundHit Raycast(const Vec3& from, const Vec3& to) override {
		GroundHit h;
		// March down the ray to the first point at or below the ground surface, then bisect.
		const int n = 64;
		double t0 = 0.0, t1 = -1.0;
		auto yline = [&](double t) { return from.y + (to.y - from.y) * t; };
		auto zline = [&](double t) { return from.z + (to.z - from.z) * t; };
		for (int i = 0; i <= n; ++i) {
			const double t = static_cast<double>(i) / n;
			if (yline(t) <= Height(zline(t))) {
				t1 = t;
				t0 = static_cast<double>(i - 1) / n;
				break;
			}
		}
		if (t1 < 0.0) return h;
		for (int i = 0; i < 30; ++i) {
			const double tm = 0.5 * (t0 + t1);
			if (yline(tm) <= Height(zline(tm))) t1 = tm;
			else t0 = tm;
		}
		const double t = t1;
		h.hit = true;
		h.point = from + (to - from) * t;
		h.surface = Surface::Asphalt;
		h.normal = Vec3(0.0, 1.0, -Slope(h.point.z)).Normalized();
		return h;
	}
};

Vehicle Cruiser(const CarSpec& spec, World& w, double speed, int gear) {
	Vehicle v = Settled(spec, w, 1.0);
	v.SetGear(gear, true);
	v.SetMotion(Vec3(0, 0, -speed), Vec3());
	for (int i = 0; i < 4; ++i) v.SetWheelOmega(i, speed / v.Wheel(i).radius);
	v.SetEngineRpm(speed / v.Wheel(2).radius * spec.gears[static_cast<size_t>(gear - 1)] * spec.final_drive * 60.0 / kTau);
	return v;
}

void SetAsphaltSeams(bool on) {
	SurfaceModel m = GetSurfaceModel();
	m.surface[static_cast<int>(Surface::Asphalt)].seam_amp = on ? 0.004 : 0.0;
	SetSurfaceModel(m);
}

void TestKerbKick() {
	// Driving over a kerb strip: the footprint climbs the raised kerb profile, so the tyre load rises and
	// the physical steering torque gives one signed kick (compared against the same run on flat asphalt).
	ResetSurfaceModel();
	SetAsphaltSeams(false);
	CarSpec spec = KinCar();
	StripWorld kerb;
	kerb.kerb_z0 = -20.0;
	kerb.kerb_z1 = -18.5;
	FlatWorld flat;
	const double dt = 1.0 / 240.0;
	auto run = [&](World& w, double* fz_peak, double* force_peak) {
		Vehicle v = Cruiser(spec, w, 16.0, 3);
		v.in.direct_steer = true;
		v.in.steer = 0.04;
		v.in.throttle = 0.25;
		double pk_fz = 0.0, pk_f = 0.0;
		for (int i = 0; i < static_cast<int>(2.0 / dt); ++i) {
			v.Step(dt, w);
			const double z = v.Origin().z;
			if (z <= -17.0 && z >= -22.0) {
				pk_fz = std::fmax(pk_fz, v.Wheel(0).fz + v.Wheel(1).fz);
				pk_f = std::fmax(pk_f, std::fabs(v.FfbForce()));
			}
		}
		*fz_peak = pk_fz;
		*force_peak = pk_f;
	};
	double flat_fz = 0.0, flat_f = 0.0, kerb_fz = 0.0, kerb_f = 0.0;
	run(flat, &flat_fz, &flat_f);
	run(kerb, &kerb_fz, &kerb_f);
	double kerb_fz2 = 0.0, kerb_f2 = 0.0;
	run(kerb, &kerb_fz2, &kerb_f2);
	std::printf("  kerb: front load %.0f (flat) -> %.0f N, FFB peak %.3f (flat %.3f), repeat %.0f N / %.3f\n",
	            flat_fz, kerb_fz, kerb_f, flat_f, kerb_fz2, kerb_f2);
	CHECK(kerb_fz > flat_fz + 400.0, "kerb raises tyre load over the footprint: %.0f vs %.0f N", kerb_fz, flat_fz);
	CHECK(std::fabs(kerb_f - flat_f) > 0.01, "kerb gives a steering kick: %.3f vs %.3f", kerb_f, flat_f);
	CHECK(std::fabs(kerb_fz - kerb_fz2) < 1e-6 && std::fabs(kerb_f - kerb_f2) < 1e-6, "kerb kick repeats");
	ResetSurfaceModel();
}

void TestSeamKick() {
	// Crossing an expansion joint: the deterministic height field gives one repeatable signed kick, and none
	// away from the seam.
	CarSpec spec = KinCar();
	auto peak_at_seam = [&](bool seams) {
		ResetSurfaceModel();
		SetAsphaltSeams(seams);
		FlatWorld w;
		Vehicle v = Cruiser(spec, w, 20.0, 4);
		v.in.direct_steer = true;
		v.in.steer = 0.04;
		v.in.throttle = 0.3;
		double prev = 0.0, peak = 0.0, away = 0.0;
		const double dt = 1.0 / 240.0;
		bool have = false;
		for (int i = 0; i < static_cast<int>(1.35 / dt); ++i) {
			v.Step(dt, w);
			const double f = v.FfbForce();
			if (have) {
				const double d = f - prev;
				const double z = v.Origin().z;
				if (z < -14.5 && z > -19.0) {   // front wheels cross the joint at z = -16
					if (std::fabs(d) > std::fabs(peak)) peak = d;
				}
				if (z > -12.0) away = std::fmax(away, std::fabs(d));
			}
			prev = f;
			have = true;
		}
		ResetSurfaceModel();
		return std::pair<double, double>(peak, away);
	};
	const std::pair<double, double> on1 = peak_at_seam(true);
	const std::pair<double, double> on2 = peak_at_seam(true);
	const std::pair<double, double> off = peak_at_seam(false);
	std::printf("  seam: kick %.4f (repeat %.4f, no-seam %.4f), away %.4f\n", on1.first, on2.first, off.first, on1.second);
	CHECK(std::fabs(on1.first - off.first) > 0.004, "seam gives a steering kick: %.4f vs %.4f", on1.first, off.first);
	CHECK(std::fabs(on1.first - on2.first) < 1e-6, "seam kick repeats exactly: %.6f vs %.6f", on1.first, on2.first);
	CHECK(std::fabs(off.first) < std::fabs(on1.first) * 0.5, "no seam, no kick: %.4f", off.first);
}

void TestCoarseAsphaltSpeed() {
	// Coarse asphalt texture (mm scale) builds with speed: the suspension damper isolates faster bumps, so
	// the tyre load variation grows from low to high speed.
	ResetSurfaceModel();
	SetAsphaltSeams(false);
	CarSpec spec = TestCar();
	auto rms_load = [&](double speed) {
		FlatWorld w;
		Vehicle v = Settled(spec, w, 1.0);
		v.SetGear(0, true);   // neutral: coast at the set speed
		v.SetMotion(Vec3(0, 0, -speed), Vec3());
		for (int i = 0; i < 4; ++i) v.SetWheelOmega(i, speed / v.Wheel(i).radius);
		const double dt = 1.0 / 240.0;
		double sum = 0.0, sum2 = 0.0, vsum = 0.0;
		int n = 0;
		for (int i = 0; i < static_cast<int>(1.6 / dt); ++i) {
			v.Step(dt, w);
			if (i < static_cast<int>(0.3 / dt)) continue;
			const double fz = v.Wheel(0).fz + v.Wheel(1).fz;
			sum += fz;
			sum2 += fz * fz;
			vsum += v.Speed();
			++n;
		}
		const double mean = sum / n;
		const double rms = std::sqrt(std::fmax(0.0, sum2 / n - mean * mean));
		return std::pair<double, double>(rms, vsum / n);
	};
	const std::pair<double, double> lo = rms_load(10.0);
	const std::pair<double, double> hi = rms_load(28.0);
	std::printf("  coarse asphalt load RMS: %.0f N at %.1f m/s, %.0f N at %.1f m/s\n", lo.first, lo.second, hi.first, hi.second);
	CHECK(lo.first > 1.0, "asphalt texture excites the tyre at low speed: %.1f N RMS", lo.first);
	CHECK(hi.first > lo.first * 1.25, "asphalt texture grows with speed: %.1f vs %.1f N RMS", hi.first, lo.first);
	ResetSurfaceModel();
}

void TestFfbCrestLightens() {
	// Over a crest the tyres unload; the physical steering torque (kingpin moment) drops with the load, so
	// the rim goes light instead of being held up by a separate load cue.
	ResetSurfaceModel();
	SetAsphaltSeams(false);
	CarSpec spec = KinCar();
	HumpWorld w;
	Vehicle v = Cruiser(spec, w, 20.0, 4);
	v.in.direct_steer = true;
	v.in.steer = 0.05;
	v.in.throttle = 0.3;
	double base_fz = 0.0, base_ffb = 0.0;
	double min_fz = 1e9, ffb_at_min = 0.0;
	const double dt = 1.0 / 240.0;
	for (int i = 0; i < static_cast<int>(1.9 / dt); ++i) {
		v.Step(dt, w);
		const double z = v.Origin().z;
		const double fz = v.Wheel(0).fz + v.Wheel(1).fz;
		if (z > -18.0) {
			base_fz = fz;
			base_ffb = std::fabs(v.FfbForce());
		}
		if (z < -26.0 && z > -34.0 && fz < min_fz) {
			min_fz = fz;
			ffb_at_min = std::fabs(v.FfbForce());
		}
	}
	std::printf("  crest: front load %.0f -> %.0f N, FFB |f| %.3f -> %.3f\n", base_fz, min_fz, base_ffb, ffb_at_min);
	CHECK(min_fz < base_fz * 0.85, "crest unloads the front tyres: %.0f -> %.0f N", base_fz, min_fz);
	CHECK(ffb_at_min < base_ffb * 0.8, "steering lightens over the crest: %.3f -> %.3f", base_ffb, ffb_at_min);
	ResetSurfaceModel();
}
}  // namespace

int main() {
	struct T {
		const char* name;
		void (*fn)();
	} tests[] = {
		{"json parse", TestJsonParse},
		{"spec from json", TestSpecFromJson},
		{"tire curve", TestTireCurve},
		{"settles", TestSettles},
		{"accelerates", TestAccelerates},
		{"brakes", TestBrakes},
		{"turns right", TestTurnsRight},
		{"power oversteer", TestPowerOversteer},
		{"wall", TestWall},
		{"grass", TestGrassSlowsCar},
		{"frame rate", TestFrameRateIndependent},
		{"ffb direction", TestFfbDirection},
		{"ffb parked", TestFfbParked},
		{"ffb drift self-steer", TestFfbDriftSelfSteer},
		{"kinematics", TestKinematics},
		{"ac suspension", TestAcSuspension},
		{"driveline flex", TestDrivelineFlex},
		{"aero", TestAero},
		{"ffb across steering range", TestFfbAcrossSteeringRange},
		{"ffb light on centre", TestFfbLightOnCentre},
		{"ffb low-speed fade", TestFfbLowSpeedFade},
		{"ffb kerb rumble", TestFfbKerbRumble},
		{"ffb slip buzz", TestFfbSlipBuzz},
		{"ffb gyro off by default", TestFfbGyroOffByDefault},
		{"stall restart", TestStallRestart},
		{"car contact", TestCarContact},
		{"set gear", TestSetGear},
		{"synchro", TestSynchro},
		{"anti-stall", TestAntiStall},
		{"example specs", TestExampleSpecs},
		{"surface asphalt unchanged", TestSurfaceAsphaltUnchanged},
		{"surface curves", TestSurfaceCurves},
		{"surface ini", TestSurfaceIni},
		{"surface gravel drift", TestSurfaceGravelDrift},
		{"kerb kick", TestKerbKick},
		{"seam kick", TestSeamKick},
		{"coarse asphalt grows with speed", TestCoarseAsphaltSpeed},
		{"ffb crest lightens", TestFfbCrestLightens},
	};
	for (const T& t : tests) {
		const int before = g_failed;
		t.fn();
		std::printf("%s %s\n", g_failed == before ? "ok  " : "FAIL", t.name);
	}
	std::printf("%d checks, %d failed\n", g_checks, g_failed);
	return g_failed == 0 ? 0 : 1;
}
