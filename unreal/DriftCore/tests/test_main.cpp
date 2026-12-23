// DriftCore behaviour tests: a flat world (optionally with a wall) stands in
// for Unreal, and each test drives the car the way a player would.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "drift/AudioSynth.h"
#include "drift/CarSpec.h"
#include "drift/EngineModel.h"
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

// Flat road split by a paint/dust edge at x = edge_x; the special surface covers x > edge_x (and
// optionally z > z_edge, so it can cover a single corner tyre).
class EdgeSurfaceWorld : public FlatWorld {
public:
	double edge_x = 0.0, z_edge = -1e9;
	Surface special = Surface::Paint;
	GroundHit Raycast(const Vec3& from, const Vec3& to) override {
		GroundHit h = FlatWorld::Raycast(from, to);
		if (h.hit && h.point.x > edge_x && h.point.z > z_edge) h.surface = special;
		return h;
	}
};

void SetAsphaltSeams(bool on) {
	SurfaceModel m = GetSurfaceModel();
	m.surface[static_cast<int>(Surface::Asphalt)].seam_amp = on ? 0.004 : 0.0;
	SetSurfaceModel(m);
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
	// Stopped with the wheel turned: no tyre torque shoving the wheel. AC has only a constant force and a
	// damper effect (InputDevice::initFF), so there is no steering spring; the damper holds the rim (1 at rest).
	FlatWorld w;
	Vehicle v = Settled(TestCar(), w);
	v.in.direct_steer = true;
	v.in.steer = 0.4;
	double worst = 0.0;
	Run(1.0, v, w, [&](double) { worst = std::fmax(worst, std::fabs(v.FfbForce())); });
	CHECK(worst < 0.05, "parked steering force %g", worst);
	CHECK(v.FfbSpring() == 0.0, "AC has no spring effect: %g", v.FfbSpring());
	CHECK(v.FfbDamper() > 0.9, "parked damper %g", v.FfbDamper());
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
	v.ffb.gain = 1.0;   // the AC curve is in final_ff units at 100 % gain (the owner's AC runs at 70 %)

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

// The wheel force follows the kingpin torque linearly, times AC's measured steering drop past 0.60 of lock
// (live AC run 2026-12-22: near full countersteer AC sends ~0.27 where a plain linear map gives ~0.42).
void TestFfbAcrossSteeringRange() {
	FlatWorld w;
	Vehicle base = Settled(KinCar(), w);
	// Read the pure torque path: no min-force floor and no gyro damping (tested separately).
	base.ffb.min_force = 0.0;
	base.ffb.dynamic_damping = 0.0;
	base.in.throttle = 0.5;
	base.in.auto_shift = true;
	base.in.direct_steer = true;
	Run(4.0, base, w);
	for (const double steer : {0.02, 0.05, 0.08, 0.1, 0.2, 0.4, 0.6, 0.7, 1.0}) {
		double force[2] = {0.0, 0.0};
		for (int side = 0; side < 2; ++side) {
			Vehicle v = base;
			v.in.steer = side == 0 ? steer : -steer;
			Run(0.5, v, w);
			// AC: force is linear in the column torque, times the gain, clipped at 100 %, then the measured
			// drop from steer_fall_start (0.60) to full lock (1 - steer_fall = 0.30x).
			const double x = v.ffb.gain * v.SteerTorque() / v.ffb_torque_ref;
			const double drop = Clamp((steer - v.ffb.steer_fall_start) / (1.0 - v.ffb.steer_fall_start), 0.0, 1.0);
			const double expected = Clamp(x, -1.0, 1.0) * (1.0 - v.ffb.steer_fall * drop);
			force[side] = v.FfbForce();
			CHECK(std::fabs(force[side] - expected) < 0.01, "steer %+.2f: force %.3f, column torque shape says %.3f", v.in.steer, force[side], expected);
		}
		CHECK(std::fabs(force[0] + force[1]) < 0.02, "steer %.2f: left and right mirror: %.3f %.3f", steer, force[0], force[1]);
		CHECK(steer > 0.2 || std::fabs(force[0]) > 0.02, "steer %.2f: force reaches the rim near centre: %.3f", steer, force[0]);
	}
	// Full lock carries ~1/5 of the force the same torque gives at 0.4 of lock (measured AC drop).
	{
		Vehicle a = base, b = base;
		a.in.steer = 0.4;
		b.in.steer = 1.0;
		Run(0.5, a, w);
		Run(0.5, b, w);
		const double ra = std::fabs(a.FfbForce()) / std::fmax(1e-6, std::fabs(a.ffb.gain * a.SteerTorque() / a.ffb_torque_ref));
		const double rb = std::fabs(b.FfbForce()) / std::fmax(1e-6, std::fabs(b.ffb.gain * b.SteerTorque() / b.ffb_torque_ref));
		CHECK(std::fabs(ra - 1.0) < 0.02 && std::fabs(rb - 0.30) < 0.02, "steer drop: scale %.2f at 0.4 lock, %.2f at full lock", ra, rb);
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
	// AC sendFF / MIN_FF ramp clamp((kmh - 1) * 0.2, 0, 1): 0 parked, full by 6 km/h. AC uses it on the
	// minimum-force floor only; DriftCore also passes it to the helper for its optional deadzone lift.
	FlatWorld w;
	Vehicle v = Settled(TestCar(), w);
	Run(0.5, v, w);
	CHECK(v.FfbFade() < 0.01, "parked fade %g", v.FfbFade());
	v.in.throttle = 0.5;
	v.in.auto_shift = true;
	Run(4.0, v, w);
	CHECK(v.FfbFade() > 0.99, "fade at %g km/h: %g", v.Speed() * 3.6, v.FfbFade());
}

void TestFfbMinForceBeforeGain() {
	// AC sendFF: minimum-force floor is applied before the gain and the post-process curve. With gain 0.5 and
	// min_force 0.2 a tiny column torque must leave the wheel at 0.5 x 0.2 = 0.10, not 0.20.
	FlatWorld w;
	Vehicle base = Settled(KinCar(), w);
	base.ffb.gain = 0.5;
	base.ffb.min_force = 0.2;
	base.ffb.dynamic_damping = 0.0;
	base.ffb.road_effects = 0.0;
	base.ffb.kerb_effects = 0.0;
	base.ffb.slip_effects = 0.0;
	base.in.throttle = 0.5;
	base.in.auto_shift = true;
	base.in.direct_steer = true;
	Run(4.0, base, w);
	for (const double steer : {0.002, -0.002}) {
		Vehicle v = base;
		v.in.steer = steer;
		Run(0.5, v, w);
		const double raw = v.ffb.gain * v.SteerTorque() / v.ffb_torque_ref;
		const double expected = (raw < 0.0 ? -1.0 : 1.0) * v.ffb.gain * v.ffb.min_force;
		CHECK(std::fabs(v.FfbForce() - expected) < 0.01, "steer %+.3f: floor before gain says %.3f, got %.3f", steer, expected, v.FfbForce());
	}
}

void TestFfbNoWholeForceFade() {
	// AC has no whole-force 1 -> 6 km/h fade: at 4.32 km/h (above AC's 3 km/h low-speed gain) the column
	// torque scales with gain only, though the MIN_FF ramp (FfbFade) is 0.66 there.
	FlatWorld w;
	Vehicle v = Settled(KinCar(), w);
	v.ffb.gain = 0.5;
	v.ffb.min_force = 0.0;
	v.ffb.dynamic_damping = 0.0;
	v.ffb.road_effects = 0.0;
	v.ffb.kerb_effects = 0.0;
	v.ffb.slip_effects = 0.0;
	v.in.steer = 0.02;
	Vehicle::ExternalState s{};
	s.origin = v.Origin();
	s.rot = v.Rotation();
	s.vel = v.Forward() * 1.2;   // 4.32 km/h
	s.steer_torque = 20.0;      // N m
	s.steer_torque_ref = 100.0; // full scale
	for (int i = 0; i < 60; ++i) v.ApplyExternal(s, 1.0 / 480.0);
	const double expected = 0.5 * 20.0 / 100.0;
	CHECK(std::fabs(v.FfbFade() - (4.32 - 1.0) * 0.2) < 0.01, "ramp at 4.32 km/h: %g", v.FfbFade());
	CHECK(std::fabs(v.FfbForce() - expected) < 0.005, "low speed force %.3f, gain x torque says %.3f", v.FfbForce(), expected);
}

void TestFfbKerbRumble() {
	// Every wheel on a kerb surface: a sawtooth rumble whose rate follows speed (AC stock kerb:
	// VIBRATION_GAIN 1.0, VIBRATION_LENGTH 1.5 m; grass and sand rumble weaker at their own length).
	const SurfaceSampleInfo svk = GetSurfaceSample(Surface::Kerb);
	const SurfaceSampleInfo svg = GetSurfaceSample(Surface::Grass);
	const SurfaceSampleInfo svs = GetSurfaceSample(Surface::Sand);
	CHECK(std::fabs(svk.vib_gain - 1.0) < 1e-9 && std::fabs(svk.vib_len - 1.5) < 1e-9,
	      "kerb vibration %g / %g m", svk.vib_gain, svk.vib_len);
	CHECK(std::fabs(svg.vib_gain - 0.2) < 1e-9 && std::fabs(svg.vib_len - 0.6) < 1e-9,
	      "grass vibration %g / %g m", svg.vib_gain, svg.vib_len);
	CHECK(std::fabs(svs.vib_gain - 0.2) < 1e-9 && std::fabs(svs.vib_len - 0.3) < 1e-9,
	      "sand vibration %g / %g m", svs.vib_gain, svs.vib_len);
	CHECK(GetSurfaceSample(Surface::Asphalt).vib_gain == 0.0, "asphalt has no rumble channel");
	FlatWorld w;
	w.grass_x = -1.0;   // everything is "outer"
	w.outer = Surface::Kerb;
	Vehicle v = Settled(TestCar(), w);
	v.in.throttle = 0.5;
	v.in.auto_shift = true;
	Run(3.0, v, w);
	const Vehicle::FfbVib& k = v.FfbVibration(Vehicle::kVibKerb);
	CHECK(k.amp > 0.05 && k.wave == Vehicle::FfbWave::Saw, "kerb rumble amp %g", k.amp);
	CHECK(std::fabs(k.hz - v.Speed() / 1.5) < 1.0, "kerb rate %g Hz at %g m/s", k.hz, v.Speed());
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

void TestFfbDynamicDamping() {
	// ACC dynamic damping / AC gyro: steering quickly at speed meets gyroscopic resistance from the
	// spinning front wheels; 0 = off. It grows with speed and opposes the steering motion.
	FlatWorld w;
	auto quick_turn = [&](double damping, double speed_run) {
		Vehicle v = Settled(KinCar(), w);
		v.ffb.dynamic_damping = damping;
		v.ffb.min_force = 0.0;
		v.ffb.road_effects = 0.0;
		v.ffb.kerb_effects = 0.0;
		v.ffb.slip_effects = 0.0;
		v.in.direct_steer = true;
		v.in.throttle = 0.5;
		v.in.auto_shift = true;
		Run(speed_run, v, w);
		v.in.throttle = 0.3;
		double sum = 0.0;
		Run(0.15, v, w, [&](double t) {
			v.in.steer = 0.3 * t / 0.15;   // steering right quickly
			sum += v.FfbForce();
		});
		return sum;
	};
	const double off = quick_turn(0.0, 4.0), on = quick_turn(0.52, 4.0);
	const double slow = quick_turn(0.52, 2.0);
	std::printf("  dynamic damping: off %.3f, 0.52 at 4 s %.3f, at 2 s %.3f\n", off, on, slow);
	CHECK(on < off - 0.05, "dynamic damping resists steering right: off %g on %g", off, on);
	CHECK(on < slow - 0.01, "dynamic damping grows with speed: %g at 4 s vs %g at 2 s", on, slow);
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
	{
		// Benchmark the surface curves themselves: no rubber laid or swept during the run.
		SurfaceModel m = GetSurfaceModel();
		m.rubber_rate = 0.0;
		m.marble_rate = 0.0;
		m.marble_clear_rate = 0.0;
		if (legacy) m.legacy_flat = true;
		SetSurfaceModel(m);
	}
	ResetRubberField();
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

void TestSurfaceDegradation() {
	// DR2 degraded-surface scaling (surface materials bumpsmagnitude/wavelength_degraded_scale): at
	// degradation 1 the loose gravel family doubles its bump amplitude and shortens the wavelength to
	// 0.9. Grip, drag and hard surfaces do not change; degradation 0 is the fresh surface.
	ResetSurfaceModel();
	const SurfaceModel fresh_model = GetSurfaceModel();
	CHECK(fresh_model.degradation == 0.0, "degradation off by default: %g", fresh_model.degradation);
	const SurfaceSampleInfo fresh = GetSurfaceSample(Surface::Gravel);
	const double grip0 = SurfaceContactGrip(MakeSurfaceContact(Surface::Gravel), 4.0);
	const Vec3 p(0.0, 0.0, 3.7);
	const double h0 = SurfaceHeightOffset(Surface::Gravel, p);
	SurfaceModel m = fresh_model;
	m.degradation = 1.0;
	SetSurfaceModel(m);
	const SurfaceSampleInfo worn = GetSurfaceSample(Surface::Gravel);
	CHECK(std::fabs(worn.roughness - fresh.roughness * 2.0) < 1e-12, "degraded gravel roughness x2: %.4f -> %.4f", fresh.roughness,
	      worn.roughness);
	const SurfaceTuning& t = GetSurfaceModel().surface[static_cast<int>(Surface::Gravel)];
	const double amp = t.bump_amp * 2.0, wave = t.bump_wave * 0.9;
	const double k = 6.283185307179586 / wave;
	const double expect = amp * (0.55 * std::sin(k * p.z) + 0.30 * std::sin(k * 1.7 * p.z + 1.3) + 0.15 * std::sin(k * 2.3 * p.z + 2.7));
	const double h1 = SurfaceHeightOffset(Surface::Gravel, p);
	CHECK(std::fabs(h1 - expect) < 1e-9, "degraded height uses amp x2 and wave x0.9: %.6f vs %.6f (fresh %.6f)", h1, expect, h0);
	CHECK(std::fabs(h1 - h0) > 1e-6, "degraded height differs from fresh: %.6f vs %.6f", h1, h0);
	CHECK(GetSurfaceSample(Surface::Asphalt).roughness == fresh_model.surface[static_cast<int>(Surface::Asphalt)].bump_amp,
	      "asphalt roughness unchanged by degradation");
	CHECK(SurfaceContactGrip(MakeSurfaceContact(Surface::Gravel), 4.0) == grip0, "degradation keeps gravel grip: %g",
	      SurfaceContactGrip(MakeSurfaceContact(Surface::Gravel), 4.0));
	// Halfway: the scales interpolate linearly.
	m.degradation = 0.5;
	SetSurfaceModel(m);
	CHECK(std::fabs(GetSurfaceSample(Surface::Gravel).roughness - fresh.roughness * 1.5) < 1e-12, "half degradation: roughness x1.5 %g",
	      GetSurfaceSample(Surface::Gravel).roughness);
	// INI keys: Degradation (global) and <Surface>DegradedAmp / <Surface>DegradedWave.
	ResetSurfaceModel();
	const char* path = "drift_surface_deg_test.ini";
	{
		std::ofstream f(path);
		f << "[Other]\nDegradation=0.9\n[DriftSurface]\nDegradation=0.5\nGravelDegradedAmp=3.0\nGravelDegradedWave=0.8\n";
	}
	std::string err;
	CHECK(LoadSurfaceIni(path, &err), "load degrade ini: %s", err.c_str());
	std::remove(path);
	CHECK(std::fabs(GetSurfaceModel().degradation - 0.5) < 1e-9, "ini degradation %g", GetSurfaceModel().degradation);
	CHECK(std::fabs(GetSurfaceSample(Surface::Gravel).roughness - fresh.roughness * 2.0) < 1e-9,
	      "ini gravel degraded amp 3.0 at 0.5: %.4f", GetSurfaceSample(Surface::Gravel).roughness);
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

void TestSurfaceFootprintEdge() {
	// A paint edge under the tyre: the footprint grid blends grip progressively across the width; there is
	// no jump from asphalt to paint at the centre point.
	ResetSurfaceModel();
	EdgeSurfaceWorld w;
	w.edge_x = 0.0;
	w.special = Surface::Paint;
	const Vec3 up(0, 1, 0), fwd(0, 0, -1), right(1, 0, 0);
	auto contact_at = [&](double cx) {
		FootprintGrid grid;
		SampleFootprint(w, Vec3(cx, 1.0, 0.0), up, fwd, right, 0.115, 0.31, 2.0, grid);
		return ContactFromFootprint(grid);
	};
	const SurfaceContact c0 = contact_at(-0.20);
	const SurfaceContact c1 = contact_at(-0.08);
	const SurfaceContact c2 = contact_at(0.0);
	const SurfaceContact c3 = contact_at(0.08);
	const SurfaceContact c4 = contact_at(0.20);
	const double paint_grip = GetSurfaceSample(Surface::Paint).grip;
	std::printf("  footprint edge grip: %.3f %.3f %.3f %.3f %.3f (asphalt 1, paint %.2f)\n", c0.grip, c1.grip, c2.grip, c3.grip,
	            c4.grip, paint_grip);
	CHECK(std::fabs(c0.grip - 1.0) < 1e-9, "outside the edge: full asphalt grip %.3f", c0.grip);
	CHECK(std::fabs(c4.grip - paint_grip) < 1e-9, "fully on paint: paint grip %.3f", c4.grip);
	CHECK(c1.grip < c0.grip && c2.grip < c1.grip && c3.grip < c2.grip && c4.grip < c3.grip,
	      "edge crossing is progressive across the tyre width: %.3f %.3f %.3f %.3f %.3f", c0.grip, c1.grip, c2.grip, c3.grip, c4.grip);
	CHECK(c2.grip > paint_grip + 0.15 && c2.grip < 0.95, "centre on the edge is a real blend: %.3f", c2.grip);
	const int pi = static_cast<int>(Surface::Paint);
	CHECK(std::fabs(c2.weights[static_cast<size_t>(pi)] / 15.0 - 0.4) < 1e-9, "centre on edge: 40%% paint weight %.3f",
	      c2.weights[static_cast<size_t>(pi)] / 15.0);
}

void TestSurfaceOneTirePaint() {
	// One tyre (rear right) on a paint patch: only that wheel's contact grip drops; the others stay asphalt.
	ResetSurfaceModel();
	SetAsphaltSeams(false);
	CarSpec spec = TestCar();
	spec.track_f = 1.20;
	spec.track_r = 1.80;   // front right footprint ends at 0.715, rear right starts at 0.785
	EdgeSurfaceWorld w;
	w.edge_x = 0.75;   // only the rear right wheel is fully past the edge
	w.special = Surface::Paint;
	Vehicle v = Settled(spec, w, 1.5);
	const double paint_grip = GetSurfaceSample(Surface::Paint).grip;
	CHECK(v.Wheel(3).contact && v.Wheel(3).contact_sample.grip < paint_grip + 0.05,
	      "rear right on paint: grip %.3f (paint %.3f)", v.Wheel(3).contact_sample.grip, paint_grip);
	for (int i = 0; i < 3; ++i)
		CHECK(v.Wheel(i).contact_sample.grip > 0.95, "wheel %d still asphalt: grip %.3f", i, v.Wheel(i).contact_sample.grip);
	CHECK(v.Wheel(3).contact_sample.road > 0.99 && v.Wheel(3).contact_sample.drag == 0.0,
	      "paint is still road, with no drag: road %.2f drag %.2f", v.Wheel(3).contact_sample.road, v.Wheel(3).contact_sample.drag);
	ResetSurfaceModel();
}

void TestSurfaceOneTireDustDrag() {
	// One tyre (rear right) on dust whose grip is set equal to asphalt: the car still slows down more,
	// because the dust drag is a separate contact input applied once along the tyre's forward axis.
	ResetSurfaceModel();
	SetAsphaltSeams(false);
	{
		SurfaceModel m = GetSurfaceModel();
		SurfaceTuning& d = m.surface[static_cast<int>(Surface::Dust)];
		d.static_friction = d.dynamic_friction = 1.0;   // same grip as asphalt
		d.drag = 0.25;
		d.bump_amp = 0.0;
		SetSurfaceModel(m);
	}
	CarSpec spec = TestCar();
	spec.track_f = 1.20;
	spec.track_r = 1.80;   // front right footprint ends at 0.715, rear right starts at 0.785
	EdgeSurfaceWorld w;
	w.edge_x = 0.75;   // only the rear right wheel is fully on the dust strip (it runs the whole way along z)
	w.special = Surface::Dust;
	auto coast = [&](double drag) {
		SurfaceModel m = GetSurfaceModel();
		m.surface[static_cast<int>(Surface::Dust)].drag = drag;
		SetSurfaceModel(m);
		Vehicle v = Settled(spec, w, 1.0);
		v.SetGear(0, true);
		v.SetMotion(Vec3(0, 0, -20.0), Vec3());
		for (int i = 0; i < 4; ++i) v.SetWheelOmega(i, 20.0 / v.Wheel(i).radius);
		Run(1.5, v, w);
		return v;
	};
	Vehicle with = coast(0.25);
	Vehicle without = coast(0.0);
	std::printf("  one tyre on dust: drag %.2f m/s vs no drag %.2f m/s after 1.5 s (contact drag %.2f, grip %.2f)\n",
	            with.Speed(), without.Speed(), with.Wheel(3).contact_sample.drag, with.Wheel(3).contact_sample.grip);
	CHECK(with.Wheel(3).contact_sample.drag > 0.2 && with.Wheel(0).contact_sample.drag == 0.0,
	      "only the dust tyre carries drag: %.2f vs %.2f", with.Wheel(3).contact_sample.drag, with.Wheel(0).contact_sample.drag);
	CHECK(with.Wheel(3).contact_sample.grip > 0.95, "dust tyre keeps its grip: %.3f", with.Wheel(3).contact_sample.grip);
	CHECK(without.Speed() - with.Speed() > 0.5, "dust drag slows the car on its own: %.2f vs %.2f m/s", with.Speed(), without.Speed());
	ResetSurfaceModel();
}

void TestRoughPavingKeepsGrip() {
	// Rough paving: same grip curve as asphalt, but a much coarser contact roughness. The coarse texture
	// raises the tyre load variation (bump) and the FFB road vibration while the grip stays at 1.0.
	ResetSurfaceModel();
	SetAsphaltSeams(false);
	{
		SurfaceModel m = GetSurfaceModel();
		m.surface[static_cast<int>(Surface::Paving)].seam_amp = 0.0;   // isolate the texture roughness
		SetSurfaceModel(m);
	}
	const SurfaceSampleInfo asp = GetSurfaceSample(Surface::Asphalt);
	const SurfaceSampleInfo pav = GetSurfaceSample(Surface::Paving);
	CHECK(pav.grip == asp.grip && pav.dynamic_grip == asp.dynamic_grip, "paving keeps asphalt grip: %g/%g vs %g/%g", pav.grip,
	      pav.dynamic_grip, asp.grip, asp.dynamic_grip);
	CHECK(pav.roughness > asp.roughness * 2.0, "paving is rougher: %.4f vs %.4f m", pav.roughness, asp.roughness);
	CHECK(pav.drag == 0.0, "paving has no drag: %g", pav.drag);
	auto run = [&](Surface surf, double& rms, double& ffb_amp, double& grip) {
		FlatWorld w;
		if (surf != Surface::Asphalt) { w.grass_x = -1.0; w.outer = surf; }
		Vehicle v = Settled(TestCar(), w, 1.0);
		v.SetGear(0, true);
		v.SetMotion(Vec3(0, 0, -20.0), Vec3());
		for (int i = 0; i < 4; ++i) v.SetWheelOmega(i, 20.0 / v.Wheel(i).radius);
		const double dt = 1.0 / 240.0;
		double sum = 0.0, sum2 = 0.0, gsum = 0.0, ffb = 0.0;
		int n = 0;
		for (int i = 0; i < static_cast<int>(1.5 / dt); ++i) {
			v.Step(dt, w);
			if (i < static_cast<int>(0.3 / dt)) continue;
			const double fz = v.Wheel(0).fz + v.Wheel(1).fz;
			sum += fz;
			sum2 += fz * fz;
			gsum += v.Wheel(0).surface_grip;
			ffb = std::fmax(ffb, v.FfbVibration(Vehicle::kVibRoad).amp);
			++n;
		}
		const double mean = sum / n;
		rms = std::sqrt(std::fmax(0.0, sum2 / n - mean * mean));
		ffb_amp = ffb;
		grip = gsum / n;
	};
	double rms_a = 0, ffb_a = 0, grip_a = 0, rms_p = 0, ffb_p = 0, grip_p = 0;
	run(Surface::Asphalt, rms_a, ffb_a, grip_a);
	run(Surface::Paving, rms_p, ffb_p, grip_p);
	std::printf("  rough paving: load RMS %.0f vs %.0f N, FFB road %.3f vs %.3f, grip %.3f vs %.3f\n", rms_p, rms_a, ffb_p, ffb_a,
	            grip_p, grip_a);
	CHECK(std::fabs(grip_p - grip_a) < 0.02 && grip_p > 0.97, "rough paving keeps grip: %.3f vs asphalt %.3f", grip_p, grip_a);
	CHECK(rms_p > rms_a * 1.5, "rough paving feels coarse in the bump: %.0f vs %.0f N RMS", rms_p, rms_a);
	CHECK(ffb_p > ffb_a * 1.5 && ffb_p > 0.02, "rough paving raises FFB road vibration: %.3f vs %.3f", ffb_p, ffb_a);
	ResetSurfaceModel();
}

void TestExternalContactSampleFfb() {
	// The external (Chrono) path feeds the same contact sample into the vehicle: kerb share, roughness and
	// loose share drive the same FFB channels as the native footprint path.
	ResetSurfaceModel();
	CarSpec spec = TestCar();
	Vehicle v(spec);
	v.Reset(Vec3(0, (spec.radius_f + spec.radius_r) * 0.5 + 0.05, 0), Mat3::Identity());
	Vehicle::ExternalState s;
	s.origin = Vec3(0, 0.35, 0);
	s.rot = Mat3::Identity();
	s.vel = Vec3(0, 0, -10.0);   // moving, so the FFB fade/vibration speed gate is open
	s.wheel[0].center_local = Vec3(-0.7, 0.0, -1.2);
	s.wheel[1].center_local = Vec3(0.7, 0.0, -1.2);
	for (int i = 0; i < 4; ++i) {
		s.wheel[i].contact = true;
		s.wheel[i].point = Vec3(i % 2 ? 0.7 : -0.7, 0.0, 1.2);
		s.wheel[i].fz = 3000.0;
		s.wheel[i].has_contact = true;
		s.wheel[i].contact_sample = MakeSurfaceContact(Surface::Asphalt);
	}
	SurfaceContact kerb = MakeSurfaceContact(Surface::Kerb);
	s.wheel[0].contact_sample = kerb;
	v.ApplyExternal(s, 1.0 / 60.0);
	CHECK(std::fabs(v.Wheel(0).contact_sample.kerb - 1.0) < 1e-9, "external kerb share copied: %.2f", v.Wheel(0).contact_sample.kerb);
	CHECK(v.FfbVibration(Vehicle::kVibKerb).amp > 0.02, "external kerb sample drives kerb rumble: %.3f", v.FfbVibration(Vehicle::kVibKerb).amp);
	s.wheel[0].contact_sample = MakeSurfaceContact(Surface::Dust);
	v.ApplyExternal(s, 1.0 / 60.0);
	CHECK(std::fabs(v.Wheel(0).contact_sample.drag - GetSurfaceSample(Surface::Dust).drag) < 1e-9,
	      "external dust drag copied: %.3f", v.Wheel(0).contact_sample.drag);
	CHECK(v.Wheel(0).contact_sample.loose > 0.99, "external dust loose share copied: %.2f", v.Wheel(0).contact_sample.loose);
	ResetSurfaceModel();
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

void TestKerbKick() {
	// (The min-force floor is turned off below so the peak is the physical kerb torque, not the floor.)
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
		v.ffb.min_force = 0.0;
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
		v.ffb.min_force = 0.0;   // deadzone floor off: the kick is the physical torque change, not the floor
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
				if (z < -3.0 && z > -12.0) away = std::fmax(away, std::fabs(d));   // settled cruise before the seam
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
	// Linear AC/ACC force: road texture gives a small frame-to-frame step; the seam must stand out of it.
	CHECK(std::fabs(on1.first) > std::fabs(off.first) * 1.5, "seam kick stands out from road noise: %.4f vs %.4f", on1.first, off.first);
}

void TestRubberBuildsFromSliding() {
	// Sliding tyres lay embedded rubber under the contact patch (the racing line) and throw loose
	// marbles beside the slide. The field persists, stays local, lifts grip on the line and lowers it
	// on the marbles; a rolling tyre sweeps marble clumps off its own footprint.
	ResetSurfaceModel();
	ResetRubberField();
	SetAsphaltSeams(false);
	FlatWorld w;
	Vehicle v = Settled(TestCar(), w, 1.0);
	v.in.direct_steer = true;
	v.in.steer = 0.55;
	v.in.throttle = 1.0;
	v.in.auto_shift = true;
	Run(8.0, v, w);
	const RubberFieldStats st = GetRubberFieldStats();
	std::printf("  rubber field after 8 s donuts: %zu cells, max rubber %.2f, max marbles %.2f, sums %.2f / %.2f\n", st.cells,
	            st.max_rubber, st.max_marbles, st.sum_rubber, st.sum_marbles);
	CHECK(st.cells > 20, "sliding tyres wrote the field: %zu cells", st.cells);
	CHECK(st.max_rubber > 0.1, "rubber builds on the line: max %.2f", st.max_rubber);
	CHECK(st.max_marbles > 0.02 && st.sum_marbles > 0.05, "marbles build off line: max %.2f sum %.2f", st.max_marbles, st.sum_marbles);
	CHECK(RubberAt(Vec3(200.0, 0.0, 200.0)) == 0.0 && MarblesAt(Vec3(200.0, 0.0, 200.0)) == 0.0, "field is local to where the tyres slid");

	std::vector<RubberCellSample> cells;
	RubberFieldCells(cells);
	RubberCellSample best_r, best_m;
	for (const RubberCellSample& c : cells) {
		if (c.rubber > best_r.rubber) best_r = c;
		if (c.marbles > best_m.marbles) best_m = c;
	}
	const SurfaceModel& sm = GetSurfaceModel();
	const Vec3 up(0, 1, 0), fwd(0, 0, -1), right(1, 0, 0);
	auto contact_at = [&](const RubberCellSample& c) {
		const double x = (c.ix + 0.5) * kRubberCellSize, z = (c.iz + 0.5) * kRubberCellSize;
		FootprintGrid g;
		SampleFootprint(w, Vec3(x, 1.0, z), up, fwd, right, 0.115, 0.31, 2.0, g);
		return ContactFromFootprint(g);
	};
	const SurfaceContact cr = contact_at(best_r);
	const double grip_r = SurfaceContactGrip(cr, 4.0);
	const SurfaceContact cm = contact_at(best_m);
	const double grip_m = SurfaceContactGrip(cm, 4.0);
	std::printf("  built line contact: rubber %.2f marbles %.2f grip %.3f | marble contact: rubber %.2f marbles %.2f grip %.3f\n",
	            cr.rubber, cr.marbles, grip_r, cm.rubber, cm.marbles, grip_m);
	CHECK(grip_r > 1.0 + 0.5 * sm.rubber_grip_gain * best_r.rubber, "rubbered line has more grip: %.3f (rubber %.2f)", grip_r, best_r.rubber);
	CHECK(grip_m < 1.0 - 0.5 * sm.marble_grip_loss * best_m.marbles, "marble zone has less grip: %.3f (marbles %.2f)", grip_m, best_m.marbles);

	// Sweeping: a rolling tyre removes loose marbles from the cells under its footprint, rubber stays.
	const Vec3 mp((best_m.ix + 0.5) * kRubberCellSize, 0.0, (best_m.iz + 0.5) * kRubberCellSize);
	const double m0 = MarblesAt(mp), r0 = RubberAt(mp);
	for (int i = 0; i < 120; ++i) SweepMarbles(mp, 0.01);
	CHECK(MarblesAt(mp) < m0 * 0.6, "tyre sweep clears marbles: %.2f -> %.2f", m0, MarblesAt(mp));
	CHECK(std::fabs(RubberAt(mp) - r0) < 1e-9, "sweeping leaves the rubber film: %.2f", RubberAt(mp));
	ResetSurfaceModel();
	ResetRubberField();
}

void TestRubberLineVsMarbles() {
	// Same car, same manoeuvre, three fixed surfaces: clean asphalt, a fully rubbered racing line and a
	// full marble zone. Braking distance, cornering grip and the kingpin FFB all differ.
	ResetSurfaceModel();
	ResetRubberField();
	SetAsphaltSeams(false);
	{
		SurfaceModel m = GetSurfaceModel();
		m.rubber_rate = 0.0; m.marble_rate = 0.0; m.marble_clear_rate = 0.0;   // hold the seeded field fixed
		SetSurfaceModel(m);
	}
	const SurfaceModel& sm = GetSurfaceModel();
	auto seed_strip = [&](double rubber, double marbles) {
		ResetRubberField();
		const int x0 = static_cast<int>(std::floor(-1.5 / kRubberCellSize));
		const int x1 = static_cast<int>(std::floor(1.5 / kRubberCellSize));
		const int z0 = static_cast<int>(std::floor(-75.0 / kRubberCellSize));
		const int z1 = static_cast<int>(std::floor(3.0 / kRubberCellSize));
		for (int ix = x0; ix <= x1; ++ix)
			for (int iz = z0; iz <= z1; ++iz) SetRubberCell(ix, iz, rubber, marbles);
	};
	auto grip_at = [&](double x, double z) {
		FlatWorld w;
		const Vec3 up(0, 1, 0), fwd(0, 0, -1), right(1, 0, 0);
		FootprintGrid g;
		SampleFootprint(w, Vec3(x, 1.0, z), up, fwd, right, 0.115, 0.31, 2.0, g);
		const SurfaceContact c = ContactFromFootprint(g);
		return SurfaceContactGrip(c, 4.0);
	};
	// Contact grip numbers at the centre of a seeded cell (footprint stays inside one cell).
	const double px = 0.5 * kRubberCellSize, pz = -10.5 * kRubberCellSize;
	seed_strip(0.0, 0.0);
	const double g_clean = grip_at(px, pz);
	seed_strip(1.0, 0.0);
	const double g_rubber = grip_at(px, pz);
	seed_strip(0.0, 1.0);
	const double g_marble = grip_at(px, pz);
	std::printf("  contact grip at 4 m/s slip: clean %.3f, rubber line %.3f, marbles %.3f\n", g_clean, g_rubber, g_marble);
	CHECK(std::fabs(g_clean - 1.0) < 1e-6, "clean asphalt grip 1.0: %.3f", g_clean);
	CHECK(std::fabs(g_rubber - (1.0 + sm.rubber_grip_gain)) < 1e-6, "rubber line adds %.0f%% grip: %.3f", sm.rubber_grip_gain * 100.0, g_rubber);
	CHECK(std::fabs(g_marble - (1.0 - sm.marble_grip_loss)) < 1e-6, "marbles lose %.0f%% grip: %.3f", sm.marble_grip_loss * 100.0, g_marble);

	auto brake = [&]() {
		FlatWorld w;
		CarSpec spec = TestCar();
		spec.brake_torque = 12000.0;   // strong enough to lock: the tyres' grip sets the stop
		Vehicle v = Settled(spec, w, 1.0);
		v.SetGear(0, true);   // neutral: straight-line braking grip only
		v.SetMotion(Vec3(0, 0, -25.0), Vec3());
		for (int i = 0; i < 4; ++i) v.SetWheelOmega(i, 25.0 / v.Wheel(i).radius);
		v.in.brake = 1.0;
		const double z0 = v.Origin().z;
		double t = 0.0;
		double peak_grip = 0.0;
		while (v.Speed() > 0.5 && t < 10.0) {
			v.Step(1.0 / 60.0, w);
			t += 1.0 / 60.0;
			peak_grip = std::fmax(peak_grip, v.Wheel(0).surface_grip);
		}
		(void)peak_grip;
		return z0 - v.Origin().z;
	};
	seed_strip(0.0, 0.0);
	const double d_clean = brake();
	seed_strip(1.0, 0.0);
	const double d_rubber = brake();
	seed_strip(0.0, 1.0);
	const double d_marble = brake();
	std::printf("  braking from 25 m/s: clean %.2f m, rubber line %.2f m, marbles %.2f m\n", d_clean, d_rubber, d_marble);
	CHECK(d_rubber < d_clean - 0.5, "rubber line stops shorter: %.2f vs %.2f m", d_rubber, d_clean);
	CHECK(d_marble > d_clean + 0.5, "marbles make it stop longer: %.2f vs %.2f m", d_marble, d_clean);

	// Cornering: the kingpin steering torque (FFB) follows the same grip change.
	auto corner_ffb = [&](double rubber, double marbles) {
		ResetRubberField();
		for (int ix = -60; ix <= 60; ++ix)
			for (int iz = -90; iz <= 40; ++iz) SetRubberCell(ix, iz, rubber, marbles);
		FlatWorld w;
		Vehicle v = Cruiser(KinCar(), w, 18.0, 3);
		v.in.direct_steer = true;
		v.in.steer = 0.35;
		v.in.throttle = 0.3;
		double peak = 0.0;
		const double dt = 1.0 / 60.0;
		for (int i = 0; i < 90; ++i) {
			v.Step(dt, w);
			peak = std::fmax(peak, std::fabs(v.SteerTorque()));
		}
		return peak;
	};
	const double f_clean = corner_ffb(0.0, 0.0);
	const double f_rubber = corner_ffb(1.0, 0.0);
	const double f_marble = corner_ffb(0.0, 1.0);
	std::printf("  cornering column torque: clean %.1f N m, rubber line %.1f N m, marbles %.1f N m\n", f_clean, f_rubber, f_marble);
	CHECK(f_rubber > f_clean * 1.02, "rubber line raises the FFB torque: %.1f vs %.1f N m", f_rubber, f_clean);
	CHECK(f_marble < f_clean * 0.95, "marbles lower the FFB torque: %.1f vs %.1f N m", f_marble, f_clean);

	// The legacy flat model ignores the rubber layer, as before.
	{
		SurfaceModel m = GetSurfaceModel();
		m.legacy_flat = true;
		SetSurfaceModel(m);
		seed_strip(1.0, 0.0);
		CHECK(std::fabs(grip_at(px, pz) - 1.0) < 1e-9, "legacy flat ignores rubber: %.3f", grip_at(px, pz));
		ResetSurfaceModel();
	}
	ResetRubberField();
	ResetSurfaceModel();
}

void TestRubberIni() {
	const char* path = "drift_rubber_test.ini";
	{
		std::ofstream f(path);
		f << "[DriftSurface]\nRubberGrip=0.12\nMarbleGrip=0.40\nRubberRate=0.20\nRubberRefSlip=6.0\nRubberSlipMin=0.3\n"
		     "RubberLoadRef=2000\nMarbleRate=0.50\nMarbleSlipMin=0.9\nMarbleClear=2.5\n";
	}
	std::string err;
	CHECK(LoadSurfaceIni(path, &err), "load rubber ini: %s", err.c_str());
	const SurfaceModel& m = GetSurfaceModel();
	CHECK(std::fabs(m.rubber_grip_gain - 0.12) < 1e-9 && std::fabs(m.marble_grip_loss - 0.40) < 1e-9, "ini gains: %.2f / %.2f",
	      m.rubber_grip_gain, m.marble_grip_loss);
	CHECK(std::fabs(m.rubber_rate - 0.20) < 1e-9 && std::fabs(m.rubber_ref_slip - 6.0) < 1e-9 && std::fabs(m.rubber_slip_min - 0.3) < 1e-9,
	      "ini rubber rates: %.2f %.2f %.2f", m.rubber_rate, m.rubber_ref_slip, m.rubber_slip_min);
	CHECK(std::fabs(m.marble_rate - 0.50) < 1e-9 && std::fabs(m.marble_slip_min - 0.9) < 1e-9 && std::fabs(m.marble_clear_rate - 2.5) < 1e-9,
	      "ini marble rates: %.2f %.2f %.2f", m.marble_rate, m.marble_slip_min, m.marble_clear_rate);
	std::remove(path);
	ResetSurfaceModel();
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

void TestFfbAcAccSettings() {
	// AC / ACC force chain in DriftCore: same setting names and ranges, defaults for the G920.
	{
		Vehicle v(TestCar());
		// Defaults = owner's OG AC: gain 0.90, no min-force floor (AC MIN_FF 0), gyro off, filter 4 %,
		// road/kerb/slip/ABS 0.5/0.2/0.09/0.21, torque ref 99 N m at gain 0.9 (= AC T/110), steer drop 0.8 past 0.6.
		CHECK(std::fabs(v.ffb.gain - 0.90) < 1e-9 && v.ffb.min_force == 0.0 && v.ffb.dynamic_damping == 0.0, "defaults gain %.2f min force %.2f damping %.2f",
		      v.ffb.gain, v.ffb.min_force, v.ffb.dynamic_damping);
		CHECK(std::fabs(v.ffb.filter - 0.04) < 1e-9 && std::fabs(v.ffb_torque_ref - 99.0) < 1e-9, "defaults filter %.2f ref %.0f N m", v.ffb.filter, v.ffb_torque_ref);
		CHECK(std::fabs(v.ffb.kerb_effects - 0.20) < 1e-9 && std::fabs(v.ffb.slip_effects - 0.09) < 1e-9 && std::fabs(v.ffb.abs_effects - 0.21) < 1e-9,
		      "defaults kerb %.2f slip %.2f abs %.2f", v.ffb.kerb_effects, v.ffb.slip_effects, v.ffb.abs_effects);
		CHECK(std::fabs(v.ffb.low_speed_kmh - 3.0) < 1e-9 && std::fabs(v.ffb.low_speed_min - 0.24) < 1e-9 && v.ffb.gamma == 1.0,
		      "defaults low speed %.0f km/h x%.2f, gamma %.1f", v.ffb.low_speed_kmh, v.ffb.low_speed_min, v.ffb.gamma);
		CHECK(std::fabs(v.ffb.steer_fall - 0.70) < 1e-9 && std::fabs(v.ffb.steer_fall_start - 0.60) < 1e-9, "defaults steer drop %.2f past %.2f lock",
		      v.ffb.steer_fall, v.ffb.steer_fall_start);
	}
	FlatWorld w;
	auto base = [](Vehicle& v) {
		v.ffb.min_force = 0.0;
		v.ffb.dynamic_damping = 0.0;
		v.ffb.road_effects = 0.0;
		v.ffb.kerb_effects = 0.0;
		v.ffb.slip_effects = 0.0;
	};
	auto cruise = [&](const std::function<void(Vehicle&)>& setup) {
		Vehicle v = Settled(KinCar(), w);
		setup(v);
		v.in.throttle = 0.5;
		v.in.auto_shift = true;
		v.in.direct_steer = true;
		Run(4.0, v, w);
		v.in.throttle = 0.3;
		v.in.steer = 0.12;
		Run(0.8, v, w);
		return v;
	};
	// Gain scales the force only; the physics torque stays the same.
	Vehicle va = cruise([&](Vehicle& v) { base(v); v.ffb.gain = 0.45; });
	Vehicle vb = cruise([&](Vehicle& v) { base(v); v.ffb.gain = 0.90; });
	const double ratio = std::fabs(va.FfbForce()) > 1e-6 ? vb.FfbForce() / va.FfbForce() : 0.0;
	CHECK(std::fabs(ratio - 2.0) < 0.05, "gain doubles the force: %.3f vs %.3f (x%.2f)", vb.FfbForce(), va.FfbForce(), ratio);
	CHECK(std::fabs(vb.SteerTorque() - va.SteerTorque()) < 0.05, "gain leaves physics alone: %.2f vs %.2f N m", vb.SteerTorque(), va.SteerTorque());
	// Linear in the column torque (AC/ACC), hard clip at 100 %.
	const double want_lin = vb.ffb.gain * vb.SteerTorque() / vb.ffb_torque_ref;
	CHECK(std::fabs(vb.FfbForce() - Clamp(want_lin, -1.0, 1.0)) < 0.01, "force linear in column torque: %.3f vs %.3f", vb.FfbForce(), want_lin);
	std::printf("  ffb: torque %.2f N m -> force %.3f (gain %.2f, ref %.0f N m)\n", vb.SteerTorque(), vb.FfbForce(), vb.ffb.gain, vb.ffb_torque_ref);
	// With the AC default (min force 0) a tiny torque gives a tiny force; setting a floor lifts it (ACC style).
	{
		auto tiny = [&](double min_force) {
			Vehicle v = Settled(KinCar(), w);
			base(v);
			v.ffb.gain = 0.90;
			v.ffb.min_force = min_force;
			v.in.direct_steer = true;
			v.in.throttle = 0.5;
			v.in.auto_shift = true;
			Run(4.0, v, w);
			v.in.steer = 0.004;
			Run(1.0, v, w);
			return std::fabs(v.FfbForce());
		};
		const double ac_style = tiny(0.0), floored = tiny(0.13);
		std::printf("  small steer force: min force 0 -> %.3f, 0.13 -> %.3f\n", ac_style, floored);
		CHECK(ac_style < 0.05, "no floor (AC MIN_FF 0): small force stays small: %.3f", ac_style);
		// AC sendFF: the floor is applied before the 0.90 gain, so 0.13 -> 0.117.
		CHECK(std::fabs(floored - 0.90 * 0.13) < 0.005, "min-force floor 0.13 before gain lifts it: %.3f", floored);
	}
	// LUT post-process (AC ff_post_process.ini, g920.lut format): |x| -> value, sign kept.
	{
		const char* path = "drift_ffb_test.lut";
		{
			std::ofstream f(path);
			f << "0|0\n1|0.5\n";
		}
		Vehicle probe = Settled(KinCar(), w);
		CHECK(probe.LoadFfbLut(path) && probe.FfbLutSize() == 2, "LUT loads: %d points", static_cast<int>(probe.FfbLutSize()));
		Vehicle lv = cruise([&](Vehicle& v) { base(v); v.LoadFfbLut(path); });
		const double x = lv.ffb.gain * lv.SteerTorque() / lv.ffb_torque_ref;
		CHECK(std::fabs(std::fabs(lv.FfbForce()) - std::fabs(0.5 * x)) < 0.005, "LUT halves the force: %.3f vs %.3f", lv.FfbForce(), 0.5 * x);
		Vehicle bad = Settled(KinCar(), w);
		CHECK(!bad.LoadFfbLut("no_such_ffb.lut") && bad.FfbLutSize() == 0, "missing LUT is rejected, gamma stays");
		std::remove(path);
	}
	// Gamma post-process (ff_post_process TYPE=GAMMA): |x|^gamma, sign kept.
	{
		Vehicle gv = cruise([&](Vehicle& v) { base(v); v.ffb.gamma = 0.5; });
		const double x = gv.ffb.gain * gv.SteerTorque() / gv.ffb_torque_ref;
		const double want = (x < 0.0 ? -1.0 : 1.0) * std::sqrt(std::fabs(x));
		CHECK(std::fabs(gv.FfbForce() - want) < 0.01, "gamma 0.5 gives square root: %.3f vs %.3f", gv.FfbForce(), want);
	}
	// FILTER_FF: a high filter makes the force lag a quick steering input.
	{
		auto quick = [&](double filter) {
			Vehicle v = Settled(KinCar(), w);
			base(v);
			v.ffb.filter = filter;
			v.in.direct_steer = true;
			v.in.throttle = 0.5;
			v.in.auto_shift = true;
			Run(4.0, v, w);
			double sum = 0.0;
			Run(0.1, v, w, [&](double t) {
				v.in.steer = 0.2 * t / 0.1;
				sum += std::fabs(v.FfbForce());
			});
			return sum;
		};
		const double raw = quick(0.0), smoothed = quick(0.7);
		std::printf("  filter: quick steer sum raw %.3f, filter 0.7 %.3f\n", raw, smoothed);
		CHECK(smoothed < raw * 0.95, "filter slows the force response: %.3f vs %.3f", smoothed, raw);
	}
}

void TestFfbCrestLightens() {
	// Over a crest the tyres unload; the physical steering torque (kingpin moment) drops with the load, so
	// the rim goes light instead of being held up by a separate load cue.
	ResetSurfaceModel();
	SetAsphaltSeams(false);
	CarSpec spec = KinCar();
	HumpWorld w;
	Vehicle v = Cruiser(spec, w, 20.0, 4);
	// Min-force floor off: this checks the physical torque lightening, not the G920 deadzone lift.
	v.ffb.min_force = 0.0;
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

// --- Engine model + sound synthesis -----------------------------------------------

double Goertzel(const std::vector<float>& X, int StartFrame, int Frames, double Fs, double Freq)
{
	const double W = 2.0 * 3.14159265358979323846 * Freq / Fs;
	const double Coeff = 2.0 * std::cos(W);
	double S1 = 0.0, S2 = 0.0;
	for (int I = 0; I < Frames; ++I) {
		const double S0 = static_cast<double>(X[static_cast<size_t>(2 * (StartFrame + I))]) + Coeff * S1 - S2;
		S2 = S1;
		S1 = S0;
	}
	return S1 * S1 + S2 * S2 - Coeff * S1 * S2;
}

void TestEngineModel()
{
	CarSpec Car;
	std::string Err;
	CHECK(CarSpec::FromJson("{\"cylinders\": 8, \"turbo\": true}", Car, &Err), "parses engine fields: %s", Err.c_str());
	CHECK(Car.cylinders == 8 && Car.turbo, "car spec engine fields: %d cyl turbo=%d", Car.cylinders, static_cast<int>(Car.turbo));

	EngineSpec Spec;
	Spec.cylinders = 4;
	Spec.firing_order[0] = 1; Spec.firing_order[1] = 3; Spec.firing_order[2] = 4; Spec.firing_order[3] = 2;
	Spec.displacement_l = 2.0;
	Spec.limiter_rpm = 7500.0;
	EngineModel M;
	M.Configure(Spec);
	CHECK(M.Spec().cylinders == 4, "model config: %d cylinders", M.Spec().cylinders);

	// Firing order 1-3-4-2 (0-based 0,2,3,1) and 720 degree spacing at 3000 rpm.
	EngineInputs Cruise{3000.0, 1.0, 1.0, 0.0, false};
	const double Dt = (120.0 / 3000.0) / 400.0;
	M.Reset();
	std::vector<int> Seq;
	int PrevSlot = -1;
	for (int I = 0; I < 800; ++I) {
		M.Advance(Dt, Cruise);
		const EngineOutput& O = M.Output();
		if (O.firing_slot != PrevSlot) {
			PrevSlot = O.firing_slot;
			Seq.push_back(O.firing_cylinder);
		}
	}
	bool OrderOk = Seq.size() >= 8;
	const int Want[4] = {0, 2, 3, 1};
	for (int I = 0; I < 8 && OrderOk; ++I) {
		if (Seq[static_cast<size_t>(I)] != Want[I % 4]) OrderOk = false;
	}
	CHECK(OrderOk, "firing order follows 1-3-4-2: size %d first %d %d %d %d", static_cast<int>(Seq.size()),
		Seq.size() > 0 ? Seq[0] : -1, Seq.size() > 1 ? Seq[1] : -1, Seq.size() > 2 ? Seq[2] : -1, Seq.size() > 3 ? Seq[3] : -1);
	CHECK(std::fabs(M.Output().firing_hz - 100.0) < 0.5, "firing frequency at 3000 rpm: %.2f Hz", M.Output().firing_hz);

	EngineInputs Redline{7500.0, 1.0, 1.0, 1.0, false};
	M.Reset();
	M.Advance(0.004, Redline);
	CHECK(std::fabs(M.Output().firing_hz - 250.0) < 0.01, "firing frequency at 7500 rpm: %.2f Hz (expect 250)", M.Output().firing_hz);
	CHECK(std::fabs(M.Output().cycle_phase - 0.25) < 0.01, "crank advances 720 deg cycle at 7500 rpm: phase %.4f", M.Output().cycle_phase);

	// Sweep one cycle and record collector/pulse/torque extremes.
	auto Sweep = [&](const EngineInputs& In, double& PkColl, double& PkCyl, double& TqMin, double& TqMax, double& MeanTq, double& A4) {
		EngineInputs Hold = In;
		Hold.rpm = 3000.0;
		M.Reset();
		const double Cycle = 120.0 / Hold.rpm;
		PkColl = PkCyl = 0.0; TqMin = 1e9; TqMax = -1e9;
		for (int I = 0; I < 720; ++I) {
			M.Advance(Cycle / 720.0, Hold);
			const EngineOutput& O = M.Output();
			PkColl = std::max(PkColl, O.collector_pulse);
			for (int C = 0; C < 4; ++C) PkCyl = std::max(PkCyl, O.cylinder_pulse[C]);
			TqMin = std::min(TqMin, O.torque);
			TqMax = std::max(TqMax, O.torque);
		}
		M.UpdateHarmonics(Hold, 12);
		MeanTq = M.Output().mean_torque;
		A4 = M.Output().harmonic_amp[4];
	};

	double IdleColl, IdleCyl, IdleMin, IdleMax, IdleMean, IdleA4;
	double FullColl, FullCyl, FullMin, FullMax, FullMean, FullA4;
	double BoostColl, BoostCyl, BoostMin, BoostMax, BoostMean, BoostA4;
	double CutColl, CutCyl, CutMin, CutMax, CutMean, CutA4;
	double NaColl, NaCyl, NaMin, NaMax, NaMean, NaA4;
	Sweep(EngineInputs{900.0, 0.05, 0.05, 0.0, false}, IdleColl, IdleCyl, IdleMin, IdleMax, IdleMean, IdleA4);
	Sweep(EngineInputs{3000.0, 1.0, 1.0, 0.8, false}, FullColl, FullCyl, FullMin, FullMax, FullMean, FullA4);
	Sweep(EngineInputs{3000.0, 1.0, 1.0, 0.0, false}, NaColl, NaCyl, NaMin, NaMax, NaMean, NaA4);
	Sweep(EngineInputs{3000.0, 1.0, 1.0, 1.5, false}, BoostColl, BoostCyl, BoostMin, BoostMax, BoostMean, BoostA4);
	Sweep(EngineInputs{3000.0, 1.0, 1.0, 0.8, true}, CutColl, CutCyl, CutMin, CutMax, CutMean, CutA4);

	std::printf("  engine: idle pulse %.2f torque %.0f | WOT+0.8bar pulse %.2f torque %.0f ripple %.0f..%.0f | cut pulse %.2f torque %.0f\n",
		IdleColl, IdleMean, FullColl, FullMean, FullMin, FullMax, CutColl, CutMean);
	CHECK(FullColl > IdleColl * 2.0, "load raises exhaust pulses: idle %.3f -> WOT %.3f", IdleColl, FullColl);
	CHECK(FullCyl > IdleCyl * 1.2, "per-cylinder pulse rises with load: %.3f -> %.3f", IdleCyl, FullCyl);
	CHECK(BoostColl > NaColl * 1.2, "boost raises exhaust pulses: %.3f -> %.3f", NaColl, BoostColl);
	CHECK(CutColl < FullColl * 0.3, "fuel cut drops exhaust pulses: %.3f -> %.3f", FullColl, CutColl);
	CHECK(FullMean > IdleMean && FullMean > 20.0, "mean crank torque rises with load: idle %.1f -> WOT %.1f N m", IdleMean, FullMean);
	CHECK(FullMax - FullMin > 50.0, "crank torque waveform has firing ripple: %.0f..%.0f N m", FullMin, FullMax);
	CHECK(CutMean < FullMean * 0.3, "fuel cut kills torque: %.1f -> %.1f N m", FullMean, CutMean);

	// Main harmonic orders: k = 4 (firing order for 4 cylinders) dominates at WOT.
	M.UpdateHarmonics(EngineInputs{3000.0, 1.0, 1.0, 0.8, false}, 12);
	const EngineOutput& O = M.Output();
	int Best = 1;
	for (int K = 2; K <= 12; ++K) if (O.harmonic_amp[K] > O.harmonic_amp[Best]) Best = K;
	std::printf("  harmonics: order 4 %.3f, order 8 %.3f, order 1 %.3f, strongest order %d\n",
		O.harmonic_amp[4], O.harmonic_amp[8], O.harmonic_amp[1], Best);
	CHECK(O.harmonic_amp[4] > 0.05, "firing order 4 is present: %.3f", O.harmonic_amp[4]);
	CHECK(O.harmonic_amp[4] > O.harmonic_amp[1] * 2.0 && O.harmonic_amp[4] > O.harmonic_amp[2] * 2.0, "firing order dominates low orders: %.3f vs %.3f / %.3f", O.harmonic_amp[4], O.harmonic_amp[1], O.harmonic_amp[2]);
	CHECK(Best == 4, "strongest harmonic order is the firing order (got %d)", Best);
	const double FullA4Ref = O.harmonic_amp[4];
	M.UpdateHarmonics(EngineInputs{3000.0, 1.0, 1.0, 0.8, true}, 12);
	CHECK(M.Output().harmonic_amp[4] < FullA4Ref * 0.3, "fuel cut drops firing harmonic: %.3f -> %.3f", FullA4Ref, M.Output().harmonic_amp[4]);
}

void TestAudioSynth()
{
	constexpr int Fs = 48000;
	drift::AudioConfig C;
	drift::AudioParams P;
	P.Rpm = 900.f;
	P.Throttle = 0.05f;
	P.Load = 0.05f;
	P.Gear = 1;
	P.Cylinders = 4;
	P.bTurbo = true;
	for (int W = 0; W < 4; ++W) {
		P.Wheels[W].Load = 3500.f;
		P.Wheels[W].bOnRoad = true;
		P.Wheels[W].Pan = (W % 2 == 0) ? -1.f : 1.f;
	}

	// Idle render: finite, audible, within range.
	drift::AudioRenderer R;
	R.Init(Fs);
	const int Frames = Fs * 2;
	std::vector<float> Buf(static_cast<size_t>(Frames) * 2);
	R.Render(P, C, Buf.data(), Frames, 2);
	double Sum = 0.0, Peak = 0.0;
	bool Finite = true;
	for (float X : Buf) {
		Finite = Finite && std::isfinite(X);
		Sum += static_cast<double>(X) * X;
		Peak = std::max(Peak, std::fabs(static_cast<double>(X)));
	}
	const double Rms = std::sqrt(Sum / Buf.size());
	CHECK(Finite, "audio buffer is finite (no NaN/Inf)");
	CHECK(Rms > 0.01 && Rms < 0.7, "idle audio RMS sane: %.3f", Rms);
	CHECK(Peak > 0.05 && Peak <= 1.0, "idle audio peak sane: %.3f", Peak);

	// Steady tone follows the model's firing frequency: 3000 rpm -> 100 Hz, 6000 rpm -> 200 Hz.
	auto ToneBuf = [&](float Rpm, float Boost) {
		drift::AudioRenderer R2;
		R2.Init(Fs);
		drift::AudioParams P2 = P;
		P2.Rpm = Rpm;
		P2.Throttle = 1.f;
		P2.Load = 1.f;
		P2.BoostBar = Boost;
		P2.Gear = 3;
		P2.SpeedMs = 20.f;
		for (int W = 0; W < 4; ++W) P2.Wheels[W].Load = 0.f;
		std::vector<float> B(static_cast<size_t>(Fs / 2) * 2);
		R2.Render(P2, C, B.data(), Fs / 4, 2);             // warm-up 0.25 s
		R2.Render(P2, C, B.data(), Fs / 2, 2);             // 0.5 s analysis window
		return B;
	};
	const std::vector<float> B3000 = ToneBuf(3000.f, 0.5f);
	const std::vector<float> B6000 = ToneBuf(6000.f, 0.5f);
	const double E100_3000 = Goertzel(B3000, 0, Fs / 2, Fs, 100.0);
	const double E200_3000 = Goertzel(B3000, 0, Fs / 2, Fs, 200.0);
	const double E100_6000 = Goertzel(B6000, 0, Fs / 2, Fs, 100.0);
	const double E200_6000 = Goertzel(B6000, 0, Fs / 2, Fs, 200.0);
	std::printf("  tone energy 100 Hz: 3000 rpm %.3g vs 6000 rpm %.3g | 200 Hz: 3000 rpm %.3g vs 6000 rpm %.3g\n",
		E100_3000, E100_6000, E200_3000, E200_6000);
	CHECK(E100_3000 > E100_6000 * 2.0, "100 Hz firing tone stronger at 3000 rpm");
	CHECK(E200_6000 > E200_3000 * 2.0, "200 Hz firing tone stronger at 6000 rpm");

	// Limiter bounce and overrun crackle stay finite and audible.
	drift::AudioRenderer RL;
	RL.Init(Fs);
	drift::AudioParams PL = P;
	PL.Rpm = 7900.f;
	PL.Throttle = 1.f;
	PL.Load = 1.f;
	PL.BoostBar = 1.f;
	PL.Gear = 3;
	PL.SpeedMs = 30.f;
	PL.bLimiter = true;
	for (int W = 0; W < 4; ++W) PL.Wheels[W].Load = 0.f;
	std::vector<float> BL(static_cast<size_t>(Fs) * 4);
	RL.Render(PL, C, BL.data(), Fs, 2);
	PL.bLimiter = false;
	PL.Rpm = 5000.f;
	PL.Throttle = 0.f;
	PL.Load = -0.8f;
	RL.Render(PL, C, BL.data() + static_cast<size_t>(Fs) * 2, Fs, 2);
	double LimSum = 0.0, LimPeak = 0.0;
	bool LimFinite = true;
	for (float X : BL) {
		LimFinite = LimFinite && std::isfinite(X);
		LimSum += static_cast<double>(X) * X;
		LimPeak = std::max(LimPeak, std::fabs(static_cast<double>(X)));
	}
	const double LimRms = std::sqrt(LimSum / BL.size());
	CHECK(LimFinite, "limiter/overrun audio is finite");
	CHECK(LimRms > 0.01 && LimPeak <= 1.0, "limiter/overrun audio RMS %.3f peak %.3f", LimRms, LimPeak);

	// Model follows the car's cylinder count.
	drift::AudioRenderer R8;
	R8.Init(Fs);
	drift::AudioParams P8 = P;
	P8.Cylinders = 8;
	P8.Rpm = 3000.f;
	P8.Throttle = 1.f;
	P8.Load = 1.f;
	std::vector<float> B8(static_cast<size_t>(Fs / 4) * 2);
	R8.Render(P8, C, B8.data(), Fs / 4, 2);
	CHECK(R8.Model().Spec().cylinders == 8, "renderer configures 8-cylinder model: %d", R8.Model().Spec().cylinders);

	// CPU cost: one core rendering 4 s of 48 kHz stereo at WOT 5000 rpm.
	drift::AudioRenderer RC;
	RC.Init(Fs);
	drift::AudioParams PW = P;
	PW.Rpm = 5000.f;
	PW.Throttle = 1.f;
	PW.Load = 1.f;
	PW.BoostBar = 1.f;
	PW.Gear = 3;
	PW.SpeedMs = 25.f;
	PW.Wheels[0].SlipRatio = 0.2f;
	PW.Wheels[1].SlipRatio = 0.2f;
	const int CpuSeconds = 4;
	const int CpuFrames = Fs * CpuSeconds;
	std::vector<float> CpuBuf(static_cast<size_t>(CpuFrames) * 2);
	const auto T0 = std::chrono::steady_clock::now();
	RC.Render(PW, C, CpuBuf.data(), CpuFrames, 2);
	const auto T1 = std::chrono::steady_clock::now();
	const double WallMs = std::chrono::duration<double, std::milli>(T1 - T0).count();
	const double CorePct = 100.0 * (WallMs / 1000.0) / CpuSeconds;
	std::printf("  audio CPU: %.1f ms for %d s stereo 48 kHz = %.2f%% of one core (real-time factor %.0fx)\n",
		WallMs, CpuSeconds, CorePct, (CpuSeconds * 1000.0) / WallMs);
	CHECK(CorePct < 50.0, "audio synthesis is cheaper than real time: %.2f%% of one core", CorePct);
}

std::vector<int> FiringSequence(EngineModel& M, double Rpm, int Cycles)
{
	EngineInputs In{Rpm, 1.0, 1.0, 0.0, false};
	M.Reset();
	M.Advance(0.0, In);
	std::vector<int> Seq;
	int Prev = -1;
	const int Steps = Cycles * 400;
	const double Dt = (120.0 / Rpm) * static_cast<double>(Cycles) / Steps;
	for (int I = 0; I < Steps; ++I) {
		M.Advance(Dt, In);
		const EngineOutput& O = M.Output();
		if (O.firing_slot != Prev) {
			Prev = O.firing_slot;
			Seq.push_back(O.firing_cylinder);
		}
	}
	return Seq;
}

void TestAcEngineData()
{
	// Defaults: Miata-style 4-cylinder, 1-3-4-2, 7500 rpm model redline.
	CarSpec Def;
	EngineSpec DefEng;
	CHECK(Def.cylinders == 4 && Def.firing_order == std::vector<int>({1, 3, 4, 2}), "default car spec: 4-cyl 1-3-4-2 (got %d, %d entries)", Def.cylinders, static_cast<int>(Def.firing_order.size()));
	CHECK(DefEng.cylinders == 4 && DefEng.firing_order[0] == 1 && DefEng.firing_order[3] == 2 && DefEng.limiter_rpm == 7500.0 && DefEng.displacement_l == 2.0,
		"default engine spec: 4-cyl 1-3-4-2, 7500 rpm, 2.0 L");

	// 6-cylinder from AC fields (cylinders, firing order, limiter, idle, displacement).
	std::string Err;
	CarSpec I6;
	const char* Json6 = "{\"cylinders\":6,\"firing_order\":[1,5,3,6,2,4],\"limiter_rpm\":7000,\"idle_rpm\":800,\"displacement_l\":3.0,\"turbo\":false}";
	CHECK(CarSpec::FromJson(Json6, I6, &Err), "parse 6-cyl car: %s", Err.c_str());
	CHECK(I6.cylinders == 6 && I6.firing_order == std::vector<int>({1, 5, 3, 6, 2, 4}), "6-cyl firing order parsed: %d entries", static_cast<int>(I6.firing_order.size()));
	CHECK(I6.limiter_rpm == 7000.0 && I6.idle_rpm == 800.0 && std::fabs(I6.displacement_l - 3.0) < 1e-6 && !I6.turbo, "6-cyl limiter/idle/displacement");

	EngineSpec S6;
	S6.cylinders = I6.cylinders;
	S6.displacement_l = I6.displacement_l;
	S6.idle_rpm = I6.idle_rpm;
	S6.limiter_rpm = I6.limiter_rpm;
	S6.turbo = I6.turbo;
	for (size_t I = 0; I < I6.firing_order.size() && I < static_cast<size_t>(kMaxCylinders); ++I) S6.firing_order[I] = I6.firing_order[I];
	EngineModel M6;
	M6.Configure(S6);
	const std::vector<int> Seq6 = FiringSequence(M6, 6000.0, 2);
	const int Want6[6] = {0, 4, 2, 5, 1, 3};   // 1-5-3-6-2-4
	bool Ok6 = Seq6.size() >= 12;
	for (int I = 0; I < 12 && Ok6; ++I) if (Seq6[static_cast<size_t>(I)] != Want6[I % 6]) Ok6 = false;
	CHECK(Ok6, "6-cyl model fires 1-5-3-6-2-4 (got %d entries, first %d %d %d %d %d %d)", static_cast<int>(Seq6.size()),
		Seq6.size() > 0 ? Seq6[0] : -1, Seq6.size() > 1 ? Seq6[1] : -1, Seq6.size() > 2 ? Seq6[2] : -1,
		Seq6.size() > 3 ? Seq6[3] : -1, Seq6.size() > 4 ? Seq6[4] : -1, Seq6.size() > 5 ? Seq6[5] : -1);
	M6.Advance(0.001, EngineInputs{6000.0, 1.0, 1.0, 0.0, false});
	CHECK(std::fabs(M6.Output().firing_hz - 300.0) < 0.1, "6-cyl firing frequency at 6000 rpm: %.1f Hz (expect 300)", M6.Output().firing_hz);
	M6.UpdateHarmonics(EngineInputs{6000.0, 1.0, 1.0, 0.8, false}, 12);
	int Best6 = 1;
	for (int K = 2; K <= 12; ++K) if (M6.Output().harmonic_amp[K] > M6.Output().harmonic_amp[Best6]) Best6 = K;
	CHECK(Best6 == 6 && M6.Output().harmonic_amp[6] > 0.05, "6-cyl firing harmonic is order 6: strongest %d, amp %.3f", Best6, M6.Output().harmonic_amp[6]);

	// 8-cylinder with bore/stroke instead of explicit displacement.
	CarSpec V8;
	const char* Json8 = "{\"cylinders\":8,\"firing_order\":[1,8,4,3,6,5,7,2],\"bore_mm\":101.6,\"stroke_mm\":88.4,\"limiter_rpm\":6500,\"idle_rpm\":750}";
	CHECK(CarSpec::FromJson(Json8, V8, &Err), "parse 8-cyl car: %s", Err.c_str());
	CHECK(V8.cylinders == 8 && V8.firing_order == std::vector<int>({1, 8, 4, 3, 6, 5, 7, 2}), "8-cyl firing order parsed: %d entries", static_cast<int>(V8.firing_order.size()));
	CHECK(std::fabs(V8.displacement_l - 5.732) < 0.02, "8-cyl displacement from bore/stroke: %.3f L (expect ~5.73)", V8.displacement_l);
	EngineSpec S8;
	S8.cylinders = V8.cylinders;
	S8.displacement_l = V8.displacement_l;
	S8.idle_rpm = V8.idle_rpm;
	S8.limiter_rpm = V8.limiter_rpm;
	for (size_t I = 0; I < V8.firing_order.size() && I < static_cast<size_t>(kMaxCylinders); ++I) S8.firing_order[I] = V8.firing_order[I];
	EngineModel M8;
	M8.Configure(S8);
	const std::vector<int> Seq8 = FiringSequence(M8, 6000.0, 2);
	const int Want8[8] = {0, 7, 3, 2, 5, 4, 6, 1};   // 1-8-4-3-6-5-7-2
	bool Ok8 = Seq8.size() >= 16;
	for (int I = 0; I < 16 && Ok8; ++I) if (Seq8[static_cast<size_t>(I)] != Want8[I % 8]) Ok8 = false;
	CHECK(Ok8, "8-cyl model fires 1-8-4-3-6-5-7-2 (got %d entries, first %d %d %d %d)", static_cast<int>(Seq8.size()),
		Seq8.size() > 0 ? Seq8[0] : -1, Seq8.size() > 1 ? Seq8[1] : -1, Seq8.size() > 2 ? Seq8[2] : -1, Seq8.size() > 3 ? Seq8[3] : -1);
	M8.Advance(0.001, EngineInputs{6000.0, 1.0, 1.0, 0.0, false});
	CHECK(std::fabs(M8.Output().firing_hz - 400.0) < 0.1, "8-cyl firing frequency at 6000 rpm: %.1f Hz (expect 400)", M8.Output().firing_hz);
	M8.UpdateHarmonics(EngineInputs{6000.0, 1.0, 1.0, 0.8, false}, 16);
	int Best8 = 1;
	for (int K = 2; K <= 16; ++K) if (M8.Output().harmonic_amp[K] > M8.Output().harmonic_amp[Best8]) Best8 = K;
	CHECK(Best8 == 8 && M8.Output().harmonic_amp[8] > 0.05, "8-cyl firing harmonic is order 8: strongest %d, amp %.3f", Best8, M8.Output().harmonic_amp[8]);

	// Invalid/missing order falls back safely.
	CarSpec Fallback;
	CHECK(CarSpec::FromJson("{\"cylinders\":6,\"firing_order\":[1,1,2,3,4,5]}", Fallback, &Err), "parse fallback order: %s", Err.c_str());
	CHECK(Fallback.firing_order == std::vector<int>({1, 2, 3, 4, 5, 6}), "invalid firing order falls back to even 1..N");

	// Turbo 6-cylinder: car spec -> audio params -> renderer model, boost is audible.
	CarSpec Turbo;
	const char* JsonTurbo = "{\"cylinders\":6,\"firing_order\":[1,5,3,6,2,4],\"displacement_l\":3.0,\"idle_rpm\":800,\"limiter_rpm\":7000,\"turbo\":true,\"boost_stock\":0.8,\"boost_target\":0.8}";
	CHECK(CarSpec::FromJson(JsonTurbo, Turbo, &Err), "parse turbo car: %s", Err.c_str());
	CHECK(Turbo.turbo && std::fabs(Turbo.boost_target - 0.8) < 1e-6, "turbo car boost target: %.2f bar", Turbo.boost_target);
	drift::AudioConfig C;
	drift::AudioParams P;
	P.Rpm = 4500.f; P.Throttle = 1.f; P.Load = 1.f; P.Gear = 3; P.SpeedMs = 25.f;
	P.Cylinders = Turbo.cylinders; P.bTurbo = Turbo.turbo;
	P.DisplacementL = static_cast<float>(Turbo.displacement_l);
	P.IdleRpm = static_cast<float>(Turbo.idle_rpm);
	P.LimiterRpm = static_cast<float>(Turbo.limiter_rpm);
	for (size_t I = 0; I < Turbo.firing_order.size() && I < static_cast<size_t>(kMaxCylinders); ++I) P.FiringOrder[I] = Turbo.firing_order[I];
	for (int W = 0; W < 4; ++W) P.Wheels[W].Load = 0.f;
	auto RenderRms = [&](float Boost) {
		drift::AudioRenderer R;
		R.Init(48000);
		drift::AudioParams Q = P;
		Q.BoostBar = Boost;
		std::vector<float> B(static_cast<size_t>(24000) * 2);
		R.Render(Q, C, B.data(), 24000, 2);
		double Sum = 0.0;
		bool Finite = true;
		for (float X : B) { Finite = Finite && std::isfinite(X); Sum += static_cast<double>(X) * X; }
		if (Boost > 0.f) CHECK(Finite, "turbo render finite");
		const EngineSpec& S = R.Model().Spec();
		if (Boost > 0.f) {
			CHECK(S.cylinders == 6 && S.firing_order[0] == 1 && S.firing_order[1] == 5 && S.firing_order[4] == 2 && S.firing_order[5] == 4,
				"renderer model uses car firing order 1-5-3-6-2-4");
			CHECK(S.turbo && std::fabs(S.displacement_l - 3.0) < 1e-4 && S.limiter_rpm == 7000.0 && S.idle_rpm == 800.0,
				"renderer model uses car displacement %.2f L, limiter %.0f, idle %.0f, turbo %d", S.displacement_l, S.limiter_rpm, S.idle_rpm, static_cast<int>(S.turbo));
		}
		return std::sqrt(Sum / B.size());
	};
	const double RmsNa = RenderRms(0.f);
	const double RmsBoost = RenderRms(0.8f);
	std::printf("  turbo audio RMS: NA %.4f vs 0.8 bar %.4f\n", RmsNa, RmsBoost);
	CHECK(RmsBoost > RmsNa * 1.05 && RmsBoost > 0.01, "turbo boost raises audio level: %.4f -> %.4f", RmsNa, RmsBoost);
}
}  // namespace

int main() {
	std::setvbuf(stdout, nullptr, _IONBF, 0);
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
		{"ffb min force before gain", TestFfbMinForceBeforeGain},
		{"ffb no whole-force fade", TestFfbNoWholeForceFade},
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
		{"ffb dynamic damping", TestFfbDynamicDamping},
		{"ffb AC/ACC settings", TestFfbAcAccSettings},
		{"stall restart", TestStallRestart},
		{"car contact", TestCarContact},
		{"set gear", TestSetGear},
		{"synchro", TestSynchro},
		{"anti-stall", TestAntiStall},
		{"example specs", TestExampleSpecs},
		{"surface asphalt unchanged", TestSurfaceAsphaltUnchanged},
		{"surface curves", TestSurfaceCurves},
		{"surface ini", TestSurfaceIni},
		{"surface degradation", TestSurfaceDegradation},
		{"surface gravel drift", TestSurfaceGravelDrift},
		{"surface footprint edge blend", TestSurfaceFootprintEdge},
		{"surface one tyre paint", TestSurfaceOneTirePaint},
		{"surface one tyre dust drag", TestSurfaceOneTireDustDrag},
		{"surface rough paving keeps grip", TestRoughPavingKeepsGrip},
		{"rubber builds from sliding", TestRubberBuildsFromSliding},
		{"rubber line vs marbles", TestRubberLineVsMarbles},
		{"rubber ini", TestRubberIni},
		{"external contact sample FFB", TestExternalContactSampleFfb},
		{"kerb kick", TestKerbKick},
		{"seam kick", TestSeamKick},
		{"coarse asphalt grows with speed", TestCoarseAsphaltSpeed},
		{"ffb crest lightens", TestFfbCrestLightens},
		{"engine model", TestEngineModel},
		{"audio synthesis", TestAudioSynth},
		{"AC engine data", TestAcEngineData},
	};
	for (const T& t : tests) {
		ResetSurfaceModel();
		ResetRubberField();
		const int before = g_failed;
		t.fn();
		std::printf("%s %s\n", g_failed == before ? "ok  " : "FAIL", t.name);
	}
	std::printf("%d checks, %d failed\n", g_checks, g_failed);
	return g_failed == 0 ? 0 : 1;
}
