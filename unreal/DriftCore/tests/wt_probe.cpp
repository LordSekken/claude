#include <cstdio>
#include <fstream>
#include <sstream>
#include "drift/CarSpec.h"
#include "drift/Vehicle.h"
using namespace drift;
struct Flat : World {
	GroundHit Raycast(const Vec3& a, const Vec3& b) override {
		GroundHit h; if (a.y < 0 || b.y > 0) return h;
		double t = a.y / (a.y - b.y); h.hit = true; h.point = a + (b - a) * t; h.normal = {0, 1, 0}; h.surface = Surface::Asphalt; return h;
	}
};
int main(int, char** argv) {
	std::ifstream f(argv[1]); std::stringstream ss; ss << f.rdbuf();
	CarSpec c; CarSpec::FromJson(ss.str(), c);
	Flat w; Vehicle v(c); v.Reset(Vec3(0, 0.6, 0), Mat3::Identity());
	for (int i = 0; i < 960; ++i) v.Step(1.0 / 480, w);
	// Brake straight, then measure front/rear load change at steady braking.
	v.SetMotion(v.Forward() * 20.0, Vec3());
	v.in.throttle = 0; v.in.brake = 0.6; v.in.auto_clutch = true; v.in.clutch = 0.0;
	for (int i = 0; i < 480 * 2; ++i) v.Step(1.0 / 480, w);
	double fl = 0, rl = 0; int n = 0;
	for (int i = 0; i < 480 * 0; ++i) {}
	for (int i = 0; i < 240; ++i) { v.Step(1.0 / 480, w); fl += v.Wheel(0).fz + v.Wheel(1).fz; rl += v.Wheel(2).fz + v.Wheel(3).fz; ++n; }
	double ax = -(v.Speed()), dummy = 0; (void)dummy; (void)ax;
	double f_static = c.mass * 9.81 * (1 - c.com_from_front / c.wheelbase);
	std::printf("brake: front load %.0f N (static %.0f), rear %.0f N, speed %.1f km/h\n", fl / n, f_static, rl / n, v.Speed() * 3.6);
	// Corner: steady turn at fixed speed, lateral transfer left vs right.
	Vehicle u(c); u.Reset(Vec3(0, 0.6, 0), Mat3::Identity());
	for (int i = 0; i < 960; ++i) u.Step(1.0 / 480, w);
	u.SetMotion(u.Forward() * 15.0, Vec3());
	u.in.throttle = 0.2; u.in.auto_clutch = true; u.in.auto_shift = true; u.in.direct_steer = true; u.in.steer = 0.25;
	for (int i = 0; i < 480 * 3; ++i) u.Step(1.0 / 480, w);
	double dl = 0, dr = 0; n = 0;
	for (int i = 0; i < 480; ++i) { u.Step(1.0 / 480, w); dl += u.Wheel(0).fz + u.Wheel(2).fz; dr += u.Wheel(1).fz + u.Wheel(3).fz; ++n; }
	double ay = u.Speed() * u.AngularVelocity().Length();
	double lat = (dl - dr) / n / 2;
	double expect = c.mass * ay * c.cg_height / c.track_f * (1.0 - 0.0);
	std::printf("corner: speed %.1f km/h, ay ~%.2f m/s2, left-right load diff/2 %.0f N, geometric transfer %.0f N, roll-stiff share %.2f\n",
		u.Speed() * 3.6, ay, lat, expect, c.arb_f / (c.arb_f + c.spring_f));
	return 0;
}
