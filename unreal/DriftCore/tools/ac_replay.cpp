// Replays Assetto Corsa telemetry (drift-sim/native/actelemetry CSV) through
// DriftCore: for many short windows it starts the car in AC's recorded state
// (velocity, yaw rate, wheel spin, rpm, gear) and drives it with the recorded
// inputs, then compares where it ends up with where AC's car went. Scores how
// closely the physics matches AC - e.g. whether we over-rotate in drifts.
//   ac_replay <car spec json> <ac csv> [window_s=0.5] [steer_ratio=8.5] [ffb]
// ffb: also compares AC's wheel force (final_ff) with our column torque and game force.
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "drift/CarSpec.h"
#include "drift/Vehicle.h"

using namespace drift;

namespace {
class FlatWorld : public World {
public:
	GroundHit Raycast(const Vec3& from, const Vec3& to) override {
		GroundHit h;
		if (from.y > 0.0 && to.y <= 0.0) {
			const double t = from.y / (from.y - to.y);
			h.hit = true;
			h.point = from + (to - from) * t;
			h.normal = {0, 1, 0};
			h.surface = Surface::Asphalt;
		}
		return h;
	}
};

struct Row { std::map<std::string, double> v; double operator[](const std::string& k) const { auto it = v.find(k); return it == v.end() ? 0.0 : it->second; } };

std::vector<Row> LoadCsv(const char* path) {
	std::ifstream f(path);
	std::string line;
	std::vector<std::string> cols;
	std::vector<Row> rows;
	while (std::getline(f, line)) {
		if (line.empty() || line[0] == '#') continue;
		std::stringstream ss(line);
		std::string cell;
		if (cols.empty()) {
			while (std::getline(ss, cell, ',')) cols.push_back(cell);
			continue;
		}
		Row r;
		size_t i = 0;
		while (std::getline(ss, cell, ',') && i < cols.size()) r.v[cols[i++]] = std::atof(cell.c_str());
		rows.push_back(r);
	}
	return rows;
}

double AcDrift(const Row& r) { return r["speed_kmh"] > 3 ? std::atan2(r["vel_x"], r["vel_z"]) * 57.29578 : 0.0; }
}  // namespace

int main(int argc, char** argv) {
	if (argc < 3) {
		std::printf("usage: ac_replay <car spec json> <ac csv> [window_s] [steer_ratio]\n");
		return 2;
	}
	std::ifstream sf(argv[1]);
	std::stringstream ss;
	ss << sf.rdbuf();
	CarSpec spec;
	std::string err;
	if (!CarSpec::FromJson(ss.str(), spec, &err)) {
		std::printf("bad spec: %s\n", err.c_str());
		return 1;
	}
	const std::vector<Row> rows = LoadCsv(argv[2]);
	const double window = argc > 3 ? std::atof(argv[3]) : 0.5;
	const double ratio = argc > 4 ? std::atof(argv[4]) : 8.5;
	const bool ffb = argc > 5 && std::string(argv[5]) == "ffb";
	struct FfbPair { double t, ff, drift, steer, fslip, force, speed; };   // t, ff, force in AC's sign, at the window's end
	std::vector<FfbPair> ffb_pairs;
	// Front/rear slip comparison: AC-implied slip (same formula as analyze_ac.py) vs our geometric and relaxed slip.
	struct SlipRow { double drift = 0, steer = 0, speed = 0, ac_f = 0, ac_r = 0, our_f = 0, our_fr = 0, our_r = 0, our_rr = 0, our_wsteer = 0, ac_a = 0, ac_b = 0; };
	std::vector<SlipRow> slip_rows;
	// Real time between rows: recorder versions before real timestamps wrote
	// t = row / 100, but AC only refreshes its shared memory at the frame rate
	// (~64 Hz on the owner's PC) - estimate it from distance travelled / speed.
	double row_dt = 0.01;
	{
		std::vector<double> est;
		for (size_t i = 10; i < rows.size(); i += 10) {
			const Row& p = rows[i - 10];
			const Row& q = rows[i];
			const double v = (p["speed_kmh"] + q["speed_kmh"]) / 7.2;
			if (v < 8.0) continue;
			est.push_back(std::hypot(q["pos_x"] - p["pos_x"], q["pos_z"] - p["pos_z"]) / v / 10.0);
		}
		if (!est.empty()) {
			std::sort(est.begin(), est.end());
			row_dt = est[est.size() / 2];
		}
		const double t_dt = rows.size() > 1 ? (rows.back()["t"] - rows.front()["t"]) / (rows.size() - 1) : 0.01;
		if (std::fabs(t_dt - row_dt) > 0.002) std::printf("rows are %.4f s apart (t column says %.4f) - using %.4f\n", row_dt, t_dt, row_dt);
		else row_dt = t_dt;
	}
	const int n = static_cast<int>(window / row_dt + 0.5);
	const int substeps = static_cast<int>(row_dt * 480.0 + 0.5);
	const double lock_deg = spec.steer_lock * 57.29578;

	FlatWorld w;
	Vehicle base(spec);
	base.Reset(Vec3(0, 0.6, 0), Mat3::Identity());
	for (int i = 0; i < 480 * 2; ++i) {
		base.Step(1.0 / 480.0, w);   // settle on its springs
		if (std::getenv("REPLAY_SETTLE_TRACE") && i % 24 == 0)
			std::printf("t %.2f y %.3f up %.3f comp f %.3f r %.3f fz f %.0f r %.0f vy %.2f\n", i / 480.0, base.Origin().y, base.Up().y,
				base.Wheel(0).compression, base.Wheel(2).compression, base.Wheel(0).fz, base.Wheel(2).fz, base.Velocity().y);
	}
	base.ResetTires(std::getenv("REPLAY_TYRE_T") ? std::atof(std::getenv("REPLAY_TYRE_T")) : 70.0);   // mid-session, warm
	std::printf("camber fl %.2f fr %.2f rl %.2f rr %.2f deg, incl fl %.3f\n", base.Wheel(0).camber * 57.3, base.Wheel(1).camber * 57.3, base.Wheel(2).camber * 57.3, base.Wheel(3).camber * 57.3, base.Wheel(0).ts.incl);
	std::printf("settled: origin y %.3f up %.3f, compression f %.3f r %.3f (travel %.3f %.3f), fz f %.0f r %.0f, contact %d%d%d%d\n",
		base.Origin().y, base.Up().y, base.Wheel(0).compression, base.Wheel(2).compression, base.Wheel(0).travel, base.Wheel(2).travel,
		base.Wheel(0).fz, base.Wheel(2).fz, base.Wheel(0).contact, base.Wheel(1).contact, base.Wheel(2).contact, base.Wheel(3).contact);

	struct Bin { double n = 0, err_drift = 0, err_drift2 = 0, err_yaw = 0, err_speed = 0; };
	std::map<int, Bin> bins;   // by |AC drift| band
	double unw_n = 0, unw_ours = 0, unw_ac = 0;   // unwind windows: drift change over the window (deg)
	int windows = 0;
	double base2 = 0, sxy = 0, sxx = 0, syy = 0;
	for (size_t i = 0; i + n < rows.size(); i += n) {
		const Row& a = rows[i];
		const Row& b = rows[i + n];
		if (a["speed_kmh"] < 25 || a["gear"] < 1 || a["vel_z"] < 3) continue;
		bool same_gear = true;
		for (int k = 0; k < n; ++k) same_gear &= rows[i + k]["gear"] == a["gear"];
		if (!same_gear) continue;
		// Skip AC glitches: car reset/teleported or the recording paused inside the window.
		bool glitch = b["speed_kmh"] < 3;
		for (int k = 1; k <= n && !glitch; ++k) {
			const Row& p = rows[i + k - 1];
			const Row& q = rows[i + k];
			glitch = std::hypot(q["pos_x"] - p["pos_x"], q["pos_z"] - p["pos_z"]) > 3 * row_dt * p["speed_kmh"] / 3.6 + 0.5;
		}
		if (glitch) continue;
		Vehicle v = base;
		v.in.direct_steer = true;
		v.in.steering_assist = 0;
		v.in.auto_shift = false;
		v.in.auto_clutch = false;
		v.SetGear(static_cast<int>(a["gear"]), true);
		// AC body frame: +x left, +z forward, yaw + = left. DriftCore: +x right, -z forward, yaw + = left.
		v.SetMotion(Vec3(-a["vel_x"], a["vel_y"], -a["vel_z"]), Vec3(0, a["yaw_rate"], 0));
		static const char* omegas[4] = {"omega_fl", "omega_fr", "omega_rl", "omega_rr"};
		for (int k = 0; k < 4; ++k) v.SetWheelOmega(k, std::fabs(a[omegas[k]]));
		v.SetEngineRpm(a["rpm"]);
		for (int k = 0; k < n; ++k) {
			const Row& r = rows[i + k];
			v.in.steer = std::fmax(-1.0, std::fmin(1.0, r["steer"] * 450.0 / ratio / lock_deg));
			v.in.throttle = r["gas"];
			v.in.brake = r["brake"];
			v.in.clutch = 1.0 - r["clutch"];   // AC: 1 = engaged
			v.in.handbrake = 0.0;
			for (int s = 0; s < substeps; ++s) v.Step(row_dt / substeps, w);
		}
		// Ours in AC's signs: drift + = velocity left of the nose.
		const double our_drift = -v.DriftAngleDeg();
		const double ac0 = AcDrift(a), ac1 = AcDrift(b);
		const double sgn = ac0 >= 0 ? 1.0 : -1.0;
		const Mat3& R = v.Rotation();
		const double our_yaw = R.c1.Dot(v.AngularVelocity());
		const int band = static_cast<int>(std::fabs(ac0)) / 10 * 10;
		Bin& bin = bins[band > 60 ? 60 : band];
		bin.n += 1;
		bin.err_drift += (our_drift - ac1) * sgn;   // + = we end more sideways (over-rotate) than AC
		bin.err_drift2 += (our_drift - ac1) * (our_drift - ac1);
		bin.err_yaw += (our_yaw - b["yaw_rate"]) * (b["yaw_rate"] >= 0 ? 1.0 : -1.0);
		bin.err_speed += v.Speed() * 3.6 - b["speed_kmh"];
		{ const double dp = our_drift - ac0, da = ac1 - ac0; base2 += da * da; sxy += dp * da; sxx += dp * dp; syy += da * da; }
		// |final_ff| > 1 is an AC glitch (spikes up to 35 around contacts and resets).
		if (ffb && std::fabs(b["final_ff"]) <= 1.0)
			ffb_pairs.push_back({-v.SteerTorque(), b["final_ff"], std::fabs(ac1), b["steer"], v.Wheel(0).slip_angle * 57.29578, -v.FfbForce(), b["speed_kmh"]});
		if (std::getenv("SLIP_DUMP")) {
			// AC-implied axle slip at the window end: a = com_from_front ahead of the CG, b = wheelbase - a behind.
			const double a_cg = spec.com_from_front, b_cg = spec.wheelbase - spec.com_from_front;
			// AC signs: steer + = turn direction (same sign as yaw); drift (atan2(vel_x, vel_z)) is opposite to
			// the turn in a drift (countersteer keeps the wheel in the turn direction). The road-wheel angle is
			// therefore rw to the turn side, and the physical front slip is drift_at_axle + rw.
			const double rw = b["steer"] * 450.0 / ratio * 0.0174532925;
			const double vz = std::fmax(b["vel_z"], 0.5);
			const double acf = std::atan2(b["vel_x"] + b["yaw_rate"] * a_cg, vz) + rw;
			const double acr = std::atan2(b["vel_x"] - b["yaw_rate"] * b_cg, vz);
			// Our contact-patch slips (geometric and relaxed) and the wheel steer from the linkage.
			auto geo = [](const WheelState& wh) { return std::atan2(wh.v_lat, std::fabs(wh.v_long) > 3.0 ? std::fabs(wh.v_long) : 3.0) * 57.29578; };
			SlipRow sr;
			sr.drift = std::fabs(ac1); sr.steer = b["steer"]; sr.speed = b["speed_kmh"];
			sr.ac_f = acf * 57.29578; sr.ac_r = acr * 57.29578;
			sr.our_f = geo(v.Wheel(0)); sr.our_fr = v.Wheel(0).slip_angle * 57.29578;
			sr.our_r = geo(v.Wheel(2)); sr.our_rr = v.Wheel(2).slip_angle * 57.29578;
			sr.our_wsteer = v.Wheel(0).steer * 57.29578;
			// Body-frame slip at the front axle point vs at the contact patch (checks the yaw lever arm).
			const Vec3 fwd = v.Forward(), right = v.Right();
			const Vec3 pv = v.Velocity() + v.AngularVelocity().Cross(fwd * a_cg + right * 0.0);
			sr.ac_a = v.Wheel(0).v_lat; sr.ac_b = pv.Dot(right);
			slip_rows.push_back(sr);
		}
		if (std::getenv("FRONT_DEBUG") && std::fabs(ac0) > 25 && std::fabs(a["steer"]) < 0.05 && std::fabs(b["steer"]) < 0.05 && unw_n < 1e9) { static int k = 0; if (k++ < 3) std::printf("dbg drift %.1f ours front v_lat %.2f v_long %.2f slip %.1f deg wheel steer %.2f deg yaw %.2f\n", v.DriftAngleDeg(), v.Wheel(0).v_lat, v.Wheel(0).v_long, v.Wheel(0).slip_angle * 57.29578, v.Wheel(0).steer * 57.29578, v.AngularVelocity().y); }
		// Unwind: steering comes back to (about) centre while the car is still sideways. How fast the car
		// straightens, ours vs AC, in the same windows.
		if (std::fabs(ac0) > 5.0 && std::fabs(b["steer"]) < 0.5 * std::fabs(a["steer"]) && std::fabs(a["steer"]) > 0.05) {
			unw_n += 1;
			unw_ours += (our_drift - ac0) * sgn;
			unw_ac += (ac1 - ac0) * sgn;
		}
		++windows;
	}
	std::printf("%d windows of %.2f s\n|AC drift|  n     drift error (+ = we rotate more)  RMS     yaw error (+ = faster)   speed error km/h\n", windows, window);
	double tn = 0, td = 0, td2 = 0;
	for (auto& [band, bin] : bins) {
		std::printf("%3d-%-3d  %5.0f   %+6.2f deg                        %5.2f   %+6.3f rad/s            %+5.2f\n", band, band + 10, bin.n,
			bin.err_drift / bin.n, std::sqrt(bin.err_drift2 / bin.n), bin.err_yaw / bin.n, bin.err_speed / bin.n);
		tn += bin.n; td += bin.err_drift; td2 += bin.err_drift2;
	}
	std::printf("ALL      %5.0f   %+6.2f deg                        %5.2f\n", tn, td / tn, std::sqrt(td2 / tn));
	if (unw_n > 0) std::printf("UNWIND  n %4.0f  drift change per window: ours %+6.2f deg, AC %+6.2f deg (ratio %.2f)\n", unw_n, unw_ours / unw_n, unw_ac / unw_n, unw_ours / (unw_ac != 0 ? unw_ac : 1));
	std::printf("baseline (assume no change) RMS %.2f | corr(our change, AC change) %.2f | our change / AC change %.2f\n",
		std::sqrt(base2 / windows), sxy / std::sqrt(sxx * syy), sxy / syy);
	if (ffb) {
		// AC's final_ff against our kingpin column torque: scale through the origin and a power-law exponent.
		auto fit = [&](const char* name, double lo, double hi) {
			double stf = 0, stt = 0, sff = 0, n = 0, lx = 0, ly = 0, lxx = 0, lxy = 0, ln = 0;
			for (const FfbPair& p : ffb_pairs) {
				if (p.drift < lo || p.drift >= hi) continue;
				stf += p.t * p.ff; stt += p.t * p.t; sff += p.ff * p.ff; ++n;
				if (std::fabs(p.t) > 2.0 && std::fabs(p.ff) > 0.03 && p.t * p.ff > 0) {
					const double x = std::log(std::fabs(p.t)), y = std::log(std::fabs(p.ff));
					lx += x; ly += y; lxx += x * x; lxy += x * y; ++ln;
				}
			}
			if (n < 10) return;
			const double k = stf / stt;
			const double ex = ln > 10 ? (ln * lxy - lx * ly) / (ln * lxx - lx * lx) : 0.0;
			const double ref = ex > 0 ? std::exp(-(ly - ex * lx) / ln / ex) : 0.0;
			std::printf("FFB %-6s n %5.0f  corr %+.2f  linear ref %6.1f N m (ff = T / ref)  power fit: exp %.2f ref %.1f N m\n", name, n,
				stf / std::sqrt(stt * sff), k != 0 ? 1.0 / k : 0.0, ex, ref);
		};
		fit("grip", 0, 5);
		fit("slide", 5, 20);
		fit("drift", 20, 90);
		fit("all", 0, 90);
		// Per band: forces along our torque's direction, so left and right drifts add up instead of cancelling.
		auto table = [&](const char* name, const std::vector<double>& edges, double min_drift, double FfbPair::*key) {
			std::printf("%-9s     n   AC ff  our ff  ours N m  front slip (deg, median)\n", name);
			for (size_t b = 0; b + 1 < edges.size(); ++b) {
				double ac = 0, us = 0, t = 0;
				std::vector<double> slip;
				for (const FfbPair& p : ffb_pairs) {
					const double x = std::fabs(p.*key);
					if (p.drift < min_drift || x < edges[b] || x >= edges[b + 1]) continue;
					const double dir = p.t < 0.0 ? -1.0 : 1.0;
					ac += p.ff * dir;
					us += p.force * dir;
					t += std::fabs(p.t);
					slip.push_back(std::fabs(p.fslip));
				}
				if (slip.empty()) continue;
				std::sort(slip.begin(), slip.end());
				const double n = static_cast<double>(slip.size());
				std::printf("%4.2f-%-4.2f %5.0f  %+6.3f  %+6.3f  %8.1f  %6.1f\n", edges[b], edges[b + 1], n, ac / n, us / n, t / n, slip[slip.size() / 2]);
			}
		};
		table("wheel", {0, 0.05, 0.1, 0.2, 0.4, 0.7, 1.01}, 20.0, &FfbPair::steer);   // fraction of lock, drift > 20 deg
		table("drift deg", {0, 5, 10, 20, 30, 45, 60, 90}, 0.0, &FfbPair::drift);
		// Front slip comparison: SLIP_DUMP=<path> writes per-window rows; SLIP_STATS prints band medians.
		if (!slip_rows.empty() && std::getenv("SLIP_STATS")) {
			auto median = [](std::vector<double> x) { if (x.empty()) return 0.0; std::sort(x.begin(), x.end()); return x[x.size() / 2]; };
			auto band = [&](const char* name, double lo, double hi, bool by_steer) {
				std::printf("%s %5.2f-%-5.2f  n   |AC f|  |our f geo| |our f relax|  |AC r|  |our r geo|  |our r relax|  wheel deg (ours)  steer  drift\n", by_steer ? "steer" : "drift", lo, hi);
				for (int k = 0; k < 5; ++k) {
					const double e0 = k == 0 ? lo : (k == 1 ? 0.05 : (k == 2 ? 0.1 : (k == 3 ? 0.2 : 0.4)));
					const double e1 = k == 0 ? hi : (k == 1 ? 0.1 : (k == 2 ? 0.2 : (k == 3 ? 0.4 : (by_steer ? 1.01 : 0.7))));
					std::vector<double> af, fg, fr, ar, rg, rr, ws, st, dr;
					for (const SlipRow& s : slip_rows) {
						const double key = by_steer ? std::fabs(s.steer) : s.drift;
						if (by_steer && s.drift < 20.0) continue;
						if (key < e0 || key >= e1) continue;
						af.push_back(std::fabs(s.ac_f)); fg.push_back(std::fabs(s.our_f)); fr.push_back(std::fabs(s.our_fr));
						ar.push_back(std::fabs(s.ac_r)); rg.push_back(std::fabs(s.our_r)); rr.push_back(std::fabs(s.our_rr));
						ws.push_back(std::fabs(s.our_wsteer)); st.push_back(std::fabs(s.steer)); dr.push_back(s.drift);
					}
					if (af.size() < 3) continue;
					std::printf("              %5.2f-%-5.2f %4d   %5.1f      %5.1f        %5.1f     %5.1f      %5.1f        %5.1f          %5.1f         %4.2f   %4.1f\n", e0, e1,
						static_cast<int>(af.size()), median(af), median(fg), median(fr), median(ar), median(rg), median(rr), median(ws), median(st), median(dr));
				}
			};
			band("drift", 0, 90, false);
			band("steer", 0, 1.01, true);
			// Road-wheel angle from the linkage vs steering input (AC: 450 deg rim / 8.5 = 52.9 deg at full lock).
			{
				Vehicle t = base;
				t.in.direct_steer = true;
				t.in.steering_assist = 0.0;
				t.in.steer = 0.0;
				for (int k = 0; k < 5; ++k) t.Step(1.0 / 480.0, w);
				std::printf("steer input -> road-wheel angle (ours): ");
				for (const double s : {0.05, 0.1, 0.2, 0.4, 0.6, 0.8, 1.0}) {
					t.in.steer = s;
					for (int k = 0; k < 5; ++k) t.Step(1.0 / 480.0, w);
					std::printf("%.2f:%.1f(FL %.1f) ", s, s * lock_deg, t.Wheel(0).steer * 57.29578);
				}
				std::printf("deg  [AC: %.1f deg at full lock]\n", 450.0 / ratio);
			}
		}
		if (const char* sd = std::getenv("SLIP_DUMP")) {
			FILE* sf = std::fopen(sd, "w");
			if (sf) {
				std::fprintf(sf, "drift_deg,steer,speed_kmh,ac_f,ac_r,our_f_geo,our_f_relax,our_r_geo,our_r_relax,our_wheel_deg,vlat_patch,vlat_axle\n");
				for (const SlipRow& s : slip_rows)
					std::fprintf(sf, "%.3f,%.4f,%.2f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n", s.drift, s.steer, s.speed, s.ac_f, s.ac_r, s.our_f, s.our_fr, s.our_r, s.our_rr, s.our_wsteer, s.ac_a, s.ac_b);
				std::fclose(sf);
			}
		}
		// Optional dump for fitting: DUMP_FFB=<path> writes one row per window end.
		if (const char* dump = std::getenv("DUMP_FFB")) {
			FILE* df = std::fopen(dump, "w");
			if (df) {
				std::fprintf(df, "torque_nm,ac_ff,drift_deg,steer,our_fslip_deg,our_ff,speed_kmh\n");
				for (const FfbPair& p : ffb_pairs)
					std::fprintf(df, "%.4f,%.4f,%.3f,%.4f,%.3f,%.4f,%.2f\n", p.t, p.ff, p.drift, p.steer, p.fslip, p.force, p.speed);
				std::fclose(df);
			}
		}
	}
	return 0;
}
