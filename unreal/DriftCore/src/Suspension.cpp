#include "drift/Suspension.h"

#include <cmath>

namespace drift {

namespace {

constexpr int kTravelSteps = 31;
constexpr int kRackSteps = 41;

struct Pose {
	Vec3 t, r;   // wheel-centre translation, rotation vector (about the design wheel centre)
	Vec3 Apply(const Vec3& q) const {
		const double a = r.Length();
		return (a < 1e-12 ? q + r.Cross(q) : Rotated(q, r, a)) + t;
	}
	Vec3 Dir(const Vec3& d) const {
		const double a = r.Length();
		return a < 1e-12 ? d + r.Cross(d) : Rotated(d, r, a);
	}
};

// Residuals of the linkage at travel z (wheel-centre height) and rack offset.
int Residuals(const SuspGeom& g, const double len[5], const Pose& p, double z, double rack, double* f) {
	const Vec3 lbj = p.Apply(g.hub_lower), hs = p.Apply(g.hub_steer);
	const Vec3 cs = g.car_steer + Vec3(rack, 0, 0);
	int n = 0;
	f[n++] = (lbj - g.car_lower_front).Length() - len[0];
	f[n++] = (lbj - g.car_lower_rear).Length() - len[1];
	f[n++] = (hs - cs).Length() - len[4];
	f[n++] = p.t.y - z;
	if (!g.strut) {
		const Vec3 ubj = p.Apply(g.hub_upper);
		f[n++] = (ubj - g.car_upper_front).Length() - len[2];
		f[n++] = (ubj - g.car_upper_rear).Length() - len[3];
	} else {
		// The strut is fixed to the upright and passes through the top mount.
		const Vec3 a = p.Apply(g.hub_upper);
		const Vec3 d = p.Dir(g.hub_upper - g.hub_lower).Normalized();
		const Vec3 e = (g.car_strut - a) - d * (g.car_strut - a).Dot(d);
		f[n++] = e.x;
		f[n++] = e.y;
		f[n++] = e.z;
	}
	return n;
}

bool Solve6(double a[6][7]) {
	for (int c = 0; c < 6; ++c) {
		int piv = c;
		for (int r = c + 1; r < 6; ++r)
			if (std::fabs(a[r][c]) > std::fabs(a[piv][c])) piv = r;
		if (std::fabs(a[piv][c]) < 1e-14) return false;
		for (int k = 0; k < 7; ++k) std::swap(a[c][k], a[piv][k]);
		for (int r = 0; r < 6; ++r) {
			if (r == c) continue;
			const double m = a[r][c] / a[c][c];
			for (int k = c; k < 7; ++k) a[r][k] -= m * a[c][k];
		}
	}
	for (int r = 0; r < 6; ++r) a[r][6] /= a[r][r];
	return true;
}

// Gauss-Newton on the pose (6 unknowns, 6 or 7 residuals).
bool SolvePose(const SuspGeom& g, const double len[5], double z, double rack, Pose& p) {
	double err = 1.0;
	for (int it = 0; it < 60; ++it) {
		double f0[7];
		const int n = Residuals(g, len, p, z, rack, f0);
		err = 0;
		for (int i = 0; i < n; ++i) err = std::fmax(err, std::fabs(f0[i]));
		if (err < 1e-9) return true;
		double jac[7][6];
		for (int j = 0; j < 6; ++j) {
			Pose q = p;
			double* v = j < 3 ? &q.t.x : &q.r.x;
			v[j % 3] += 1e-7;
			double f1[7];
			Residuals(g, len, q, z, rack, f1);
			for (int i = 0; i < n; ++i) jac[i][j] = (f1[i] - f0[i]) / 1e-7;
		}
		double a[6][7] = {};
		for (int r = 0; r < 6; ++r) {
			for (int c = 0; c < 6; ++c)
				for (int i = 0; i < n; ++i) a[r][c] += jac[i][r] * jac[i][c];
			for (int i = 0; i < n; ++i) a[r][6] -= jac[i][r] * f0[i];
		}
		if (!Solve6(a)) return false;
		for (int k = 0; k < 3; ++k) {
			(&p.t.x)[k] += a[k][6];
			(&p.r.x)[k] += a[k + 3][6];
		}
	}
	return err < 1e-7;   // micrometre-level is plenty
}

KinSample Measure(const SuspGeom& g, const Pose& p) {
	KinSample s;
	s.centre = p.t;
	// Spin axis (outboard = -X for the left wheel) with the static camber built into the hub.
	const Vec3 spin = p.Dir(Rotated(Vec3(-1, 0, 0), Vec3(0, 0, 1), g.static_camber)).Normalized();
	s.camber = -std::asin(Clamp(spin.y, -1.0, 1.0));
	const Vec3 fwd = spin.Cross(Vec3(0, 1, 0)).Normalized();
	s.steer = std::atan2(fwd.x, -fwd.z);
	s.kp_point = p.Apply(g.hub_lower);
	const Vec3 top = g.strut ? g.car_strut : p.Apply(g.hub_upper);
	s.kp_axis = (top - s.kp_point).Normalized();
	return s;
}

KinSample Mix(const KinSample& a, const KinSample& b, double t) {
	KinSample s;
	s.centre = a.centre + (b.centre - a.centre) * t;
	s.camber = Lerp(a.camber, b.camber, t);
	s.steer = Lerp(a.steer, b.steer, t);
	s.kp_point = a.kp_point + (b.kp_point - a.kp_point) * t;
	s.kp_axis = (a.kp_axis + (b.kp_axis - a.kp_axis) * t).Normalized();
	return s;
}

}  // namespace

bool KinTable::Build(const SuspGeom& g, double range, double rack_range) {
	samples_.clear();
	avg_steer_.clear();
	if (!g.valid) return false;
	const double len[5] = {
		(g.hub_lower - g.car_lower_front).Length(),
		(g.hub_lower - g.car_lower_rear).Length(),
		(g.hub_upper - g.car_upper_front).Length(),
		(g.hub_upper - g.car_upper_rear).Length(),
		(g.hub_steer - g.car_steer).Length() + g.toe_out,
	};
	// The rack range the linkage can reach at design height (tie rod / steering arm geometry), 95 % of it.
	double reach = rack_range;
	for (double dir : {1.0, -1.0}) {
		Pose p;
		for (double x = 0.002; x <= rack_range; x += 0.002) {
			if (!SolvePose(g, len, 0.0, dir * x, p)) {
				reach = std::fmin(reach, (x - 0.002) * 0.95);
				break;
			}
		}
	}
	rack_range = reach;
	nt_ = kTravelSteps;
	nr_ = kRackSteps;
	range_ = range;
	rack_range_ = rack_range;
	samples_.resize(static_cast<size_t>(nt_ * nr_));
	// March outwards from the design pose so each solve starts next to its answer.
	const int mid_t = nt_ / 2, mid_r = nr_ / 2;
	for (int dir_r : {1, -1}) {
		Pose pr;
		for (int j = mid_r; j >= 0 && j < nr_; j += dir_r) {
			const double rack = (2.0 * j / (nr_ - 1) - 1.0) * rack_range;
			const Pose keep = pr;
			if (!SolvePose(g, len, 0.0, rack, pr)) {
				if (j == mid_r) return samples_.clear(), false;
				pr = keep;   // past the rack's reach: hold the last reachable pose
			}
			samples_[static_cast<size_t>(mid_t * nr_ + j)] = Measure(g, pr);
			for (int dir_t : {1, -1}) {
				Pose pt = pr;
				for (int i = mid_t + dir_t; i >= 0 && i < nt_; i += dir_t) {
					const double z = (2.0 * i / (nt_ - 1) - 1.0) * range;
					const Pose keep_t = pt;
					if (!SolvePose(g, len, z, rack, pt)) {
						pt = keep_t;
					}
					samples_[static_cast<size_t>(i * nr_ + j)] = Measure(g, pt);
				}
			}
		}
	}
	// Average steer of a left/right pair against rack, at design travel (right = mirrored, rack flipped).
	avg_steer_.resize(static_cast<size_t>(nr_));
	for (int j = 0; j < nr_; ++j) {
		const double l = At(mid_t, j).steer, r = -At(mid_t, nr_ - 1 - j).steer;
		avg_steer_[static_cast<size_t>(j)] = 0.5 * (l + r);
	}
	max_steer_ = std::fmin(std::fabs(avg_steer_.front()), std::fabs(avg_steer_.back()));
	return true;
}

KinSample KinTable::SampleLeft(double travel, double rack) const {
	const double ft = Clamp((travel / range_ + 1.0) * 0.5 * (nt_ - 1), 0.0, nt_ - 1.0001);
	const double fr = Clamp((rack / rack_range_ + 1.0) * 0.5 * (nr_ - 1), 0.0, nr_ - 1.0001);
	const int i = static_cast<int>(ft), j = static_cast<int>(fr);
	const double u = ft - i, v = fr - j;
	return Mix(Mix(At(i, j), At(i, j + 1), v), Mix(At(i + 1, j), At(i + 1, j + 1), v), u);
}

KinSample KinTable::Sample(double travel, double rack, bool right) const {
	if (!right) return SampleLeft(travel, rack);
	KinSample s = SampleLeft(travel, -rack);
	s.centre.x = -s.centre.x;
	s.steer = -s.steer;
	s.kp_point.x = -s.kp_point.x;
	s.kp_axis.x = -s.kp_axis.x;
	return s;
}

double KinTable::RackForSteer(double steer) const {
	if (avg_steer_.empty()) return 0.0;
	const bool rising = avg_steer_.back() > avg_steer_.front();
	for (int j = 0; j + 1 < nr_; ++j) {
		double a = avg_steer_[static_cast<size_t>(j)], b = avg_steer_[static_cast<size_t>(j + 1)];
		if ((rising && steer >= a && steer <= b) || (!rising && steer <= a && steer >= b)) {
			const double t = b != a ? (steer - a) / (b - a) : 0.0;
			return ((2.0 * (j + t) / (nr_ - 1)) - 1.0) * rack_range_;
		}
	}
	const bool high = rising ? steer > avg_steer_.back() : steer < avg_steer_.back();
	return high ? rack_range_ : -rack_range_;
}

}  // namespace drift
