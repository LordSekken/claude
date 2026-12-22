#include "drift/Tire.h"

#include <cmath>

namespace drift {

namespace {

constexpr double kKelvin = 273.15;
constexpr int kPatches = 3 * kTireCols;

double Bell(double x) { return std::exp(-x * x); }

}  // namespace

int TireState::ContactCol() const {
	double a = std::fmod(angle, kTau);
	if (a < 0.0) a += kTau;
	int c = static_cast<int>(a / kTau * kTireCols);
	return c < kTireCols ? c : kTireCols - 1;
}

void TireModel::Configure(const TireParams& p) {
	p_ = p;
	p_.tail = Clamp(p_.tail, 0.3, 0.99);
	// Floor of the friction law such that grip at 8 m/s sliding is `tail` of the peak (at t_ref).
	const double w8 = Bell(std::log10(8.0 / p_.fric_v_peak) / p_.fric_width);
	floor_ = Clamp((p_.tail - w8) / (1.0 - w8), 0.0, 0.98);
}

void TireModel::Reset(TireState& s, double temp) const {
	for (auto& row : s.tread)
		for (double& t : row) t = temp;
	s.carcass = s.gas = s.surface_t = temp;
	s.angle = 0.0;
	s.alpha_lag = 0.0;
	s.depth = p_.tread_depth;
	s.pressure = p_.cold_pressure * (temp + kKelvin) / (p_.cold_t + kKelvin);
}

double TireModel::LoadMuScale(double fz) const {
	return std::pow((fz > 1.0 ? fz : 1.0) / p_.fz_ref, p_.load_sens - 1.0);
}

double TireModel::FrictionFactor(double v_slide, double temp) const {
	const double v = v_slide > 1e-3 ? v_slide : 1e-3;
	const double x = (std::log10(v / p_.fric_v_peak) - p_.fric_shift * (temp - p_.fric_t_ref)) / p_.fric_width;
	return floor_ + (1.0 - floor_) * Bell(x);
}

double TireModel::ThermalGrip(double temp) const {
	const double d = (temp - p_.grip_t_opt) / p_.grip_t_width;
	const double g = 1.0 - p_.grip_t_loss * d * d;
	return g > p_.grip_t_min ? g : p_.grip_t_min;
}

double TireModel::PressureGrip(double psi) const {
	const double d = psi / p_.pressure_opt - 1.0;
	return Clamp(1.0 - p_.pressure_grip_k * d * d, 0.5, 1.0);
}

Vec2 TireModel::Compute(double slip_ratio, double slip_angle, double fz, double grip, double v_slide,
                        const TireState& s) const {
	if (fz <= 0.0) return {};
	// Theoretical slips of the brush model.
	const double k = slip_ratio > -0.95 ? slip_ratio : -0.95;
	const double sx = k / (1.0 + k);
	const double sy = std::tan(Clamp(slip_angle - p_.camber_thrust * s.incl, -1.5, 1.5)) / (1.0 + k);
	const double load = LoadMuScale(fz);
	const double mu = load * grip * FrictionFactor(v_slide, s.surface_t) * ThermalGrip(s.surface_t) * PressureGrip(s.pressure) *
	                  (1.0 - p_.camber_grip_k * (s.camber - p_.camber_opt) * (s.camber - p_.camber_opt));
	if (mu <= 1e-6) return {};
	// Leaning into the force (the loaded edge flattens) grips more, leaning away less. The lateral force
	// pushes towards -sy (Fy = -mu Fz ... * sy), so the wheel leans "with" it when incl * sy < 0.
	const double lean = sy > 0.0 ? -s.incl : (sy < 0.0 ? s.incl : 0.0);
	const double muy_lean = Clamp(1.0 + p_.camber_mu * lean, 0.5, 1.5);
	const double mux = p_.mu_long * mu, muy = p_.mu_lat * mu * muy_lean;
	// Brush stiffness from the spec's peak slips at nominal friction; stiffer when inflated harder.
	const double stiff = std::pow(Clamp(s.pressure / p_.pressure_opt, 0.3, 2.0), p_.pressure_stiff_exp);
	const double sx_pk = p_.peak_slip_ratio / (1.0 + p_.peak_slip_ratio);
	const double cx = 3.0 * p_.mu_long * load * fz / sx_pk * stiff;
	const double cy = 3.0 * p_.mu_lat * load * fz / std::tan(p_.peak_slip_angle) * stiff;
	// Normalised slip: 1 = the whole patch slides.
	const double ux = cx * sx / (3.0 * mux * fz);
	const double uy = cy * sy / (3.0 * muy * fz);
	const double phi = std::sqrt(ux * ux + uy * uy);
	if (phi < 1e-9) return {};
	const double g = phi < 1.0 ? phi * (3.0 - 3.0 * phi + phi * phi) : 1.0;
	return {mux * fz * g * ux / phi, -muy * fz * g * uy / phi};
}

double TireModel::PneumaticTrail(double slip_ratio, double slip_angle) const {
	const double u = std::hypot(slip_ratio / p_.peak_slip_ratio, slip_angle / p_.peak_slip_angle);
	return u < 1.0 ? p_.pneumatic_trail * (1.0 - u) * (1.0 - u) : 0.0;
}

Vec2 TireModel::Compute(double slip_ratio, double slip_angle, double fz, double grip) const {
	TireState s;
	Reset(s, p_.grip_t_opt);
	s.pressure = p_.pressure_opt;
	return Compute(slip_ratio, slip_angle, fz, grip, p_.fric_v_peak, s);
}

double TireModel::RelaxedSlipAngle(double slip_angle, double speed, double dt, const TireState& s) const {
	const double sat = Clamp(std::fabs(slip_angle) / p_.peak_slip_angle, 0.0, 1.0);
	const double len = p_.relax_len * (1.0 - 0.5 * sat);
	if (len <= 1e-4) return slip_angle;
	const double k = Clamp((speed > 1.0 ? speed : 1.0) * dt / len, 0.0, 1.0);
	return s.alpha_lag + (slip_angle - s.alpha_lag) * k;
}

void TireModel::Step(TireState& s, const TireStepInput& in, double dt) const {
	const double speed = std::sqrt(in.v_long * in.v_long + in.v_lat * in.v_lat);
	s.alpha_lag = RelaxedSlipAngle(in.slip_angle, speed, dt, s);
	s.angle = std::fmod(s.angle + in.omega * dt, kTau);
	const int col = s.ContactCol();

	const double c_patch = p_.tread_heat_cap / kPatches;
	const double g_air = (p_.g_air0 + p_.g_air_v * speed) / kPatches;
	const double g_tc = p_.g_tread_carcass / kPatches;
	const double air = in.air_t;

	double p_slide = 0.0, p_roll = 0.0;
	if (in.contact && in.fz > 0.0) {
		p_slide = std::fabs(in.fx * (in.omega * in.radius - in.v_long)) + std::fabs(in.fy * in.v_lat);
		const double flex = Clamp(p_.pressure_opt / (s.pressure > 1.0 ? s.pressure : 1.0), 0.5, 2.0);
		p_roll = p_.roll_loss * in.fz * std::fabs(in.omega * in.radius) * flex;
	}

	double d[3][kTireCols];
	double to_carcass = 0.0;
	for (int r = 0; r < 3; ++r) {
		for (int c = 0; c < kTireCols; ++c) {
			const double t = s.tread[r][c];
			double q = (air - t) * g_air + (s.carcass - t) * g_tc;
			to_carcass -= (s.carcass - t) * g_tc;
			q += (s.tread[r][(c + 1) % kTireCols] - t) * p_.g_ring + (s.tread[r][(c + kTireCols - 1) % kTireCols] - t) * p_.g_ring;
			if (r > 0) q += (s.tread[r - 1][c] - t) * p_.g_ring;
			if (r < 2) q += (s.tread[r + 1][c] - t) * p_.g_ring;
			if (c == col && in.contact && in.fz > 0.0) q += p_slide * p_.tread_share / 3.0 + (in.road_t - t) * p_.g_road / 3.0;
			d[r][c] = q / c_patch * dt;
		}
	}
	for (int r = 0; r < 3; ++r)
		for (int c = 0; c < kTireCols; ++c) s.tread[r][c] += d[r][c];
	const double q_carcass = p_roll + to_carcass + (air - s.carcass) * g_air * kPatches * 0.3;
	s.carcass += q_carcass / p_.carcass_heat_cap * dt;
	s.gas += (s.carcass - s.gas) * Clamp(dt / p_.gas_tau, 0.0, 1.0);
	s.pressure = p_.cold_pressure * (s.gas + kKelvin) / (p_.cold_t + kKelvin);
	s.surface_t = (s.tread[0][col] + s.tread[1][col] + s.tread[2][col]) / 3.0;
	s.depth -= p_.wear_per_mj * p_slide * dt * 1e-6;
	if (s.depth < 0.0) s.depth = 0.0;
}

}  // namespace drift
