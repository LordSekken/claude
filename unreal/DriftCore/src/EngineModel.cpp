#include "drift/EngineModel.h"

#include <algorithm>
#include <cmath>

namespace drift {

namespace {
	constexpr double EMPi = 3.14159265358979323846;
	constexpr double EMTwoPi = 2.0 * EMPi;
	constexpr double EMCycle = 4.0 * EMPi;        // 720 crank degrees
	constexpr double EMEvo = 2.3;                // exhaust valve opens, rad after firing TDC
	constexpr double EMEvoEnd = 2.0 * EMPi + 0.45; // exhaust valve closes, rad after firing TDC

	inline double EMClamp(double x, double lo, double hi) { return x < lo ? lo : (x > hi ? hi : x); }
	inline double EMWrapCycle(double a) {
		a = std::fmod(a, EMCycle);
		return a < 0.0 ? a + EMCycle : a;
	}
	inline double EMSmooth(double t) { t = EMClamp(t, 0.0, 1.0); return t * t * (3.0 - 2.0 * t); }
	// x^1.25: two square roots are far cheaper than pow and keep the expansion decay.
	inline double EMPow125(double x) {
		const double s = std::sqrt(x > 1e-9 ? x : 1e-9);
		return x * std::sqrt(s);
	}
}  // namespace

void EngineModel::Configure(const EngineSpec& spec)
{
	spec_ = spec;
	spec_.cylinders = std::max(1, std::min(spec_.cylinders, kMaxCylinders));
	spec_.displacement_l = std::max(0.1, spec_.displacement_l);
	spec_.compression_ratio = std::max(5.0, spec_.compression_ratio);
	spec_.runner_delay_s = std::max(0.0, spec_.runner_delay_s);

	// Firing order must be a permutation of 1..N; otherwise use even 1..N.
	bool valid = true;
	bool seen[kMaxCylinders] = {};
	for (int i = 0; i < spec_.cylinders; ++i) {
		const int c = spec_.firing_order[i];
		if (c < 1 || c > spec_.cylinders || seen[c - 1]) { valid = false; break; }
		seen[c - 1] = true;
	}
	if (!valid) {
		for (int i = 0; i < kMaxCylinders; ++i) spec_.firing_order[i] = i < spec_.cylinders ? i + 1 : 0;
	}

	// Firing angle of each physical cylinder: slot s fires at 720 * s / N.
	for (int i = 0; i < kMaxCylinders; ++i) fire_angle_[i] = 0.0;
	for (int s = 0; s < spec_.cylinders; ++s) {
		const int c = spec_.firing_order[s] - 1;
		fire_angle_[c] = EMCycle * static_cast<double>(s) / spec_.cylinders;
	}

	// Small cylinder-to-cylinder flow/compression differences give the half-order lope.
	for (int c = 0; c < kMaxCylinders; ++c) {
		cyl_gain_[c] = 1.0 + 0.05 * std::sin(2.3 * static_cast<double>(c) + 0.9);
	}

	const double vd = spec_.displacement_l * 1e-3 / spec_.cylinders;   // m^3 per cylinder
	vd_m3_ = vd;
	stroke_m_ = std::cbrt(4.0 * vd / EMPi);
	vc_m3_ = vd / (spec_.compression_ratio - 1.0);
	Reset();
}

void EngineModel::Reset()
{
	crank_angle_ = 0.0;
	out_ = EngineOutput{};
}

EngineModel::State EngineModel::MakeState(const EngineInputs& in) const
{
	State st;
	const double thr = EMClamp(in.throttle, 0.0, 1.0);
	const double boost = std::max(0.0, in.boost_bar);
	// Intake manifold absolute pressure, bar: idle vacuum -> atmospheric -> boost.
	st.manifold_bar = EMClamp(0.25 + 0.75 * thr + boost * thr, 0.15, 3.5);

	// Fuel/air burned per cycle: load, overrun (pumping only) and limiter fuel cut.
	if (in.cut) st.burn = 0.03;
	else if (in.load < 0.0) st.burn = 0.10;
	else st.burn = 0.32 + 0.68 * EMClamp(in.load, 0.0, 1.2);

	const double rpm = EMClamp(in.rpm, 0.0, 20000.0);
	// Peak combustion pressure rise: air mass (manifold pressure) x fuel burned.
	st.comb_peak_bar = 28.0 * st.burn * EMClamp(st.manifold_bar, 0.2, 3.0);
	// Burn duration shrinks with rpm (fixed burn angle is longer in time at low rpm).
	st.burn_dur = 0.95 - 0.40 * EMClamp(rpm / 7500.0, 0.0, 1.0);

	// Exhaust pulse strength at blowdown: burned gas and manifold pressure.
	st.pulse_amp = (0.30 + 0.70 * st.burn) * (0.65 + 0.35 * EMClamp(st.manifold_bar, 0.0, 2.0));
	if (in.cut) st.pulse_amp *= 0.4;   // fuel cut: only the pumping pulse is left
	st.pulse_delay_angle = rpm * (EMTwoPi / 60.0) * spec_.runner_delay_s;
	st.runner_scale = 1.0 / std::max(1.0, 0.25 * spec_.cylinders);
	return st;
}

double EngineModel::CylinderPressure(double a, const EngineInputs& in, double cyl_gain) const
{
	return CylinderPressureWith(EMWrapCycle(a), MakeState(in), cyl_gain);
}

double EngineModel::CylinderPressureWith(double a, const State& st, double cyl_gain) const
{
	const double vmax = vd_m3_ + vc_m3_;
	const double vol = vc_m3_ + 0.5 * vd_m3_ * (1.0 - std::cos(a));
	const double ratio = vmax / std::max(vol, vc_m3_);
	const double pm = st.manifold_bar;

	if (a < EMPi) {
		// Power stroke: motored expansion + combustion pressure rise (Wiebe-like smooth burn).
		const double p_motored = pm * EMPow125(ratio);
		const double t = EMClamp(a / st.burn_dur, 0.0, 1.0);
		const double burn_x = EMSmooth(t);
		const double p_comb = st.comb_peak_bar * cyl_gain * burn_x * EMPow125(vc_m3_ / std::max(vol, vc_m3_));
		return p_motored + p_comb;
	}
	if (a < EMTwoPi) {
		// Exhaust stroke: blowdown from the pressure at BDC, then near atmospheric.
		const double p_bdc = pm + st.comb_peak_bar * cyl_gain * EMPow125(vc_m3_ / vmax);
		const double x = (a - EMPi) / 0.55;
		return 1.0 + (p_bdc - 1.0) / ((1.0 + x) * (1.0 + x)) + 0.03;
	}
	if (a < 3.0 * EMPi) {
		// Intake stroke: manifold pressure with a small depression.
		const double s = std::sin(EMPi * (a - EMTwoPi) / EMPi);
		return std::max(0.05, pm - 0.04 * s);
	}
	// Compression stroke: BDC manifold pressure compressed to TDC.
	return pm * EMPow125(ratio);
}

double EngineModel::ExhaustPulse(double a, const EngineInputs& in, double cyl_gain) const
{
	return ExhaustPulseWith(EMWrapCycle(a), MakeState(in), cyl_gain);
}

double EngineModel::ExhaustPulseWith(double a, const State& st, double cyl_gain) const
{
	if (a < EMEvo || a > EMEvoEnd) return 0.0;
	const double x = a - EMEvo;
	// One pulse per cylinder per cycle: sharp valve-open blowdown that decays
	// along the primary runner and exhaust stroke, closed smoothly before TDC.
	const double rise = x / (x + 0.045);
	const double fast = 1.0 / ((1.0 + x / 0.5) * (1.0 + x / 0.5));
	const double slow = 1.0 / ((1.0 + x / 1.8) * (1.0 + x / 1.8));
	const double span = EMEvoEnd - EMEvo;
	const double close = 1.0 - EMSmooth((x - (span - 1.0)) / 1.0);
	return st.pulse_amp * cyl_gain * rise * (0.75 * fast + 0.25 * slow) * close;
}

double EngineModel::TorqueAt(double a, const EngineInputs& in, double cyl_gain) const
{
	return TorqueWith(EMWrapCycle(a), MakeState(in), cyl_gain);
}

double EngineModel::TorqueWith(double a, const State& st, double cyl_gain) const
{
	const double p = CylinderPressureWith(a, st, cyl_gain);
	const double dV = 0.5 * vd_m3_ * std::sin(a);
	return (p - 1.0) * 1e5 * dV;   // Pa * m^3/rad = N m
}

double EngineModel::CollectorAt(double cycle_angle, const State& st) const
{
	double sum = 0.0;
	for (int c = 0; c < spec_.cylinders; ++c) {
		const double local = EMWrapCycle(cycle_angle - fire_angle_[c] - st.pulse_delay_angle);
		sum += ExhaustPulseWith(local, st, cyl_gain_[c]);
	}
	return sum * st.runner_scale;
}

void EngineModel::Advance(double dt, const EngineInputs& in)
{
	const int cyl = spec_.cylinders;
	const double rpm = std::max(0.0, in.rpm);
	const double omega = rpm * (EMTwoPi / 60.0);
	crank_angle_ = EMWrapCycle(crank_angle_ + omega * dt);

	const State st = MakeState(in);
	out_.crank_angle = crank_angle_;
	out_.cycle_phase = crank_angle_ / EMCycle;
	out_.firing_hz = static_cast<double>(cyl) * rpm / 120.0;
	out_.firing_slot = std::min(static_cast<int>(out_.cycle_phase * cyl), cyl - 1);
	out_.firing_cylinder = spec_.firing_order[out_.firing_slot] - 1;

	double torque = 0.0;
	double collector = 0.0;
	double intake = 0.0;
	for (int c = 0; c < cyl; ++c) {
		const double local = EMWrapCycle(crank_angle_ - fire_angle_[c]);
		const double p = CylinderPressureWith(local, st, cyl_gain_[c]);
		out_.cylinder_pressure[c] = p;
		out_.cylinder_pulse[c] = ExhaustPulseWith(local, st, cyl_gain_[c]);
		torque += (p - 1.0) * 1e5 * (0.5 * vd_m3_ * std::sin(local));
		const double delayed = EMWrapCycle(local - st.pulse_delay_angle);
		collector += ExhaustPulseWith(delayed, st, cyl_gain_[c]);
		if (local >= EMTwoPi && local < 3.0 * EMPi) {
			intake += std::sin(EMPi * (local - EMTwoPi) / EMPi);
		}
	}
	out_.torque = torque;
	out_.collector_pulse = collector * st.runner_scale;
	out_.intake_pulse = intake;
}

void EngineModel::UpdateHarmonics(const EngineInputs& in, int max_order)
{
	max_order = std::max(0, std::min(max_order, kMaxEngineOrders));
	const State st = MakeState(in);
	const int cyl = spec_.cylinders;
	constexpr int N = 64;
	double wave[N];
	double torque_sum = 0.0;
	for (int j = 0; j < N; ++j) {
		const double angle = EMCycle * static_cast<double>(j) / N;
		wave[j] = CollectorAt(angle, st);
		double tq = 0.0;
		for (int c = 0; c < cyl; ++c) {
			tq += TorqueWith(EMWrapCycle(angle - fire_angle_[c]), st, cyl_gain_[c]);
		}
		torque_sum += tq;
	}
	out_.mean_torque = torque_sum / N;

	out_.harmonics_cos[0] = 0.0;
	out_.harmonics_sin[0] = 0.0;
	out_.harmonic_amp[0] = 0.0;
	for (int k = 1; k <= kMaxEngineOrders; ++k) {
		if (k > max_order) {
			out_.harmonics_cos[k] = out_.harmonics_sin[k] = out_.harmonic_amp[k] = 0.0;
			continue;
		}
		// DFT bin k by rotating (cos, sin) across the cycle points: one sincos per order.
		const double step = EMTwoPi * static_cast<double>(k) / N;
		const double cs = std::cos(step), sn = std::sin(step);
		double cj = 1.0, sj = 0.0, re = 0.0, im = 0.0;
		for (int j = 0; j < N; ++j) {
			re += wave[j] * cj;
			im += wave[j] * sj;
			const double nc = cj * cs - sj * sn;
			sj = sj * cs + cj * sn;
			cj = nc;
		}
		const double a = (2.0 / N) * re;
		const double b = (2.0 / N) * im;
		out_.harmonics_cos[k] = a;
		out_.harmonics_sin[k] = b;
		out_.harmonic_amp[k] = std::sqrt(a * a + b * b);
	}
}

}  // namespace drift
