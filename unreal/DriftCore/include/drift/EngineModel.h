// Lightweight real-time 4-stroke engine model for sound synthesis.
//
// No gas dynamics and no tables: each cylinder has a piston volume, a
// compression/combustion/exhaust cycle and an exhaust valve blowdown pulse.
// Firing order spaces the firings over the 720 degree cycle; the collector
// sums the pulses after the primary runner delay. Outputs are the per-cylinder
// exhaust pulses, the crank torque waveform, intake pulsation and the main
// harmonic orders of the collector waveform (order k = k * rpm / 120 Hz, so
// k = cylinders is the firing frequency).
//
// Design references (MIT): AngeTheGreat/engine-sim for the cylinder/exhaust
// pulse chain, rawcommit-dev/engine-sound-synth and YigitSalihEmecen/Engine_Sim
// for driving additive synthesis from firing pulses and harmonic orders.
#pragma once

namespace drift {

constexpr int kMaxCylinders = 12;
constexpr int kMaxEngineOrders = 24;

struct EngineSpec
{
	int cylinders = 4;                 // 1..12
	int firing_order[kMaxCylinders] = {1, 3, 4, 2, 0, 0, 0, 0, 0, 0, 0, 0};   // 1-based; invalid = even 1..N
	double displacement_l = 2.0;       // total swept displacement, litres
	double idle_rpm = 900.0;
	double limiter_rpm = 7500.0;
	bool turbo = false;
	double runner_delay_s = 0.0008;    // exhaust primary runner acoustic delay
	double compression_ratio = 9.5;
};

struct EngineInputs
{
	double rpm = 900.0;
	double throttle = 0.0;             // 0..1
	double load = 0.0;                 // -1 (overrun) .. 1 (full torque)
	double boost_bar = 0.0;            // gauge boost, bar
	bool cut = false;                  // fuel cut (rev limiter)
};

struct EngineOutput
{
	double crank_angle = 0.0;          // rad, 0..4pi over one 4-stroke cycle
	double cycle_phase = 0.0;          // 0..1
	double firing_hz = 0.0;            // cylinders/2 * rpm/60
	double torque = 0.0;               // instantaneous crank torque, N m
	double mean_torque = 0.0;          // cycle mean at the last UpdateHarmonics, N m
	double collector_pulse = 0.0;      // normalised exhaust collector pressure
	double cylinder_pulse[kMaxCylinders] = {};    // exhaust port pulse per cylinder, 0..~1.5
	double cylinder_pressure[kMaxCylinders] = {}; // chamber pressure, bar abs
	double intake_pulse = 0.0;         // induction stroke pulsation, 0..~1
	int firing_slot = 0;               // 0..cylinders-1: which firing slot is active now
	int firing_cylinder = 0;           // 0-based cylinder of the active slot

	// Harmonic orders of the collector waveform over the 720 degree cycle:
	// frequency of order k is k * rpm / 120 Hz. k = cylinders is firing order.
	double harmonics_cos[kMaxEngineOrders + 1] = {};
	double harmonics_sin[kMaxEngineOrders + 1] = {};
	double harmonic_amp[kMaxEngineOrders + 1] = {};
};

class EngineModel
{
public:
	void Configure(const EngineSpec& spec);
	const EngineSpec& Spec() const { return spec_; }
	void Reset();

	/** Advances the crank by dt seconds at in.rpm and updates the instantaneous outputs. Cheap: no pow/exp. */
	void Advance(double dt, const EngineInputs& in);

	/** Recomputes the cycle-mean torque and the harmonic orders (DFT over 64 cycle points). Control rate. */
	void UpdateHarmonics(const EngineInputs& in, int max_order = kMaxEngineOrders);

	const EngineOutput& Output() const { return out_; }

	/** Instantaneous signals for one cylinder at local angle a (rad since firing TDC), 0..4pi. */
	double CylinderPressure(double local_angle, const EngineInputs& in, double cyl_gain) const;
	double ExhaustPulse(double local_angle, const EngineInputs& in, double cyl_gain) const;
	double TorqueAt(double local_angle, const EngineInputs& in, double cyl_gain) const;

private:
	struct State
	{
		double manifold_bar = 1.0;
		double burn = 0.0;
		double comb_peak_bar = 0.0;
		double pulse_amp = 0.0;
		double burn_dur = 0.7;
		double pulse_delay_angle = 0.0;
		double runner_scale = 1.0;
	};

	State MakeState(const EngineInputs& in) const;
	double CylinderPressureWith(double local_angle, const State& st, double cyl_gain) const;
	double ExhaustPulseWith(double local_angle, const State& st, double cyl_gain) const;
	double TorqueWith(double local_angle, const State& st, double cyl_gain) const;
	double CollectorAt(double cycle_angle, const State& st) const;

	EngineSpec spec_;
	EngineOutput out_;
	double crank_angle_ = 0.0;
	double fire_angle_[kMaxCylinders] = {};   // rad, per physical cylinder
	double cyl_gain_[kMaxCylinders] = {};
	double vd_m3_ = 5e-4, vc_m3_ = 5e-5, stroke_m_ = 0.086;
};

}  // namespace drift
