// Tyre model: brush-type force generation with combined slip, a rubber friction law (grip depends on
// sliding speed and tread temperature), a thermal model (rotating 3-row tread ring, carcass, inflation
// gas) with ideal-gas pressure, lateral relaxation and tread wear.
//
// TireParams keeps the car-file fields (peak mu, peak slips, sliding fraction, load sensitivity); the
// brush stiffness and friction-law floor are derived from them so existing cars behave as tuned.
#pragma once

#include "drift/Math.h"

namespace drift {

struct TireParams {
	double mu_long = 1.15;
	double mu_lat = 1.10;
	double peak_slip_ratio = 0.10;
	double peak_slip_angle = Deg2Rad(8.0);
	double tail = 0.80;        // grip left when fully sliding (8 m/s), as a fraction of peak
	double load_sens = 0.85;   // effective mu ~ (Fz/Fz_ref)^(ls-1)
	double fz_ref = 3500.0;

	// Rubber friction: mu scales with floor + (1 - floor) exp(-((log10(vs/v_peak) - shift (T - t_ref)) / width)^2).
	double fric_v_peak = 2.0;      // m/s sliding speed of peak grip at t_ref
	double fric_width = 0.8;       // decades
	double fric_shift = 0.006;     // decades per K: warmer rubber peaks at higher sliding speed
	double fric_t_ref = 50.0;      // deg C
	// Grip window of the compound around its working temperature.
	double grip_t_opt = 70.0, grip_t_width = 60.0, grip_t_loss = 0.12, grip_t_min = 0.75;  // street compound

	double camber_thrust = 0.15;      // equivalent slip angle per rad of inclination
	double camber_opt = -0.035;       // rad (top in) of best grip
	double camber_grip_k = 3.0;       // grip *= 1 - k (camber - opt)^2
	double camber_mu = 0.5;           // grip *= 1 + k * lean, lean + when the wheel leans the way its force pushes
	double pneumatic_trail = 0.035;   // m at zero slip, collapses at the limit

	double relax_len = 0.45;       // m, lateral relaxation length at low slip (halves at the limit)

	// Radial (vertical) compliance in series with the suspension spring: lets the tyre follow road
	// detail (bumps, kerbs, seams) and turns short height changes into load changes.
	double vert_stiff = 600000.0;  // N/m
	double vert_damp = 1500.0;     // N s/m

	// Thermal (lumped): tread surface ring, carcass, gas.
	double tread_heat_cap = 1200.0;    // J/K, whole tread surface layer
	double carcass_heat_cap = 3500.0;  // J/K
	double tread_share = 0.40;         // share of sliding power that heats the tread surface
	double roll_loss = 0.012;          // rolling hysteresis power = roll_loss * Fz * |v| -> carcass
	double g_air0 = 8.0, g_air_v = 2.5;  // W/K to air: still + per m/s of speed
	double g_road = 35.0;              // W/K contact column to road
	double g_tread_carcass = 100.0;    // W/K whole tread to carcass
	double g_ring = 6.0;               // W/K between neighbouring patches
	double gas_tau = 10.0;             // s, gas follows the carcass
	double cold_pressure = 26.0;       // psi at cold_t
	double cold_t = 20.0;
	double pressure_opt = 28.0;        // psi of best grip
	double pressure_grip_k = 0.6;      // grip *= 1 - k (p/p_opt - 1)^2
	double pressure_stiff_exp = 0.3;   // brush stiffness ~ (p/p_opt)^exp
	double tread_depth = 8.0;          // mm new
	double wear_per_mj = 0.15;         // mm of tread per MJ of sliding energy (Archard-style)
};

constexpr int kTireCols = 16;

// Per-wheel tyre state (thermal, relaxation, wear).
struct TireState {
	double tread[3][kTireCols];   // inner, middle, outer surface temperatures (deg C)
	double carcass = 25.0, gas = 25.0;
	double angle = 0.0;           // rotation, picks the column in the contact patch
	double alpha_lag = 0.0;       // relaxed slip angle
	double pressure = 26.0;       // psi
	double depth = 8.0;           // tread left (mm)
	double surface_t = 25.0;      // contact column mean (what the friction law sees)
	double camber = 0.0;          // set by the vehicle each step: + = top out
	double incl = 0.0;            // lean towards the car's +X (right), drives camber thrust
	int ContactCol() const;
};

// Everything the thermal / relaxation step needs about one wheel this step.
struct TireStepInput {
	double fz = 0.0, fx = 0.0, fy = 0.0;
	double v_long = 0.0, v_lat = 0.0;  // contact patch velocity (m/s)
	double omega = 0.0, radius = 0.3;
	double slip_angle = 0.0;
	double air_t = 20.0, road_t = 25.0;
	bool contact = false;
};

class TireModel {
public:
	TireModel() { Configure(TireParams()); }
	explicit TireModel(const TireParams& p) { Configure(p); }

	void Configure(const TireParams& p);
	const TireParams& Params() const { return p_; }

	void Reset(TireState& s, double temp) const;
	double LoadMuScale(double fz) const;
	// Friction-law factor (1 at v_peak, t_ref) and the compound's temperature window.
	double FrictionFactor(double v_slide, double temp) const;
	double ThermalGrip(double temp) const;
	double PressureGrip(double psi) const;
	// Pneumatic trail (m) for the slip state: full at small slip, gone once the patch slides.
	double PneumaticTrail(double slip_ratio, double slip_angle) const;

	// Returns (Fx, Fy) in newtons. slip_ratio > 0: wheel faster than ground -> +Fx (drive). slip_angle > 0:
	// patch moving to +side -> Fy negative. v_slide: sliding speed of the patch (m/s). Pure (no state change).
	Vec2 Compute(double slip_ratio, double slip_angle, double fz, double grip, double v_slide, const TireState& s) const;
	Vec2 Compute(double slip_ratio, double slip_angle, double fz, double grip = 1.0) const;

	// Slip angle the force should use: the relaxed one, advanced to this step.
	double RelaxedSlipAngle(double slip_angle, double speed, double dt, const TireState& s) const;
	// Advances thermal state, gas pressure, wear and the relaxed slip angle by dt.
	void Step(TireState& s, const TireStepInput& in, double dt) const;

private:
	TireParams p_;
	double floor_ = 0.6;   // friction-law floor fraction
};

}  // namespace drift
