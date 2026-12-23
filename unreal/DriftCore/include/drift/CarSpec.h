// Assembled car description - the same fields Drift Lab's CarBuilder
// produces (Drift Lab exports it as JSON), so builds made in Drift Lab's
// garage (e.g. the RWD EJ205 Legacy) drive the same here.
#pragma once

#include <string>
#include <vector>

#include "drift/Json.h"
#include "drift/Suspension.h"
#include "drift/Tire.h"

namespace drift {

enum class Layout { RWD, FWD, AWD };
enum class DiffType { Open, Lsd, Welded };

struct CarSpec {
	std::string name = "Car";
	double mass = 1300.0;
	double length = 4.4, width = 1.75, height = 1.35;
	double yaw_inertia_scale = 1.0;   // tuning: multiplies the box-formula yaw inertia
	double wheelbase = 2.5;
	double track_f = 1.48, track_r = 1.48;
	double com_from_front = 1.2;   // m behind the front axle
	double cg_height = 0.48;       // above ground
	double ride_offset = 0.0;
	double radius_f = 0.31, radius_r = 0.31;
	double wheel_inertia_f = 1.4, wheel_inertia_r = 1.4;
	double spring_f = 35000.0, spring_r = 30000.0;   // N/m wheel rate
	double bump_f = 2800.0, rebound_f = 4500.0;
	double bump_r = 2500.0, rebound_r = 4000.0;
	double arb_f = 20000.0, arb_r = 10000.0;          // N/m
	double travel = 0.20;
	// AC-style suspension (used when bumpstop_up > 0): travel is measured from the design position (bump +);
	// spring = wheel rate from design (+ progressive), droop limit bumpstop_dn below it, bump stop bumpstop_up
	// (or the packers, packer_range from full droop) above it - a stiff damped stop. Dampers are two-stage.
	struct Susp {
		double prog = 0.0;            // N/m^2: F = k x + prog x |x|
		double bumpstop_up = 0.0, bumpstop_dn = 0.0, packer_range = 0.0;
		double stop_rate = 500000.0, stop_damp = 3000.0;
		double bump_fast = 0.0, rebound_fast = 0.0, bump_thr = 0.1, rebound_thr = 0.1;   // m/s
	} susp_f, susp_r;
	TireParams tire_f, tire_r;
	SuspGeom geom_f, geom_r;           // hardpoints (AC suspensions.ini); invalid = simple vertical travel
	double rim_lock_deg = 450.0;      // steering wheel angle at full lock (half the wheel's rotation)
	double ffb_torque_ref = 99.0;     // column torque (N m) for full FFB at gain 0.9 (= AC's T/110 with the live run fit)
	double ffb_torque_exp = 1.0;      // force = (T / ref)^exp, clipped; AC's force is linear in the column torque
	double steer_lock = Deg2Rad(35.0);
	double ackermann = 0.6;
	double brake_torque = 3200.0;
	double brake_bias = 0.65;
	double handbrake_torque = 1100.0;
	Layout layout = Layout::RWD;
	double awd_front_split = 0.4;
	double center_lock_nm = 250.0;
	DiffType diff_type = DiffType::Lsd;
	double diff_power = 0.5, diff_coast = 0.3, diff_preload = 60.0;
	std::vector<double> curve_rpm, curve_nm;
	double idle_rpm = 900.0;
	double limiter_rpm = 7000.0;
	double limiter_hz = 0.0;      // AC LIMITER_HZ: fuel-cut pulses of 1/hz; 0 = 60 ms cut
	double engine_inertia = 0.18;
	int cylinders = 4;            // engine cylinder count (sound model)
	std::vector<int> firing_order{1, 3, 4, 2};   // 1-based cylinder numbers in firing sequence
	double displacement_l = 2.0;  // swept displacement, litres (sound engine model); or bore_mm/stroke_mm in JSON
	double coast_nm = 30.0;
	bool turbo = false;
	double boost_stock = 0.0, boost_target = 0.0;
	double spool_rpm = 3200.0;
	double turbo_lag_s = 0.45;
	double power_mult = 1.0;
	std::vector<double> gears{3.5, 2.1, 1.4, 1.0, 0.8};
	double reverse = 3.4;
	double final_drive = 4.1;
	double shift_time = 0.18;          // sequential/paddle shift (throttle cut) time, s
	// H-shifter gearbox. Synchro box: the selected gear only goes in once its synchro (a cone clutch,
	// synchro_nm at a firm hand) has brought the clutch disc + input shaft (gearbox_inertia, kg m^2) to
	// the new gear's speed - with the clutch pressed. Clutch not pressed: it only engages within
	// shift_window_rpm of a rev match (AC VALID_SHIFT_RPM_WINDOW), otherwise it baulks/grinds.
	// Dog box: no synchros, engages within dog_window_rpm with or without the clutch.
	bool dog_box = false;
	double synchro_nm = 25.0;
	double gearbox_inertia = 0.012;
	double shift_window_rpm = 900.0;
	double dog_window_rpm = 2500.0;
	double clutch_nm = 600.0;
	// Driveline flex: torsional stiffness / damping of prop + half shafts, at the driven wheels (N m/rad,
	// N m s/rad). 0 = rigid.
	double driveline_k = 0.0, driveline_c = 0.0;
	double cda = 0.7;
	// Aero elements (AC aero.ini style): area, position relative to the CoM (body axes), angle, and lift /
	// drag coefficient curves against angle of attack (deg). Lift + = downforce. Empty = cda drag only.
	struct Wing {
		Vec3 pos;
		double area = 1.0, angle = 0.0, cl_gain = 1.0, cd_gain = 1.0;
		std::vector<double> cl_aoa, cl, cd_aoa, cd;
	};
	std::vector<Wing> wings;
	bool has_eye = false;
	double eye[3] = {0, 0, 0};

	// Torque (N m) on the full-throttle curve at `rpm` (linear interpolation).
	double TorqueAt(double rpm) const;

	// Loads Drift Lab's exported spec JSON ({"spec": {...}} or the spec
	// itself). Missing fields keep their defaults. False + err on bad JSON.
	static bool FromJson(const std::string& text, CarSpec& out, std::string* err = nullptr);
	static void FromJsonValue(const JsonValue& v, CarSpec& out);
};

}  // namespace drift
