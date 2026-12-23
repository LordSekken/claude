#include "drift/Vehicle.h"

#include <cmath>
#include <cstdio>
#include <utility>

namespace drift {

void SampleFootprint(World& world, const Vec3& from, const Vec3& up, const Vec3& fwd, const Vec3& right,
                     double half_width, double radius, double ray_length, FootprintGrid& out) {
	for (int row = 0; row < kFootprintRows; ++row) {
		const double dz = (row - 1) * (radius * 0.3);
		for (int col = 0; col < kFootprintCols; ++col) {
			const double dx = (col - 2) * (half_width * 0.5);
			const Vec3 fk = from + right * dx + fwd * dz;
			GroundHit& h = out.hits[row * kFootprintCols + col];
			h = world.Raycast(fk, fk - up * ray_length);
		}
	}
}

SurfaceContact ContactFromFootprint(const FootprintGrid& grid) {
	SurfaceContact c;
	double rubber = 0.0, marbles = 0.0, total = 0.0;
	for (int i = 0; i < kFootprintSamples; ++i) {
		const GroundHit& h = grid.hits[i];
		if (!h.hit) continue;
		AddSurfaceContact(c, h.surface, 1.0);
		total += 1.0;
		// The rubber layer lives on the asphalt: sample the field at each footprint point and blend it
		// over the same 5 x 3 grid as the surface weights (edges of the line blend across the tyre too).
		if (h.surface == Surface::Asphalt) {
			rubber += RubberAt(h.point);
			marbles += MarblesAt(h.point);
		}
	}
	NormalizeSurfaceContact(c);
	if (total > 0.0) {
		c.rubber = rubber / total;
		c.marbles = marbles / total;
	}
	return c;
}

namespace {
// Piecewise-linear lookup, clamped at the ends.
double Interp(const std::vector<double>& x, const std::vector<double>& y, double v) {
	if (x.empty()) return 0.0;
	if (v <= x.front()) return y.front();
	for (size_t i = 1; i < x.size(); ++i)
		if (v <= x[i]) return y[i - 1] + (y[i] - y[i - 1]) * (v - x[i - 1]) / (x[i] - x[i - 1]);
	return y.back();
}
}  // namespace

Vehicle::Vehicle(const CarSpec& spec) : spec_(spec) {
	const double L = spec_.wheelbase;
	const double rmean = (spec_.radius_f + spec_.radius_r) * 0.5;
	// Body origin sits at axle height, midway between the axles.
	com_local_ = {0.0, spec_.cg_height - rmean, -L * 0.5 + spec_.com_from_front};
	const double m = spec_.mass, w = spec_.width, h = spec_.height, l = spec_.length;
	// Inertia of a uniform box (same convention as Assetto Corsa's INERTIA).
	inertia_ = Vec3(m * (h * h + l * l) / 12.0, m * (w * w + l * l) / 12.0 * spec_.yaw_inertia_scale, m * (w * w + h * h) / 12.0);
	const double body_h = h * 0.62;
	const double clearance = 0.14 + spec_.ride_offset * 0.6;
	box_half_ = {w * 0.96 * 0.5, body_h * 0.5, l * 0.98 * 0.5};
	box_center_ = {0.0, -rmean + (clearance > 0.07 ? clearance : 0.07) + body_h * 0.5, 0.0};

	wheels_.resize(4);
	for (int i = 0; i < 4; ++i) {
		WheelState& wh = wheels_[static_cast<size_t>(i)];
		wh.front = i < 2;
		wh.left = i % 2 == 0;
		const double track = wh.front ? spec_.track_f : spec_.track_r;
		const double z = wh.front ? -L * 0.5 : L * 0.5;
		wh.radius = wh.front ? spec_.radius_f : spec_.radius_r;
		wh.travel = spec_.travel > 0.08 ? spec_.travel : 0.08;
		{
			const CarSpec::Susp& su = wh.front ? spec_.susp_f : spec_.susp_r;
			if (su.bumpstop_up > 0.0) wh.travel = su.bumpstop_up + su.bumpstop_dn;   // droop limit .. bump stop
		}
		wh.mount = {(wh.left ? -0.5 : 0.5) * track, wh.travel * 0.5, z};
		{
			// AC-style: the design position puts the wheel centre on the axle line, the bump stop bumpstop_up above.
			const CarSpec::Susp& su = wh.front ? spec_.susp_f : spec_.susp_r;
			if (su.bumpstop_up > 0.0) wh.mount.y = su.bumpstop_up;
		}
		wh.inertia = wh.front ? spec_.wheel_inertia_f : spec_.wheel_inertia_r;
		wh.spring = wh.front ? spec_.spring_f : spec_.spring_r;
		wh.bump = wh.front ? spec_.bump_f : spec_.bump_r;
		wh.rebound = wh.front ? spec_.rebound_f : spec_.rebound_r;
		wh.tire.Configure(wh.front ? spec_.tire_f : spec_.tire_r);
	}
	// Suspension geometry (AC hardpoints): wheel path, camber, bump steer and kingpin axes from the linkage.
	ffb_torque_ref = spec_.ffb_torque_ref;
	ffb_torque_exp = spec_.ffb_torque_exp;
	kin_f_.Build(spec_.geom_f);
	kin_r_.Build(spec_.geom_r);
	for (WheelState& wh : wheels_) {
		const CarSpec::Susp& su = wh.front ? spec_.susp_f : spec_.susp_r;
		if (su.bumpstop_up > 0.0) {
			// AC-style: compression 0 = droop limit, design position bumpstop_dn above it.
			wh.c_design = su.bumpstop_dn;
			continue;
		}
		const double share = wh.front ? 1.0 - spec_.com_from_front / spec_.wheelbase : spec_.com_from_front / spec_.wheelbase;
		wh.c_design = Clamp(0.5 * spec_.mass * kGravity * share / wh.spring, 0.0, wh.travel);
	}
	for (WheelState& wh : wheels_) {
		// Static radial sag is the zero of the tyre's vertical compliance: the car sits at the ride height its
		// spec was tuned with, and only changes in load around that sag move the deflection.
		const double share = wh.front ? 1.0 - spec_.com_from_front / spec_.wheelbase : spec_.com_from_front / spec_.wheelbase;
		const double kt = wh.tire.Params().vert_stiff;
		wh.tyre_deflect0 = kt > 1.0 ? 0.5 * spec_.mass * kGravity * share / kt : 0.0;
	}
	if (kin_f_.Valid() && kin_f_.MaxSteer() > 0.01)
		steer_ratio_ = std::fmin(spec_.steer_lock, kin_f_.MaxSteer()) / Deg2Rad(spec_.rim_lock_deg);
	Reset(Vec3(0, 0, 0), Mat3::Identity());
	ResetTires(air_t + 5.0);
}

void Vehicle::ResetTires(double temp) {
	for (WheelState& wh : wheels_) wh.tire.Reset(wh.ts, temp);
}

void Vehicle::Reset(const Vec3& origin, const Mat3& rot) {
	rot_ = rot;
	rot_.Orthonormalize();
	com_ = origin + rot_ * com_local_;
	vel_ = ang_vel_ = Vec3();
	for (WheelState& wh : wheels_) {
		wh.omega = 0.0;
		wh.compression = wh.prev_compression = 0.0;
		wh.tyre_deflect = wh.tyre_deflect0;
		wh.contact = false;
	}
	ffb_torque_lp_ = 0.0;
	ffb_lp_init_ = false;
	gear_ = select_gear_ = 1;
	input_omega_ = engage_time_ = 0.0;
	grinding_ = false;
	boost_ = 0.0;
	shift_timer_ = limiter_timer_ = 0.0;
	engine_omega_ = spec_.idle_rpm * kTau / 60.0;
	accumulator_ = 0.0;
}

void Vehicle::SetMotion(const Vec3& vel, const Vec3& ang_vel) {
	vel_ = vel;
	ang_vel_ = ang_vel;
}

Vec3 Vehicle::WheelCenterLocal(int i) const {
	const WheelState& wh = wheels_[static_cast<size_t>(i)];
	return wh.mount - Vec3(0, wh.travel - wh.compression, 0);
}

Vec3 Vehicle::SeatLocal() const {
	if (spec_.has_eye) return {spec_.eye[0], spec_.eye[1], spec_.eye[2]};
	const double rmean = (spec_.radius_f + spec_.radius_r) * 0.5;
	const double eye_h = spec_.height * 0.70 + spec_.ride_offset * 0.6;
	return {-spec_.width * 0.21, -rmean + eye_h, spec_.wheelbase * 0.06};
}

void Vehicle::ShiftUp() {
	if (gear_ < GearCount()) {
		gear_ += 1;
		select_gear_ = gear_;
		shift_timer_ = spec_.shift_time;
	}
}

void Vehicle::ShiftDown() {
	if (gear_ > -1) {
		gear_ -= 1;
		select_gear_ = gear_;
		shift_timer_ = spec_.shift_time;
	}
}

void Vehicle::SetGear(int gear, bool instant) {
	gear = gear < -1 ? -1 : (gear > GearCount() ? GearCount() : gear);
	select_gear_ = gear;
	grinding_ = false;
	if (gear != gear_) {
		gear_ = gear;
		shift_timer_ = instant ? 0.0 : spec_.shift_time;
	}
}

void Vehicle::SelectGear(int gear) {
	gear = gear < -1 ? -1 : (gear > GearCount() ? 0 : gear);
	if (gear == select_gear_) return;
	select_gear_ = gear;
	engage_time_ = 0.0;
	grinding_ = false;
	shift_timer_ = 0.0;
	if (gear_ != 0) {
		input_omega_ = DrivenOmega() * Ratio();   // the input shaft keeps the old gear's speed
		gear_ = 0;
	}
}

// H-shifter engagement. Sleeve travel after the speeds match: ~20 ms (synchro), ~12 ms (dogs).
void Vehicle::UpdateSelector(double dt) {
	const bool clutch_open = in.clutch > 0.6 || in.auto_clutch;
	if (gear_ != 0) {
		input_omega_ = DrivenOmega() * Ratio();
		return;
	}
	const double J = spec_.gearbox_inertia > 1e-4 ? spec_.gearbox_inertia : 1e-4;
	if (!clutch_open) {
		input_omega_ = engine_omega_;   // disc held against the flywheel
	} else {
		// Bearing/oil drag on the free input shaft (~0.6 N m): it slows over a few seconds.
		const double drag = 0.6 / J * dt;
		input_omega_ = std::fabs(input_omega_) <= drag ? 0.0 : input_omega_ - (input_omega_ > 0 ? drag : -drag);
	}
	if (select_gear_ == 0) {
		grinding_ = false;
		return;
	}
	const double target = DrivenOmega() * GearRatio(select_gear_);
	const double rpm_per = 60.0 / kTau;
	double mismatch = std::fabs(input_omega_ - target);
	if (spec_.dog_box) {
		grinding_ = mismatch * rpm_per > spec_.dog_window_rpm;
		engage_time_ = grinding_ ? 0.0 : engage_time_ + dt;
		if (engage_time_ >= 0.012) gear_ = select_gear_;
		return;
	}
	if (clutch_open) {
		// The synchro cone drags the input shaft to the gear's speed. Reverse is usually
		// unsynchronised or uses a weak brake synchro.
		const double rate = spec_.synchro_nm * (select_gear_ < 0 ? 0.3 : 1.0) / J * dt;
		input_omega_ += Clamp(target - input_omega_, -rate, rate);
		mismatch = std::fabs(input_omega_ - target);
		grinding_ = false;
		engage_time_ = mismatch * rpm_per < 30.0 ? engage_time_ + dt : 0.0;
	} else {
		// Clutch out: the synchro can't move the engine - only a rev-matched shift goes in.
		grinding_ = mismatch * rpm_per > spec_.shift_window_rpm;
		engage_time_ = grinding_ ? 0.0 : engage_time_ + dt;
	}
	if (engage_time_ >= 0.02) {
		gear_ = select_gear_;
		grinding_ = false;
	}
}

double Vehicle::EngineTorque(double rpm, double throttle) const {
	double full = spec_.TorqueAt(rpm) * spec_.power_mult;
	if (spec_.turbo) full *= (1.0 + boost_) / (1.0 + spec_.boost_stock);
	const double coast = spec_.coast_nm * Clamp(rpm / spec_.limiter_rpm, 0.15, 1.0);
	return throttle * full - (1.0 - throttle) * coast;
}

int Vehicle::Step(double dt, World& world) {
	external_ = false;   // our own physics again (e.g. after switching back from Chrono)
	const double h = 1.0 / kBodyHz;
	accumulator_ += dt;
	if (accumulator_ > 0.25) accumulator_ = 0.25;   // don't spiral after a hitch
	int steps = 0;
	while (accumulator_ >= h) {
		SubStep(h, world);
		accumulator_ -= h;
		++steps;
	}
	return steps;
}

void Vehicle::SubStep(double dt, World& world) {
	force_acc_ = torque_acc_ = Vec3();
	const Vec3 up = Up(), fwd = Forward(), right = Right();

	UpdateSteering(dt);
	UpdateSuspension(world, dt);

	// Contact-patch kinematics.
	on_road_wheels_ = 0;
	for (WheelState& wh : wheels_) {
		if (!wh.contact) continue;
		if (wh.contact && wh.contact_sample.road >= 0.5) ++on_road_wheels_;
		Vec3 wf = Rotated(fwd, up, -wh.steer);
		wf = (wf - wh.normal * wf.Dot(wh.normal)).Normalized();
		Vec3 ws = wh.normal.Cross(wf).Normalized() * -1.0;   // the car's right
		Vec3 pv = vel_ + ang_vel_.Cross(wh.point - com_);
		wh.v_long = pv.Dot(wf);
		wh.v_lat = pv.Dot(ws);
		wh.dir_f = wf;
		wh.dir_s = ws;
	}

	UpdateDrivetrain(dt);

	// Tyre heat, pressure, wear and slip relaxation, once per body step with the forces just solved.
	for (WheelState& wh : wheels_) {
		TireStepInput ti;
		ti.contact = wh.contact;
		ti.fz = wh.fz;
		ti.fx = wh.fx;
		ti.fy = wh.fy;
		ti.v_long = wh.v_long;
		ti.v_lat = wh.v_lat;
		ti.omega = wh.omega;
		ti.radius = wh.radius;
		const double vden = std::fabs(wh.v_long) > 3.0 ? std::fabs(wh.v_long) : 3.0;
		ti.slip_angle = std::atan2(wh.v_lat, vden);
		ti.air_t = air_t;
		ti.road_t = road_t;
		wh.tire.Step(wh.ts, ti, dt);
	}

	// Rubber layer: every sliding road tyre lays embedded rubber under its contact patch and throws
	// loose marbles to the outside of the slide; a rolling tyre sweeps the marbles off its own patch.
	// Runs once per body step with the solved contact and slip, so it scales with slip and wheel load.
	{
		const SurfaceModel& sm = GetSurfaceModel();
		for (WheelState& wh : wheels_) {
			if (!wh.contact || wh.surface != Surface::Asphalt || wh.fz < 1.0) continue;
			const double slide_x = wh.omega * wh.radius - wh.v_long;
			const double slide = std::sqrt(slide_x * slide_x + wh.v_lat * wh.v_lat);
			const double load = Clamp(wh.fz / (sm.rubber_load_ref > 1.0 ? sm.rubber_load_ref : 2500.0), 0.25, 1.6);
			const double slip = Clamp(slide / (sm.rubber_ref_slip > 0.1 ? sm.rubber_ref_slip : 8.0), 0.0, 1.5);
			const double force = slip * load;
			if (slide > sm.rubber_slip_min && sm.rubber_rate > 0.0) {
				AddRubber(wh.point, sm.rubber_rate * force * dt);
			}
			if (slide > sm.marble_slip_min && sm.marble_rate > 0.0) {
				// Loose rubber is thrown to the outside of the slide (the direction the contact patch
				// moves over the road), in a fan just beside the line the tyres run on.
				const Vec3 side = wh.dir_s * (wh.v_lat >= 0.0 ? 1.0 : -1.0);
				const double amount = sm.marble_rate * force * dt;
				for (int ring = 0; ring < 2; ++ring) {
					const double radius = ring == 0 ? 1.0 : 1.55;
					for (int k = -1; k <= 1; ++k) {
						const double ang = k * 0.6;   // fan +-34 deg around the slide direction
						const Vec3 off = (side * std::cos(ang) + wh.dir_f * std::sin(ang)) * radius;
						AddMarbles(wh.point + off, amount * (k == 0 ? 0.45 : 0.275));
					}
				}
			}
			if (sm.marble_clear_rate > 0.0) {
				// Rolling over marbles pushes them out of the contact patch and compacts them.
				const double sweep = sm.marble_clear_rate * load * dt;
				SweepMarbles(wh.point, sweep);
				SweepMarbles(wh.point + wh.dir_f * (wh.radius * 0.25), sweep);
				SweepMarbles(wh.point - wh.dir_f * (wh.radius * 0.25), sweep);
			}
		}
	}

	// Tyre + suspension forces.
	for (WheelState& wh : wheels_) {
		if (!wh.contact) continue;
		// Load acts along the ground normal: the suspension arms react the part
		// of the strut force that isn't (else a pitched car creeps at rest).
		Vec3 f = wh.dir_f * wh.fx + wh.dir_s * wh.fy + wh.normal * wh.fz;
		// Surface drag (loose/dusty ground, or the legacy flat model's drag): separate from the tyre's
		// grip, applied once along the tyre's forward axis. The contact value is already blended over
		// the footprint, and the legacy switch selects the legacy drag inside GetSurfaceSample.
		if (wh.contact_sample.drag > 0.0) f -= wh.dir_f * (Sign(wh.v_long) * wh.contact_sample.drag * wh.fz);
		force_acc_ += f;
		torque_acc_ += (wh.point - com_).Cross(f);
	}
	// Aero drag + rolling resistance.
	const double speed = vel_.Length();
	if (speed > 0.1) {
		if (spec_.wings.empty()) {
			force_acc_ -= vel_ * (0.5 * 1.2 * spec_.cda * speed);
		} else {
			// Aero elements: lift from the forward airflow (fades as the car goes sideways), drag along the
			// velocity; angle of attack follows the airflow's incidence (pitch, heave); forces at each element.
			const Vec3 lv = rot_.TMul(vel_);
			const double v_fwd = -lv.z;
			const double incidence = Rad2Deg(std::atan2(-lv.y, std::fabs(v_fwd) > 0.5 ? std::fabs(v_fwd) : 0.5));
			const double q_lift = 0.5 * 1.225 * v_fwd * v_fwd, q_drag = 0.5 * 1.225 * speed * speed;
			const Vec3 vdir = vel_ / speed;
			for (const CarSpec::Wing& wg : spec_.wings) {
				const double aoa = wg.angle + incidence;
				const double cl = Interp(wg.cl_aoa, wg.cl, aoa), cd = Interp(wg.cd_aoa, wg.cd, aoa);
				const Vec3 f = up * (-q_lift * wg.area * cl * wg.cl_gain) - vdir * (q_drag * wg.area * cd * wg.cd_gain);
				force_acc_ += f;
				torque_acc_ += (rot_ * wg.pos).Cross(f);
			}
		}
		force_acc_ -= vel_ * (0.012 * spec_.mass * kGravity / (speed > 1.0 ? speed : 1.0));
	}
	force_acc_ += Vec3(0, -kGravity * spec_.mass, 0);

	Integrate(dt, force_acc_, torque_acc_);
	ResolveContacts(world);

	Vec3 v_flat = vel_ - up * vel_.Dot(up);
	drift_angle_ = v_flat.Length() > 2.0 ? Rad2Deg(std::atan2(v_flat.Dot(right), v_flat.Dot(fwd))) : 0.0;
	ComputeFfb(dt);
}

Vec3 Vehicle::InvInertiaWorld(const Vec3& v) const {
	Vec3 b = rot_.TMul(v);
	b = {b.x / inertia_.x, b.y / inertia_.y, b.z / inertia_.z};
	return rot_ * b;
}

void Vehicle::Integrate(double dt, const Vec3& force, const Vec3& torque) {
	vel_ += force * (dt / spec_.mass);
	// Angular: Euler's equations in the body frame (with gyroscopic term).
	Vec3 wb = rot_.TMul(ang_vel_);
	Vec3 tb = rot_.TMul(torque);
	Vec3 iw = {inertia_.x * wb.x, inertia_.y * wb.y, inertia_.z * wb.z};
	Vec3 rhs = tb - wb.Cross(iw);
	wb += Vec3(rhs.x / inertia_.x, rhs.y / inertia_.y, rhs.z / inertia_.z) * dt;
	ang_vel_ = rot_ * wb;
	com_ += vel_ * dt;
	const double w = ang_vel_.Length();
	if (w > 1e-9) {
		rot_ = Mat3::AxisAngle(ang_vel_ / w, w * dt) * rot_;
		rot_.Orthonormalize();
	}
}

void Vehicle::ResolveContacts(World& world) {
	contacts_.clear();
	world.BodyContacts(Origin() + rot_ * box_center_, rot_, box_half_, contacts_);
	wall_contact_ = false;
	for (const BodyContact& c : contacts_) {
		if (c.depth <= 0.0) continue;
		Vec3 n = c.normal.Normalized();
		if (c.wall) wall_contact_ = true;
		// Our share of a car-car contact (the other car resolves its own).
		const double share = c.other_mass > 0.0 ? c.other_mass / (c.other_mass + spec_.mass) : 1.0;
		// Push out of the obstacle (most of the penetration per step).
		com_ += n * (c.depth * 0.8 * share);
		Vec3 r = c.point - com_;
		Vec3 vp = vel_ + ang_vel_.Cross(r) - c.other_vel;
		double vn = vp.Dot(n);
		if (vn >= 0.0) continue;
		const double e = 0.15;
		double k = 1.0 / spec_.mass + n.Dot(InvInertiaWorld(r.Cross(n)).Cross(r)) + (c.other_mass > 0.0 ? 1.0 / c.other_mass : 0.0);
		double j = -(1.0 + e) * vn / k;
		Vec3 impulse = n * j;
		// Friction (scraping along the wall).
		Vec3 vt = vp - n * vn;
		double vt_len = vt.Length();
		if (vt_len > 1e-6) {
			Vec3 t = vt / vt_len;
			double kt = 1.0 / spec_.mass + t.Dot(InvInertiaWorld(r.Cross(t)).Cross(r));
			double jt = vt_len / kt;
			const double mu = 0.35;
			if (jt > mu * j) jt = mu * j;
			impulse -= t * jt;
		}
		vel_ += impulse / spec_.mass;
		ang_vel_ += InvInertiaWorld(r.Cross(impulse));
		double dv = impulse.Length() / spec_.mass;
		last_impact_ = dv;
		if (dv > 0.8) {
			// Kick the steering wheel away from the side that hit.
			double lateral = (impulse / spec_.mass).Dot(Right());
			ffb_jolt_ = Clamp(lateral * 0.25, -0.9, 0.9);
			ffb_jolt_t_ = 0.09;
		}
	}
}

void Vehicle::UpdateSteering(double dt) {
	const double lock = spec_.steer_lock;
	double target = in.steer * lock;
	if (!in.direct_steer) {
		// Gamepad/keyboard: front wheels self-align with the direction of travel
		// when you let go (like caster) - makes counter-steer easy.
		const Vec3 fwd = Forward(), right = Right();
		const double v_long = vel_.Dot(fwd);
		if (std::fabs(v_long) > 3.0 && in.steering_assist > 0.0) {
			Vec3 front_v = vel_ + ang_vel_.Cross(fwd * (spec_.wheelbase * 0.5));
			double align = std::atan2(front_v.Dot(right), std::fabs(front_v.Dot(fwd)));
			align = Clamp(align, -lock, lock);
			target = Lerp(target, align, in.steering_assist * (1.0 - std::fabs(in.steer)));
		}
		steer_angle_ = MoveToward(steer_angle_, target, 3.2 * lock * dt);
	} else {
		steer_angle_ = Clamp(target, -lock, lock);
	}
	// Kinematic steering: rack position from the steering angle; each wheel's steer, camber and kingpin
	// axis come from the linkage at its current travel (Ackermann and bump steer are the geometry's).
	const double rack = kin_f_.Valid() ? kin_f_.RackForSteer(Clamp(steer_angle_, -kin_f_.MaxSteer(), kin_f_.MaxSteer())) : 0.0;
	for (WheelState& wh : wheels_) {
		const KinTable& kt = wh.front ? kin_f_ : kin_r_;
		if (!kt.Valid()) continue;
		const KinSample k = kt.Sample(wh.compression - wh.c_design, wh.front ? rack : 0.0, !wh.left);
		wh.steer = k.steer;
		wh.camber = k.camber;
		wh.kin_centre = k.centre;
		wh.kp_point = k.kp_point;
		wh.kp_axis = k.kp_axis;
		wh.ts.camber = k.camber;
		wh.ts.incl = wh.left ? -k.camber : k.camber;
	}
	if (kin_f_.Valid()) return;
	// Ackermann: inner wheel turns more, blended with parallel steer.
	const double L = spec_.wheelbase, t = spec_.track_f, ack = spec_.ackermann;
	for (WheelState& wh : wheels_) {
		if (!wh.front || std::fabs(steer_angle_) < 1e-4) {
			wh.steer = 0.0;
			continue;
		}
		const double r = L / std::tan(std::fabs(steer_angle_));
		const bool inner = (wh.left && steer_angle_ < 0.0) || (!wh.left && steer_angle_ > 0.0);
		const double ack_angle = inner ? std::atan(L / (r - t * 0.5)) : std::atan(L / (r + t * 0.5));
		wh.steer = Sign(steer_angle_) * Lerp(std::fabs(steer_angle_), ack_angle, ack);
	}
}

void Vehicle::UpdateSuspension(World& world, double dt) {
	const Vec3 up = Up();
	const Vec3 origin = Origin();
	// Spring + damper + bump stop force for one wheel at compression c (no anti-roll bar). Outputs the
	// linear slopes so the series tyre compliance can solve its deflection implicitly.
	auto susp_force = [&](const WheelState& wh, double c, double c_prev, double& k_eff, double& d_eff) {
		const double vel = (c - c_prev) / dt;
		const CarSpec::Susp& su = wh.front ? spec_.susp_f : spec_.susp_r;
		double f, k, dmp;
		if (su.bumpstop_up > 0.0) {
			// Spring from the design position, two-stage damper, damped bump stop / packers.
			const double x = c - wh.c_design;
			f = wh.spring * x + su.prog * x * std::fabs(x);
			k = wh.spring + 2.0 * su.prog * std::fabs(x);
			const double slow = vel > 0.0 ? wh.bump : wh.rebound;
			const double fast = vel > 0.0 ? su.bump_fast : su.rebound_fast;
			const double thr = vel > 0.0 ? su.bump_thr : su.rebound_thr;
			const double av = std::fabs(vel);
			if (fast > 0.0 && av > thr) {
				f += Sign(vel) * (slow * thr + fast * (av - thr));
				dmp = fast;
			} else {
				f += Sign(vel) * slow * av;
				dmp = slow;
			}
			const double stop = su.packer_range > 0.0 ? std::fmin(su.packer_range, wh.travel) : wh.travel;
			const double into = c - stop * 0.999;
			if (into > 0.0) {
				f += su.stop_rate * into + (vel > 0.0 ? su.stop_damp * vel : 0.0);
				k += su.stop_rate;
				if (vel > 0.0) dmp += su.stop_damp;
			}
		} else {
			const double damp = vel > 0.0 ? wh.bump : wh.rebound;
			f = wh.spring * c + damp * vel;
			k = wh.spring;
			dmp = damp;
			if (c > wh.travel * 0.92) {
				f += (c - wh.travel * 0.92) * wh.spring * 12.0;   // bump stop
				k += wh.spring * 12.0;
			}
		}
		k_eff = k;
		d_eff = dmp;
		return f;
	};

	// Footprint sampling: a 5 x 3 grid across the tyre width and along the contact patch. Each ray gives
	// the mesh height plus the surface's authored height offset at that point; the wheel takes the
	// averaged point and normal from the five cross samples (road-height footprint), and blends the
	// surface contacts of all 15 samples into one contact: grip curve, roughness and drag. A kerb edge,
	// paint line or coarse patch therefore affects one side of the footprint first and blends across
	// the tyre width as the wheel crosses it, instead of flipping at the centre point.
	Vec3 fwd_h = Forward() - up * Forward().Dot(up);
	Vec3 right_h = Right() - up * Right().Dot(up);
	if (fwd_h.Length() > 1e-4) fwd_h = fwd_h.Normalized();
	if (right_h.Length() > 1e-4) right_h = right_h.Normalized();
	double c_rigid[4] = {0.0, 0.0, 0.0, 0.0};
	for (int wi = 0; wi < 4; ++wi) {
		WheelState& wh = wheels_[static_cast<size_t>(wi)];
		const Vec3 from = origin + rot_ * (wh.mount + Vec3(wh.kin_centre.x, 0.0, wh.kin_centre.z));
		const double length = wh.travel + wh.radius;
		wh.prev_compression = wh.compression;
		FootprintGrid grid;
		SampleFootprint(world, from, up, fwd_h, right_h, wh.half_width, wh.radius, length, grid);
		// The road-height cross: centre, right, left, front, back (same five samples as before).
		const int gi[5] = {kFootprintCols + 2, kFootprintCols + 4, kFootprintCols + 0, 2 * kFootprintCols + 2, 2};
		Vec3 pts[5], mesh_pts[5];
		bool ok[5] = {false, false, false, false, false};
		Vec3 nrm;
		Vec3 avg;
		int hits = 0;
		for (int k = 0; k < 5; ++k) {
			const GroundHit& hit = grid.hits[gi[k]];
			if (!hit.hit) continue;
			ok[k] = true;
			pts[k] = hit.point + up * SurfaceHeightOffset(hit.surface, hit.point);
			mesh_pts[k] = hit.point;
			nrm += hit.normal;
			avg += pts[k];
			++hits;
			if (k == 0) wh.surface = hit.surface;
		}
		if (!ok[0]) {
			wh.contact = false;
			wh.contact_sample = MakeSurfaceContact(wh.surface);
			wh.compression = 0.0;
			wh.tyre_deflect = wh.tyre_deflect0;
			wh.fz = 0.0;
			continue;
		}
		wh.contact = true;
		wh.contact_sample = ContactFromFootprint(grid);
		wh.point = avg * (1.0 / hits);
		Vec3 normal;
		if (ok[1] && ok[2] && ok[3] && ok[4]) {
			// Plane through the mesh footprint: captures road slope and the tilt of a kerb edge. The
			// mm-scale texture offsets are height detail, not a tilt of the car's load vector.
			Vec3 fn = (mesh_pts[4] - mesh_pts[3]).Cross(mesh_pts[1] - mesh_pts[2]);
			if (fn.Length() > 1e-9) normal = fn.Normalized();
		}
		if (normal.Length() < 0.5) normal = nrm.Length() > 1e-9 ? nrm.Normalized() : up;
		if (normal.Dot(up) < 0.0) normal = normal * -1.0;
		wh.normal = normal;
		const double dist = (from - wh.point).Dot(up);
		const bool ac_susp = (wh.front ? spec_.susp_f : spec_.susp_r).bumpstop_up > 0.0;
		const double cmax = ac_susp ? wh.travel + 0.08 : wh.travel;
		c_rigid[wi] = Clamp(length - dist, 0.0, cmax);
	}

	// Radial compliance in series with the suspension: the road height sets the rigid wheel position; the
	// tyre deflects on its vertical spring-damper (vert_stiff/vert_damp) and the remaining travel loads
	// the suspension spring. Solved implicitly per wheel so fast kerb/seam edges are stable at 480 Hz.
	for (WheelState& wh : wheels_) {
		if (!wh.contact) continue;
		const int wi = static_cast<int>(&wh - wheels_.data());
		const double d_prev = wh.tyre_deflect;
		const double c_trial = c_rigid[wi] - d_prev + wh.tyre_deflect0;
		double k_eff = wh.spring, damp_eff = wh.bump;
		const double f0 = susp_force(wh, c_trial, wh.prev_compression, k_eff, damp_eff);
		const TireParams& tp = wh.tire.Params();
		const double kt = tp.vert_stiff, ct = tp.vert_damp;
		const double denom = k_eff + kt + (damp_eff + ct) / dt;
		const double delta = denom > 1e-6 ? (f0 - kt * d_prev) / denom : 0.0;
		wh.tyre_deflect = Clamp(d_prev + delta, 0.0, 0.2);   // a tyre pushes, it cannot pull
		const bool ac_susp = (wh.front ? spec_.susp_f : spec_.susp_r).bumpstop_up > 0.0;
		wh.compression = Clamp(c_rigid[wi] - wh.tyre_deflect + wh.tyre_deflect0, 0.0, ac_susp ? wh.travel + 0.08 : wh.travel);
	}

	// Spring + damper + anti-roll bars.
	for (int axle = 0; axle < 2; ++axle) {
		WheelState& l = wheels_[static_cast<size_t>(axle * 2)];
		WheelState& r = wheels_[static_cast<size_t>(axle * 2 + 1)];
		const double arb = axle == 0 ? spec_.arb_f : spec_.arb_r;
		const double arb_f = arb * (l.compression - r.compression);
		for (int k = 0; k < 2; ++k) {
			WheelState& wh = k == 0 ? l : r;
			if (!wh.contact) continue;
			double k_eff, d_eff;
			double f = susp_force(wh, wh.compression, wh.prev_compression, k_eff, d_eff);
			f += k == 0 ? arb_f : -arb_f;
			const double tilt = up.Dot(wh.normal);
			wh.fz = (f > 0.0 ? f : 0.0) * (tilt > 0.2 ? tilt : 0.2);
		}
	}
}

double Vehicle::Ratio() const { return GearRatio(gear_); }

double Vehicle::GearRatio(int gear) const {
	if (gear == 0) return 0.0;
	const double g = gear < 0 ? -spec_.reverse : spec_.gears[static_cast<size_t>(gear - 1)];
	return g * spec_.final_drive;
}

double Vehicle::DrivenOmega() const {
	const double f = (wheels_[0].omega + wheels_[1].omega) * 0.5;
	const double r = (wheels_[2].omega + wheels_[3].omega) * 0.5;
	switch (spec_.layout) {
		case Layout::FWD: return f;
		case Layout::RWD: return r;
		case Layout::AWD: break;
	}
	return f * spec_.awd_front_split + r * (1.0 - spec_.awd_front_split);
}

// Splits torque 50/50 then applies a clutch-type LSD locking torque that
// resists speed difference: preload + ramp * |input torque| (power / coast).
void Vehicle::AxleDiff(WheelState& l, WheelState& r, double t_in, double dt) const {
	l.drive_torque += t_in * 0.5;
	r.drive_torque += t_in * 0.5;
	if (spec_.diff_type == DiffType::Open) return;
	double cap = 1.0e7;
	if (spec_.diff_type == DiffType::Lsd) {
		const double ramp = t_in >= 0.0 ? spec_.diff_power : spec_.diff_coast;
		cap = spec_.diff_preload + ramp * std::fabs(t_in) * 2.0;
	}
	const double dw = l.omega - r.omega;
	const double t_eq = dw / (dt * (1.0 / l.inertia + 1.0 / r.inertia));
	const double t_lock = Clamp(t_eq, -cap, cap);
	l.drive_torque -= t_lock;
	r.drive_torque += t_lock;
}

void Vehicle::CenterCoupling(double t_out, double dt) {
	const double f = (wheels_[0].omega + wheels_[1].omega) * 0.5;
	const double r = (wheels_[2].omega + wheels_[3].omega) * 0.5;
	const double i_f = wheels_[0].inertia + wheels_[1].inertia;
	const double i_r = wheels_[2].inertia + wheels_[3].inertia;
	const double cap = spec_.center_lock_nm + 0.25 * std::fabs(t_out);
	const double t_eq = (f - r) / (dt * (1.0 / i_f + 1.0 / i_r));
	const double t_lock = Clamp(t_eq, -cap, cap) * 0.5;
	wheels_[0].drive_torque -= t_lock;
	wheels_[1].drive_torque -= t_lock;
	wheels_[2].drive_torque += t_lock;
	wheels_[3].drive_torque += t_lock;
}

Vec2 Vehicle::TireForce(WheelState& wh, double omega, double dt) const {
	const double vden = std::fabs(wh.v_long) > 3.0 ? std::fabs(wh.v_long) : 3.0;
	const double sr = (omega * wh.radius - wh.v_long) / vden;
	const double speed = std::sqrt(wh.v_long * wh.v_long + wh.v_lat * wh.v_lat);
	const double sa = wh.tire.RelaxedSlipAngle(std::atan2(wh.v_lat, vden), speed, dt, wh.ts);
	const double slide_x = omega * wh.radius - wh.v_long;
	const double v_slide = std::sqrt(slide_x * slide_x + wh.v_lat * wh.v_lat);
	wh.slip_ratio = sr;
	wh.slip_angle = sa;
	// Surface curve evaluated on the blended footprint contact: static at standstill, dynamic once the
	// patch slides at slip_speed. Grip is separate from the contact's roughness and drag.
	const double grip = SurfaceContactGrip(wh.contact_sample, v_slide);
	wh.surface_grip = grip;
	wh.contact_sample.grip = grip;
	return wh.tire.Compute(sr, sa, wh.fz, grip, v_slide, wh.ts);
}

// Implicit wheel-spin solve: stable with stiff tyres at a modest rate.
void Vehicle::SolveWheel(WheelState& wh, double brake_t, double dt) {
	if (!wh.contact) {
		wh.omega += wh.drive_torque / wh.inertia * dt;
		wh.omega = MoveToward(wh.omega, 0.0, brake_t / wh.inertia * dt + 0.5 * dt);
		wh.fx = wh.fy = 0.0;
		return;
	}
	const double w0 = wh.omega;
	const Vec2 f0 = TireForce(wh, w0, dt);
	const double eps = 0.05;
	const Vec2 f1 = TireForce(wh, w0 + eps, dt);
	double k = (f1.x - f0.x) / eps;   // dFx/domega
	if (k < 0.0) k = 0.0;
	const double denom = wh.inertia + dt * wh.radius * k;
	double w1 = w0 + dt * (wh.drive_torque - wh.radius * f0.x) / denom;
	const double dw_brake = brake_t * dt / denom;
	if (std::fabs(w1) <= dw_brake) w1 = 0.0;
	else w1 -= Sign(w1) * dw_brake;
	wh.omega = w1;
	const Vec2 f = TireForce(wh, w1, dt);
	wh.fx = f.x;
	wh.fy = f.y;
}

// Driver aids between the pedals and the drivetrain: auto shift / reverse,
// turbo spool, limiter cut, shift throttle lift, idle control, auto clutch.
// Shared by DriftCore's own drivetrain and external physics (ControlStep).
void Vehicle::DriverControls(double dt, double& throttle, double& brake, double& engage) {
	const double limiter = spec_.limiter_rpm, idle = spec_.idle_rpm;
	const double rpm_now = Rpm();

	auto_shift_cooldown_ -= dt;
	UpdateSelector(dt);
	if (in.auto_shift && shift_timer_ <= 0.0 && gear_ > 0 && auto_shift_cooldown_ <= 0.0) {
		if (rpm_now > limiter * 0.97 && gear_ < GearCount()) {
			ShiftUp();
			auto_shift_cooldown_ = 0.8;
		} else if (rpm_now < limiter * 0.42 && gear_ > 1) {
			ShiftDown();
			auto_shift_cooldown_ = 0.8;
		}
	}
	throttle = in.throttle;
	brake = in.brake;
	if (in.auto_shift) {
		const double v_fwd = vel_.Dot(Forward());
		if (gear_ >= 1 && in.brake > 0.3 && in.throttle < 0.05 && v_fwd < 0.5) gear_ = select_gear_ = -1;
		else if (gear_ == -1 && in.throttle > 0.3 && v_fwd > -0.5) gear_ = select_gear_ = 1;
		if (gear_ == -1) {
			throttle = in.brake;
			brake = in.throttle;
		}
	}

	if (spec_.turbo) {
		const double spool = SmoothStep(spec_.spool_rpm * 0.6, spec_.spool_rpm * 1.1, rpm_now);
		const double target = spec_.boost_target * spool * throttle;
		boost_ += (target - boost_) * (dt / spec_.turbo_lag_s < 1.0 ? dt / spec_.turbo_lag_s : 1.0);
	}

	// Fuel cut: AC pulses at LIMITER_HZ (BDC Miata: 33 Hz, the fast "brap"); otherwise 60 ms.
	// (External physics runs its own limiter at its physics rate - see ControlStep.)
	if (!external_ && rpm_now > limiter && limiter_timer_ <= 0.0) limiter_timer_ = spec_.limiter_hz > 1.0 ? 1.0 / spec_.limiter_hz : 0.06;
	if (limiter_timer_ > 0.0) {
		limiter_timer_ -= dt;
		throttle = 0.0;
	}
	if (shift_timer_ > 0.0) {
		shift_timer_ -= dt;
		throttle *= 0.15;
	}
	if (rpm_now < idle) {
		const double idle_t = Clamp((idle - rpm_now) / 250.0, 0.0, 0.6);
		if (idle_t > throttle) throttle = idle_t;
	}

	engage = 1.0 - in.clutch;
	const double ratio = Ratio();
	if (in.auto_clutch) {
		double launch = Clamp((rpm_now - idle * 1.1) / 1800.0, 0.0, 1.0);
		const double wheel_rpm = std::fabs(DrivenOmega()) * std::fabs(ratio) * 60.0 / kTau;
		if (wheel_rpm > idle * 1.1) launch = 1.0;
		if (launch < engage) engage = launch;
	}
	if (in.anti_stall && !in.auto_clutch) {
		// Fully slipping at 55 % of idle, fully engaged again at 95 %: a spin or a low-gear pull-away
		// drags the revs down to idle instead of killing the engine.
		const double keep = Clamp((rpm_now - idle * 0.55) / (idle * 0.4), 0.0, 1.0);
		if (keep < engage) engage = keep;
	}
	if (gear_ == 0 || shift_timer_ > 0.0) engage = 0.0;
}

Vehicle::Controls Vehicle::ControlStep(double dt) {
	external_ = true;
	UpdateSteering(dt);
	Controls c;
	DriverControls(dt, c.throttle, c.brake, c.engage);
	c.steer_angle = steer_angle_;
	c.handbrake = in.handbrake;
	c.gear = gear_;
	return c;
}

void Vehicle::ApplyExternal(const ExternalState& s, double dt) {
	rot_ = s.rot;
	com_ = s.origin + rot_ * com_local_;
	vel_ = s.vel;
	ang_vel_ = s.ang_vel;
	engine_omega_ = s.rpm * kTau / 60.0;
	on_road_wheels_ = 0;
	double slip_sum = 0.0, fz_sum = 0.0;
	for (int i = 0; i < 4; ++i) {
		WheelState& wh = wheels_[static_cast<size_t>(i)];
		const ExternalWheel& e = s.wheel[i];
		wh.prev_compression = wh.compression;
		wh.compression = Clamp(e.center_local.y - (wh.mount.y - wh.travel), 0.0, wh.travel + 0.1);
		wh.steer = e.steer;
		wh.omega = e.omega;
		wh.spin = std::fmod(e.spin, kTau);
		wh.contact = e.contact;
		wh.point = e.point;
		wh.fz = e.fz;
		wh.fx = e.fx;
		wh.fy = e.fy;
		wh.slip_ratio = e.slip_ratio;
		wh.slip_angle = e.slip_angle;
		wh.surface = e.surface;
		wh.contact_sample = e.has_contact ? e.contact_sample : MakeSurfaceContact(e.surface);
		if (wh.contact && wh.contact_sample.road >= 0.5) ++on_road_wheels_;
		if (wh.front && wh.contact) slip_sum += wh.slip_angle * wh.fz, fz_sum += wh.fz;
	}
	const Vec3 up = Up(), fwd = Forward(), right = Right();
	const Vec3 v_flat = vel_ - up * vel_.Dot(up);
	drift_angle_ = v_flat.Length() > 2.0 ? Rad2Deg(std::atan2(v_flat.Dot(right), v_flat.Dot(fwd))) : 0.0;

	// Force feedback: the same AC chain as ComputeFfb (filter, dynamic damping, low-speed gain,
	// min-force floor, gain, post-process curve). rack_force_ref <= 0 and steer_torque_ref <= 0 selects
	// our own kingpin torque (ComputeFfb).
	if (s.rack_force_ref <= 0.0 && s.steer_torque_ref <= 0.0) {
		ComputeFfb(dt);
		return;
	}
	ffb_time_ += dt;
	const double speed = Speed();
	FfbCommon(dt);
	double x = 0.0;
	if (s.steer_torque_ref > 0.0) {
		// Physical column torque from the external model: filter + dynamic damping, then the shared chain.
		const double col = FfbFilter(s.steer_torque, dt) + FfbGyroTorque();
		const double ax = std::pow(std::fabs(col) / s.steer_torque_ref, s.steer_torque_exp > 0.1 ? s.steer_torque_exp : 1.0);
		x = col < 0.0 ? -ax : ax;
	} else {
		x = s.rack_force / s.rack_force_ref;
	}
	double f = FfbShape(x, speed * 3.6);
	if (ffb_jolt_t_ > 0.0) {
		ffb_jolt_t_ -= dt;
		f += ffb_jolt_;
	}
	ffb_force_ = Clamp(f, -1.0, 1.0);
	ffb_damper_ = Clamp(ffb.damper_gain, 0.0, 1.0) * Lerp(Clamp(ffb.damper_min_level, 0.0, 1.0), 1.0, Clamp(1.0 - speed * 3.6 / 10.0, 0.0, 1.0));
	ffb_spring_ = 0.0;   // AC has no spring effect (InputDevice::initFF: constant force + damper only)
}

double Vehicle::FfbFilter(double col, double dt) {
	// AC FILTER_FF (owner 0.04): 1-pole on the column torque at AC's 333 Hz physics rate.
	// new = (1 - f) * col + f * previous; f = 0 lets the torque straight through.
	if (!ffb_lp_init_) {
		ffb_torque_lp_ = col;
		ffb_lp_init_ = true;
		return col;
	}
	const double f = Clamp(ffb.filter, 0.0, 0.9);
	if (f <= 0.0) {
		ffb_torque_lp_ = col;
		return col;
	}
	const double keep = std::pow(f, dt * 333.0);
	ffb_torque_lp_ = keep * ffb_torque_lp_ + (1.0 - keep) * col;
	return ffb_torque_lp_;
}

double Vehicle::FfbGyroTorque() const {
	// ACC dynamic damping / AC gyro: gyroscopic torque of the spinning front wheels opposing the
	// steering rate. AC/ACC form: steering rate x (|wFL| + |wFR|) x I_wheel x gain. The constant is scaled
	// to the rim's full-force torque so dynamic damping 0..1 reads like ACC's slider.
	if (ffb.dynamic_damping <= 0.0) return 0.0;
	double inertia = 0.0, omega = 0.0;
	int n = 0;
	for (const WheelState& wh : wheels_) {
		if (!wh.front) continue;
		inertia += wh.inertia;
		omega += std::fabs(wh.omega);
		++n;
	}
	if (n == 0) return 0.0;
	inertia /= n;
	constexpr double kDynamicDampingNm = 0.30;   // N m per (dynamic_damping x I x |w| x steer rate)
	return -ffb.dynamic_damping * kDynamicDampingNm * inertia * omega * ffb_steer_rate_;
}

double Vehicle::FfbPost(double x) const {
	// AC ff_post_process: LUT (|x| -> value, sign kept) or gamma |x|^gamma.
	const double a = std::fabs(x);
	double y = a;
	if (ffb_lut_.size() >= 2) {
		if (a <= ffb_lut_.front().first) {
			y = ffb_lut_.front().second;
		} else if (a >= ffb_lut_.back().first) {
			y = ffb_lut_.back().second;
		} else {
			for (size_t i = 1; i < ffb_lut_.size(); ++i) {
				if (a <= ffb_lut_[i].first) {
					const std::pair<double, double>& p = ffb_lut_[i - 1];
					const std::pair<double, double>& q = ffb_lut_[i];
					const double dx = q.first - p.first;
					y = dx > 1e-12 ? p.second + (q.second - p.second) * (a - p.first) / dx : q.second;
					break;
				}
			}
		}
	} else if (ffb.gamma > 0.01 && std::fabs(ffb.gamma - 1.0) > 1e-9) {
		y = std::pow(a, ffb.gamma);
	}
	return x < 0.0 ? -y : y;
}

double Vehicle::FfbShape(double x, double speed_kmh) const {
	// AC order (Car::onTyresStepCompleted -> DICarControl::sendFF -> FFPostProcessor):
	// 1. LOW_SPEED_FF reduction below 3 km/h on lastFF, 2. minimum-force floor ramped in over
	// 1 -> 6 km/h (clamp((kmh - 1) * 0.2)) before the gain, 3. gain, 4. post-process LUT/gamma.
	// AC has no whole-force low-speed fade; ffb_fade_ stays for the helper's deadzone lift only.
	if (ffb.low_speed_kmh > 1e-6 && speed_kmh < ffb.low_speed_kmh) {
		x *= Lerp(Clamp(ffb.low_speed_min, 0.0, 1.0), 1.0, Clamp(speed_kmh / ffb.low_speed_kmh, 0.0, 1.0));
	}
	const double m = Clamp(ffb.min_force, 0.0, 0.5) * ffb_fade_;
	if (std::fabs(x) < m) x = x < 0.0 ? -m : (x > 0.0 ? m : 0.0);
	x *= Clamp(ffb.gain, 0.0, 2.0);
	return FfbPost(x);
}

bool Vehicle::LoadFfbLut(const char* path) {
	ffb_lut_.clear();
	if (!path || !path[0]) return false;
	std::FILE* fp = std::fopen(path, "r");
	if (!fp) return false;
	char line[256];
	while (std::fgets(line, sizeof(line), fp)) {
		const char* p = line;
		while (*p == ' ' || *p == '\t') ++p;
		if (*p == '#' || *p == ';' || *p == '\0' || *p == '\r' || *p == '\n') continue;
		double xin = 0.0, xout = 0.0;
		if (std::sscanf(p, "%lf|%lf", &xin, &xout) != 2 && std::sscanf(p, "%lf %lf", &xin, &xout) != 2) continue;
		if (!(xin >= 0.0 && xin <= 1.0) || !(xout >= 0.0 && xout <= 1.0)) continue;
		if (!ffb_lut_.empty() && xin <= ffb_lut_.back().first) continue;
		ffb_lut_.emplace_back(xin, xout);
	}
	std::fclose(fp);
	if (ffb_lut_.size() < 2) {
		ffb_lut_.clear();
		return false;
	}
	return true;
}

void Vehicle::FfbCommon(double dt) {
	const double speed = Speed();
	const double kmh = speed * 3.6;
	// ACC sendFF / AC MIN_FF ramp: clamp((kmh - 1) * 0.2, 0, 1). AC uses it on the minimum-force floor
	// only (no whole-force fade). DriftCore also passes it to the helper for its optional deadzone lift.
	ffb_fade_ = Clamp((kmh - 1.0) * 0.2, 0.0, 1.0);

	// Vertical acceleration (body heave) for the AC road buzz, smoothed over 20 ms.
	int fronts = 0;
	double steer = 0.0;
	for (const WheelState& wh : wheels_) {
		if (!wh.front) continue;
		steer += wh.steer;
		++fronts;
	}
	if (fronts > 0) steer /= fronts;
	const bool have = ffb_have_prev_ && dt > 1e-6;
	const double vert_g = have ? (vel_ - ffb_prev_vel_).Dot(Up()) / dt / kGravity : 0.0;
	ffb_vert_g_ += (vert_g - ffb_vert_g_) * Clamp(dt / 0.02, 0.0, 1.0);
	// Steering moves once per frame but this runs every substep: smooth the rate over 20 ms too.
	const double raw_rate = have ? (steer - ffb_prev_steer_) / dt : 0.0;
	ffb_steer_rate_ += (raw_rate - ffb_steer_rate_) * Clamp(dt / 0.02, 0.0, 1.0);
	ffb_prev_vel_ = vel_;
	ffb_prev_steer_ = steer;
	ffb_have_prev_ = true;

	// Vibrations as AC builds them (Car::pollControls), faded in over the first 1 m/s. The helper adds
	// them to the force and scales both by the gain, so amps here are in full-force units.
	const double on = Clamp(speed, 0.0, 1.0);
	const double fx = Clamp(ffb.gain, 0.0, 2.0);
	double fronts_loaded = fronts > 0 ? 1.0 : 0.0, slip = 0.0;
	double vib_gain = 0.0, vib_len_sum = 0.0;
	int vib_n = 0;
	for (const WheelState& wh : wheels_) {
		if (wh.front && wh.fz < 1.0) fronts_loaded = 0.0;
		if (!wh.contact) continue;
		// AC Car::pollControls: a wheel on a surface with VIBRATION_GAIN / VIBRATION_LENGTH asks for the
		// rumble channel; the channel takes the max gain and the mean wavelength of those wheels.
		const SurfaceContact& cs = wh.contact_sample;
		if (cs.vib_gain > 1e-6 && cs.vib_len > 1e-6) {
			vib_gain = std::fmax(vib_gain, cs.vib_gain);
			vib_len_sum += cs.vib_len;
			++vib_n;
		}
		// Normalised slip (1 = at the tyre's peak), any wheel.
		const TireParams& tp = wh.tire.Params();
		const double nd = std::hypot(wh.slip_angle / tp.peak_slip_angle, wh.slip_ratio / tp.peak_slip_ratio);
		slip = std::fmax(slip, 0.75 * nd);
	}
	if (slip <= 1.0) slip *= slip;
	// Rumble (AC curbs): sawtooth over distance, amplitude = surface VIBRATION_GAIN, wavelength =
	// surface VIBRATION_LENGTH (kerb 1.5 m), gated by the front loads and speed like AC.
	FfbVib& vk = ffb_vib_[kVibKerb];
	vk.wave = FfbWave::Saw;
	const double vib_len = vib_n > 0 ? vib_len_sum / vib_n : 1.5;
	vk.amp = vib_gain > 0.0 && fronts_loaded > 0.0 ? ffb.kerb_effects * Clamp(vib_gain, 0.0, 1.0) * on * fx : 0.0;
	vk.hz = Clamp(speed / vib_len, 1.0, 200.0);
	// Road (AC gforce / ACC road effects): sin(30 rad per metre travelled) x |body vertical g|. That
	// is the real road detail (coarse asphalt, paving, seams) coming up through the suspension.
	FfbVib& vr = ffb_vib_[kVibRoad];
	vr.wave = FfbWave::Sine;
	vr.amp = ffb.road_effects * Clamp(std::fabs(ffb_vert_g_), 0.0, 1.0) * on * fx;
	vr.hz = Clamp(speed * 30.0 / kTau, 1.0, 200.0);
	// Tyre slip (AC slips): 0.4 x (0.75 x normalised slip)^2 (linear past 1), 120 rad/s = 19 Hz.
	FfbVib& vs = ffb_vib_[kVibSlip];
	vs.wave = FfbWave::Sine;
	vs.amp = ffb.slip_effects * Clamp(0.4 * slip, 0.0, 1.0) * on * fx;
	vs.hz = 120.0 / kTau;
	// ABS (AC: 100 Hz square while ABS acts): DriftCore has no ABS, so the slot stays silent.
	ffb_vib_amp_ = 0.0;
	ffb_vib_hz_ = 0.0;
	for (const FfbVib& v : ffb_vib_) {
		if (v.amp > ffb_vib_amp_) {
			ffb_vib_amp_ = v.amp;
			ffb_vib_hz_ = v.hz;
		}
	}
}

void Vehicle::UpdateDrivetrain(double dt) {
	const double idle = spec_.idle_rpm;
	double throttle = 0.0, brake = 0.0, engage = 0.0;
	DriverControls(dt, throttle, brake, engage);
	const double ratio = Ratio();
	const double rpm_now = Rpm();
	// Starter: a stalled engine cranks back to idle once it's declutched (clutch
	// in, neutral, or auto clutch). Idle throttle alone makes almost no torque
	// near 0 rpm, so it used to take ages to come back.
	if (rpm_now < idle * 0.5 && engage < 0.1) {
		const double idle_w = idle * kTau / 60.0;
		engine_omega_ += (idle_w - engine_omega_) * Clamp(dt / 0.3, 0.0, 1.0);
	}

	const double ie = spec_.engine_inertia;
	const bool front_driven = spec_.layout != Layout::RWD;
	const bool rear_driven = spec_.layout != Layout::FWD;
	const double front_share = spec_.layout == Layout::FWD ? 1.0 : (spec_.layout == Layout::AWD ? spec_.awd_front_split : 0.0);
	double i_driven = 0.0;
	for (const WheelState& wh : wheels_) {
		if ((wh.front && front_driven) || (!wh.front && rear_driven)) i_driven += wh.inertia;
	}
	const double hb = in.handbrake * spec_.handbrake_torque;
	const double bt = brake * spec_.brake_torque;
	const double bias = spec_.brake_bias;

	const double sub_dt = dt / kWheelSubsteps;
	double acc_fx[4] = {0, 0, 0, 0}, acc_fy[4] = {0, 0, 0, 0};
	for (int s = 0; s < kWheelSubsteps; ++s) {
		const double te = EngineTorque(Rpm(), throttle);
		double t_clutch = 0.0;
		if (spec_.driveline_k > 0.0) {
			// Flexible driveline: engine -clutch- gearbox input (own inertia) -ratio- shaft spring - diffs.
			const double ig = spec_.gearbox_inertia > 1e-4 ? spec_.gearbox_inertia : 1e-4;
			if (ratio != box_ratio_) {   // new gear meshed: the input shaft turns with the output
				if (std::fabs(ratio) > 0.0) box_omega_ = (DrivenOmega() + 0.0) * ratio;
				box_ratio_ = ratio;
			}
			if (engage > 0.0) {
				const double t_eq = (engine_omega_ - box_omega_) / (sub_dt * (1.0 / ie + 1.0 / ig));
				const double cap = spec_.clutch_nm * engage;
				t_clutch = Clamp(t_eq, -cap, cap);
			}
			double t_shaft = 0.0;
			if (std::fabs(ratio) > 0.0) {
				const double rel = box_omega_ / ratio - DrivenOmega();
				// Semi-implicit: the twist this substep counts in the spring force.
				shaft_twist_ += rel * sub_dt;
				t_shaft = spec_.driveline_k * shaft_twist_ + spec_.driveline_c * rel;
			} else {
				shaft_twist_ = 0.0;
			}
			box_omega_ += (t_clutch - (std::fabs(ratio) > 0.0 ? t_shaft / ratio : 0.0)) / ig * sub_dt;
			engine_omega_ += (te - t_clutch) / ie * sub_dt;
			if (engine_omega_ < 0.0) engine_omega_ = 0.0;
			shaft_torque_ = t_shaft;
			for (WheelState& wh : wheels_) wh.drive_torque = 0.0;
			if (front_driven) AxleDiff(wheels_[0], wheels_[1], t_shaft * front_share, sub_dt);
			if (rear_driven) AxleDiff(wheels_[2], wheels_[3], t_shaft * (1.0 - front_share), sub_dt);
			if (spec_.layout == Layout::AWD) CenterCoupling(t_shaft, sub_dt);
		} else {
		if (engage > 0.0 && std::fabs(ratio) > 0.0) {
			const double w_in = DrivenOmega() * ratio;
			const double i_dl = i_driven / (ratio * ratio);
			const double t_eq = (engine_omega_ - w_in) / (sub_dt * (1.0 / ie + 1.0 / i_dl));
			const double cap = spec_.clutch_nm * engage;
			t_clutch = Clamp(t_eq, -cap, cap);
		}
		engine_omega_ += (te - t_clutch) / ie * sub_dt;
		if (engine_omega_ < 0.0) engine_omega_ = 0.0;

		const double t_out = t_clutch * ratio;
		for (WheelState& wh : wheels_) wh.drive_torque = 0.0;
		if (front_driven) AxleDiff(wheels_[0], wheels_[1], t_out * front_share, sub_dt);
		if (rear_driven) AxleDiff(wheels_[2], wheels_[3], t_out * (1.0 - front_share), sub_dt);
		if (spec_.layout == Layout::AWD) CenterCoupling(t_out, sub_dt);
		}

		for (int i = 0; i < 4; ++i) {
			WheelState& wh = wheels_[static_cast<size_t>(i)];
			double brake_t = bt * (wh.front ? bias : 1.0 - bias) * 0.5;
			if (!wh.front) brake_t += hb * 0.5;
			SolveWheel(wh, brake_t, sub_dt);
			acc_fx[i] += wh.fx;
			acc_fy[i] += wh.fy;
		}
	}
	for (int i = 0; i < 4; ++i) {
		WheelState& wh = wheels_[static_cast<size_t>(i)];
		wh.fx = acc_fx[i] / kWheelSubsteps;
		wh.fy = acc_fy[i] / kWheelSubsteps;
		wh.spin = std::fmod(wh.spin + wh.omega * dt, kTau);
	}
}

// Steering-rack torque from the front tyres: self-aligning torque = lateral
// force x (pneumatic + caster trail); pneumatic trail collapses past peak slip
// so the wheel goes light as the fronts let go. Plus kerb/rough rumble,
// wall jolts and low-speed damping.
namespace {
// Steering rack force against front-axle slip angle, measured from the owner's
// Assetto Corsa runs (BDC Miata, G920, 70 % gain; 37k samples, refit 2026-10-18
// on a 20 min Brooklyn drift session, 120k samples, slip from front-axle
// kinematics): light around centre, peaks just past the tyres' limit, then stays
// strong while sliding - which is what winds the rim into countersteer.
// Output is AC's finalFF scale.
struct FfbPoint { double slip_deg, force; };
constexpr FfbPoint kFfbCurve[] = {
	{0.0, 0.0}, {0.5, 0.105}, {1.5, 0.278}, {3.0, 0.443}, {5.0, 0.581}, {7.0, 0.603}, {9.0, 0.589},
	{11.0, 0.517}, {14.0, 0.477}, {19.0, 0.47}, {24.0, 0.53}, {30.0, 0.48}, {37.0, 0.47}, {60.0, 0.35}, {90.0, 0.25}};

double FfbCurve(double slip_deg) {
	const double a = std::fabs(slip_deg);
	double f = kFfbCurve[sizeof(kFfbCurve) / sizeof(kFfbCurve[0]) - 1].force;
	for (size_t i = 1; i < sizeof(kFfbCurve) / sizeof(kFfbCurve[0]); ++i) {
		if (a <= kFfbCurve[i].slip_deg) {
			const FfbPoint& p = kFfbCurve[i - 1];
			const FfbPoint& q = kFfbCurve[i];
			f = p.force + (q.force - p.force) * (a - p.slip_deg) / (q.slip_deg - p.slip_deg);
			break;
		}
	}
	return slip_deg < 0.0 ? -f : f;
}
}  // namespace

void Vehicle::ComputeFfb(double dt) {
	ffb_time_ += dt;
	const double speed = Speed();
	FfbCommon(dt);
	double rumble = 0.0, slip_sum = 0.0, fz_sum = 0.0;
	for (const WheelState& wh : wheels_) {
		if (!wh.front || !wh.contact) continue;
		// Load-weighted front slip angle; + = travel to the right of the wheel,
		// which pulls the rim right (+).
		slip_sum += wh.slip_angle * wh.fz;
		fz_sum += wh.fz;
		// Off-road rumble scaled by the footprint's loose fraction, so an edge crossing blends it.
		if (wh.contact_sample.loose > 0.0) {
			rng_ = rng_ * 1664525u + 1013904223u;
			const double r = static_cast<double>(rng_ >> 8) / 16777216.0;
			rumble += (r - 0.5) * 0.12 * wh.contact_sample.loose * Clamp(speed / 10.0, 0.0, 1.0);
		}
	}
	const double static_front = spec_.mass * kGravity * (1.0 - spec_.com_from_front / spec_.wheelbase);
	double x = 0.0;
	if (kin_f_.Valid() && steer_ratio_ > 0.0) {
		// Column torque: each front tyre's force (applied a pneumatic trail behind the contact patch) about
		// its kingpin axis, through the steering ratio to the column; + = turns the rim right. This is
		// AC/ACC's steering-rack torque: the front tyres' aligning torque is the whole main signal. As the
		// fronts near the limit the pneumatic trail collapses and the rim goes light (understeer); the
		// rubber line and marbles from the surface model change it through the same grip/force path.
		double tau = 0.0;
		const Vec3 o = Origin();
		for (const WheelState& wh : wheels_) {
			if (!wh.front || !wh.contact) continue;
			const Vec3 design = wh.mount - Vec3(0.0, wh.travel - wh.c_design, 0.0);
			const Vec3 kp = o + rot_ * (design + wh.kp_point);
			const Vec3 axis = rot_ * wh.kp_axis;
			const Vec3 force = wh.dir_f * wh.fx + wh.dir_s * wh.fy + wh.normal * wh.fz;   // load too: caster / KPI jacking
			const Vec3 at = wh.point - wh.dir_f * wh.tire.PneumaticTrail(wh.slip_ratio, wh.slip_angle);
			tau += (at - kp).Cross(force).Dot(axis);
		}
		steer_torque_ = -tau * steer_ratio_;   // pure kingpin torque (FFB chain below adds damping)
		// AC FILTER_FF on the column torque, then the gyroscopic damping torque (AC gyro / ACC dynamic damping).
		const double col = FfbFilter(steer_torque_, dt) + FfbGyroTorque();
		// AC/ACC: force is linear in the column torque; ffb_torque_ref (per car, AC's 1.4 x FF_MULT folded
		// in) is the torque for full scale. ffb_torque_exp = 1; > 1 is kept only for old car files.
		const double ax = std::pow(std::fabs(col) / (ffb_torque_ref > 1.0 ? ffb_torque_ref : 95.0), ffb_torque_exp > 0.1 ? ffb_torque_exp : 1.0);
		x = col < 0.0 ? -ax : ax;
	} else if (fz_sum > 1.0) {
		// No suspension geometry (analysis cars): AC's measured force vs front slip, scaled to N m so the
		// same gain / curve / floor chain applies.
		const double load = Clamp(fz_sum / (static_front > 1000.0 ? static_front : 1000.0), 0.3, 1.6);
		const double col = FfbFilter(FfbCurve(Rad2Deg(slip_sum / fz_sum)) * load * ffb_torque_ref, dt) + FfbGyroTorque();
		const double ax = std::pow(std::fabs(col) / (ffb_torque_ref > 1.0 ? ffb_torque_ref : 95.0), ffb_torque_exp > 0.1 ? ffb_torque_exp : 1.0);
		x = col < 0.0 ? -ax : ax;
	}
	// Measured AC steering drop (live run 2026-12-22): past 0.60 of lock the force falls in a straight ramp,
	// to 0.20x at full lock. AC's column torque itself falls that way at big countersteer angles; our tyre /
	// steering geometry keeps more torque there, so the shape is applied to the force.
	{
		const double s0 = Clamp(ffb.steer_fall_start, 0.0, 0.98);
		const double drop = Clamp((std::fabs(in.steer) - s0) / (1.0 - s0), 0.0, 1.0);
		x *= 1.0 - Clamp(ffb.steer_fall, 0.0, 1.0) * drop;
	}
	// AC chain: low-speed gain -> min-force floor -> gain -> post-process curve (FfbShape).
	double f = FfbShape(x, speed * 3.6) + rumble;
	if (ffb_jolt_t_ > 0.0) {
		ffb_jolt_t_ -= dt;
		f += ffb_jolt_;
	}
	ffb_force_ = Clamp(f, -1.0, 1.0);
	// AC damper (DAMPER_GAIN, DAMPER_MIN_LEVEL): 1 parked, fading to the min level by 10 km/h; none at speed.
	ffb_damper_ = Clamp(ffb.damper_gain, 0.0, 1.0) * Lerp(Clamp(ffb.damper_min_level, 0.0, 1.0), 1.0, Clamp(1.0 - speed * 3.6 / 10.0, 0.0, 1.0));
	ffb_spring_ = 0.0;   // AC has no spring effect (InputDevice::initFF: constant force + damper only)
}

}  // namespace drift
