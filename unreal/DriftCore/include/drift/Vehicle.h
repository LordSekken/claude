// Drift car simulation (port of Drift Lab's Vehicle): raycast suspension,
// combined-slip tyres, engine (curve, turbo lag, limiter, engine braking) ->
// clutch -> gearbox -> centre/axle diffs (open / clutch LSD / welded) ->
// wheels, plus the rigid body itself, integrated at a fixed rate so the
// result doesn't depend on the host's frame rate.
//
// The host engine only answers two questions through `World`:
//   - where is the ground under a wheel (ray cast),
//   - is the body touching anything (walls/obstacles) right now.
// Frame: right-handed, +X right, +Y up, -Z forward (body local).
#pragma once

#include <array>
#include <string>
#include <vector>

#include "drift/CarSpec.h"
#include "drift/Math.h"
#include "drift/Tire.h"

namespace drift {

enum class Surface { Asphalt, Kerb, Concrete, Dirt, Grass, Gravel, Sand, Snow, Ice, Mud, Rock, Paint, Paving, Dust, Count };
struct SurfaceInfo {
	double grip;
	double drag;
	bool road;
};
// One surface's three separate contact inputs: the grip curve (static -> dynamic at slip_speed m/s),
// roughness (the bump texture amplitude, m) and drag (longitudinal drag coefficient on Fz).
struct SurfaceSampleInfo {
	double grip = 1.0;
	double dynamic_grip = 1.0;
	double slip_speed = 2.0;
	double roughness = 0.0;
	double drag = 0.0;
	double road = 1.0;
	double kerb = 0.0;
	double loose = 0.0;
	double vib_gain = 0.0;   // AC VIBRATION_GAIN: FFB vibration amplitude for a wheel on this surface
	double vib_len = 0.0;    // AC VIBRATION_LENGTH: FFB vibration wavelength in metres (sawtooth)
};
// A tyre footprint's blended contact: surface weights across the samples plus the resulting grip,
// roughness and drag, and the rubber state under the footprint (racing-line rubber film 0..1, loose
// off-line marbles 0..1). SurfaceContactGrip() evaluates the grip curve at the current sliding speed
// and applies the rubber / marble grip change.
struct SurfaceContact {
	std::array<double, static_cast<int>(Surface::Count)> weights{};
	double grip = 1.0;
	double roughness = 0.0;
	double drag = 0.0;
	double road = 1.0;
	double kerb = 0.0;
	double loose = 0.0;
	double vib_gain = 0.0;   // blended AC vibration gain (share-weighted)
	double vib_len = 0.0;    // blended AC vibration wavelength (m), mean over vibrating surfaces
	double rubber = 0.0;
	double marbles = 0.0;
	int dominant = static_cast<int>(Surface::Asphalt);
};
// Per-surface friction curve: multiplier on the tyre's peak mu, from static (standing) to dynamic
// (sliding), reached at slip_speed m/s of contact-patch slip. Loose surfaces rise (dynamic > static),
// hard surfaces fall. legacy_grip / legacy_drag are the old flat model and its drag term.
struct SurfaceTuning {
	double static_friction = 1.0;
	double dynamic_friction = 1.0;
	double slip_speed = 2.0;
	double drag = 0.0;
	bool road = true;
	double legacy_grip = 1.0;
	double legacy_drag = 0.0;
	// Authored road detail fed to the tyre footprint (metres): deterministic height field keyed to world
	// position, so a bump, seam or kerb repeats exactly. Raise lifts the whole surface (kerb lip).
	double bump_amp = 0.0;      // peak height of surface texture (asphalt mm, kerb cm)
	double bump_wave = 0.1;     // m, texture wavelength
	double raise = 0.0;         // m, surface lift (kerb)
	double seam_amp = 0.0;      // m, expansion-joint groove depth
	double seam_spacing = 16.0; // m along world Z between joints
	// Degraded-surface scales (DR2 surface materials: bumpsmagnitude_degraded_scale and
	// bumpswavelength_degraded_scale). At degradation 1 the bump amplitude and wavelength are
	// multiplied by these. 1.0 = no change. Loose surfaces get rougher and shorter-waved when
	// a track degrades (DR2 gravel family: amplitude x2.0, wavelength x0.9).
	double bump_amp_degraded_scale = 1.0;
	double bump_wave_degraded_scale = 1.0;
	// AC surfaces.ini VIBRATION_GAIN / VIBRATION_LENGTH: the FFB vibration channel (kerb sawtooth).
	// Stock AC: Kerb 1.0 / 1.5 m, Grass 0.2 / 0.6 m, Sand 0.2 / 0.3 m, others 0.
	double vib_gain = 0.0;
	double vib_len = 0.0;
};
// Racing-line rubber and off-line marbles (rubber layer over hard road surfaces). Sliding tyres lay
// embedded rubber under the contact patch (more grip); loose rubber clumps (marbles) are thrown to the
// outside of the slide and cost grip. A rolling tyre sweeps the marbles off its own contact patch, so
// the driven line stays rubbered and clean while marbles remain off line.
struct SurfaceModel {
	bool legacy_flat = false;   // LegacyFlat=1: old flat grip multiplier + drag
	// Track surface degradation 0..1 (DR2 surface_degradation_level): 0 = fresh surface, 1 = fully
	// degraded. Only scales the bump texture (amplitude/wavelength), never the grip. 0 by default.
	double degradation = 0.0;
	SurfaceTuning surface[static_cast<int>(Surface::Count)];
	double rubber_grip_gain = 0.08;   // peak grip bonus at full embedded rubber (racing line)
	double marble_grip_loss = 0.30;   // peak grip loss at full marble coverage (off line)
	double rubber_rate = 0.25;        // rubber laid per second of sliding at ref slip and load
	double rubber_ref_slip = 8.0;     // m/s contact-patch slip at which rubber is laid at rubber_rate
	double rubber_slip_min = 1.0;     // m/s: below this the tyre rolls and lays no rubber
	double rubber_load_ref = 2500.0;  // N wheel load reference for deposition
	double marble_rate = 0.35;        // marble coverage thrown per second of sliding (sum of the throw)
	double marble_slip_min = 1.5;     // m/s: below this no marbles are thrown
	double marble_clear_rate = 1.5;   // 1/s: a rolling tyre sweeps loose marbles out of its footprint
};
const SurfaceModel& GetSurfaceModel();
void SetSurfaceModel(const SurfaceModel& m);
void ResetSurfaceModel();
// Loads the [DriftSurface] section of an ini file (Unreal Game.ini or a plain file). Unlisted keys keep defaults.
bool LoadSurfaceIni(const char* path, std::string* error = nullptr);
// Grip multiplier for surface s at contact-patch sliding speed v_slide (m/s).
double SurfaceFriction(Surface s, double v_slide);
SurfaceInfo GetSurfaceInfo(Surface s);
SurfaceSampleInfo GetSurfaceSample(Surface s);
// Contact blending: MakeSurfaceContact is one surface at full weight; AddSurfaceContact accumulates
// footprint samples; NormalizeSurfaceContact fills the blended grip/roughness/drag/flags.
SurfaceContact MakeSurfaceContact(Surface s);
void AddSurfaceContact(SurfaceContact& out, Surface s, double weight);
void NormalizeSurfaceContact(SurfaceContact& c);
double SurfaceContactGrip(const SurfaceContact& c, double v_slide);
// Vertical road detail offset (m) of surface s at a world position: authored texture, kerb lift, seams.
// Deterministic: the same position always gives the same height (no noise).
double SurfaceHeightOffset(Surface s, const Vec3& world_pos);

// --- Racing-line rubber and off-line marbles ---------------------------------
// World-space field of rubber state, stored in kRubberCellSize cells on the horizontal (x, z) plane and
// sampled bilinearly, so the line and the marble scatter are smooth. It persists while driving until
// ResetRubberField() (called at level start). Rubber builds under sliding tyres and increases grip;
// marbles are thrown beside the slide, reduce grip, and are swept away by a tyre rolling over them.
constexpr double kRubberCellSize = 0.75;   // m
struct RubberCellSample {
	int ix = 0, iz = 0;   // cell index; centre at ((ix + 0.5) * kRubberCellSize, (iz + 0.5) * kRubberCellSize)
	float rubber = 0.0f;  // 0..1 embedded rubber film
	float marbles = 0.0f; // 0..1 loose marble coverage
};
struct RubberFieldStats {
	double max_rubber = 0.0, max_marbles = 0.0;
	double sum_rubber = 0.0, sum_marbles = 0.0;
	size_t cells = 0;   // cells with any rubber or marbles
};
double RubberAt(const Vec3& p);      // 0..1 embedded rubber at world position p (bilinear)
double MarblesAt(const Vec3& p);     // 0..1 loose marbles at world position p (bilinear)
void AddRubber(const Vec3& p, double amount);   // lays rubber, spread bilinearly over the nearby cells
void AddMarbles(const Vec3& p, double amount);  // adds loose marbles, spread bilinearly
void SweepMarbles(const Vec3& p, double amount);   // 0..1: removes marbles over the nearby cells
void ResetRubberField();
unsigned long long RubberFieldVersion();   // bumps on every change (visual overlay redraws only on change)
void RubberFieldCells(std::vector<RubberCellSample>& out);   // cells with any rubber or marbles
RubberFieldStats GetRubberFieldStats();
void SetRubberCell(int ix, int iz, double rubber, double marbles);   // direct write (tests / tooling)

struct GroundHit {
	bool hit = false;
	Vec3 point;
	Vec3 normal{0, 1, 0};
	Surface surface = Surface::Asphalt;
};
// Footprint contact grid: 3 rows along the tyre (row 0 = rear, 1 = centre, 2 = front) x 5 columns across
// the tyre width (column 0 = left, 4 = right). The centre row/column points are the road-height samples.
constexpr int kFootprintCols = 5;
constexpr int kFootprintRows = 3;
constexpr int kFootprintSamples = kFootprintCols * kFootprintRows;
class World;
struct FootprintGrid {
	GroundHit hits[kFootprintSamples];
};
// Casts the footprint grid from `from` downward along -up. The footprint axes are `fwd` (tyre forward
// direction) and `right` (tyre width direction), both horizontal unit vectors.
void SampleFootprint(World& world, const Vec3& from, const Vec3& up, const Vec3& fwd, const Vec3& right,
                     double half_width, double radius, double ray_length, FootprintGrid& out);
// Blends the hits of a footprint grid into one contact (equal area weights; misses are skipped).
SurfaceContact ContactFromFootprint(const FootprintGrid& grid);

// A penetration between the car body and the world. `normal` points out of
// the obstacle (the direction the car must move to separate).
struct BodyContact {
	Vec3 point;
	Vec3 normal;
	double depth = 0.0;
	bool wall = true;
	// Another car (multiplayer): its velocity at the contact and mass. Each
	// side resolves only its own car, so the push is shared by mass.
	Vec3 other_vel;
	double other_mass = 0.0;   // 0 = immovable (walls)
};

class World {
public:
	virtual ~World() = default;
	virtual GroundHit Raycast(const Vec3& from, const Vec3& to) = 0;
	// Box in world space: centre, orientation, half extents.
	virtual void BodyContacts(const Vec3& center, const Mat3& rot, const Vec3& half_extents, std::vector<BodyContact>& out) {
		(void)center; (void)rot; (void)half_extents; (void)out;
	}
};

struct Inputs {
	double steer = 0.0;      // -1 left .. +1 right (fraction of lock)
	double throttle = 0.0;
	double brake = 0.0;
	double handbrake = 0.0;
	double clutch = 0.0;     // 1 = pedal fully pressed
	bool direct_steer = false;   // steering wheel: steer is a direct angle fraction
	double steering_assist = 0.0;
	bool auto_clutch = true;
	bool auto_shift = false;
	// Like AC: the engine never stalls - below idle the clutch slips just enough to keep it running.
	bool anti_stall = true;
};

struct WheelState {
	Vec3 mount;              // suspension top, body local
	bool front = false, left = false;
	double radius = 0.31, inertia = 1.4;
	double spring = 30000, bump = 2500, rebound = 4000, travel = 0.2;
	TireModel tire;
	TireState ts;             // tyre temperatures, pressure, wear, relaxed slip
	double tyre_deflect = 0.0;   // radial tyre compression (m), series compliance
	double tyre_deflect0 = 0.0;  // static radial sag (m): zeroed so car files keep their ride height
	double half_width = 0.115;   // m, half the tyre section width (footprint sampling)
	double camber = 0.0;      // + = top out (suspension geometry)
	double c_design = 0.0;    // compression at the geometry's design pose
	Vec3 kin_centre, kp_point, kp_axis{0, 1, 0};   // from the kinematics table (body axes, vs design centre)
	double omega = 0.0, spin = 0.0;
	double compression = 0.0, prev_compression = 0.0;
	bool contact = false;
	Vec3 point, normal{0, 1, 0};
	Surface surface = Surface::Asphalt;
	SurfaceContact contact_sample;   // blended footprint inputs: grip curve weights, roughness, drag, road/kerb
	double fz = 0.0, steer = 0.0;
	double v_long = 0.0, v_lat = 0.0;
	double slip_ratio = 0.0, slip_angle = 0.0;
	double surface_grip = 1.0;   // surface friction multiplier at this step's sliding speed
	double fx = 0.0, fy = 0.0;
	double drive_torque = 0.0;
	Vec3 dir_f{0, 0, -1}, dir_s{1, 0, 0};
};

class Vehicle {
public:
	static constexpr double kBodyHz = 480.0;
	static constexpr int kWheelSubsteps = 2;
	static constexpr double kGravity = 9.81;

	explicit Vehicle(const CarSpec& spec);

	Inputs in;
	double air_t = 20.0, road_t = 25.0;   // deg C, for the tyre thermal model
	double ffb_torque_ref = 95.0, ffb_torque_exp = 1.0;   // column torque for full force (kinematic steering)
	double ffb_rim_damp = 0.0;      // N m per rad/s of rim motion: damps hands-off swing (measured 0.8 Hz full-scale oscillation)
	// All tyres back to temp (cold pressure as set); called once at construction with air_t + 5.
	void ResetTires(double temp);

	// Places the body origin (axle height, midway between the axles) at
	// `origin` with orientation `rot`, at rest.
	void Reset(const Vec3& origin, const Mat3& rot);
	// Analysis/replay: put the car in a given motion (world frame), wheel spin
	// (rad/s, + = rolling forward) and engine speed. Pose and suspension stay.
	void SetMotion(const Vec3& vel, const Vec3& ang_vel);
	void SetWheelOmega(int i, double omega) { wheels_[static_cast<size_t>(i)].omega = omega; }
	void SetEngineRpm(double rpm) { engine_omega_ = rpm * kTau / 60.0; }
	// Advances by dt seconds in fixed internal steps. Returns steps taken.
	int Step(double dt, World& world);

	// --- State -----------------------------------------------------------------
	const CarSpec& Spec() const { return spec_; }
	Vec3 Origin() const { return com_ - rot_ * com_local_; }
	const Mat3& Rotation() const { return rot_; }
	Vec3 Com() const { return com_; }
	const Vec3& Velocity() const { return vel_; }
	const Vec3& AngularVelocity() const { return ang_vel_; }
	Vec3 Forward() const { return -rot_.c2; }
	Vec3 Up() const { return rot_.c1; }
	Vec3 Right() const { return rot_.c0; }
	const WheelState& Wheel(int i) const { return wheels_[static_cast<size_t>(i)]; }
	// Wheel centre in body-local space (for drawing the wheel).
	Vec3 WheelCenterLocal(int i) const;
	Vec3 CollisionHalfExtents() const { return box_half_; }
	Vec3 CollisionCenterLocal() const { return box_center_; }
	Vec3 SeatLocal() const;

	double Rpm() const { return engine_omega_ * 60.0 / kTau; }
	int Gear() const { return gear_; }   // -1 R, 0 N, 1.. forward
	int GearCount() const { return static_cast<int>(spec_.gears.size()); }
	double Speed() const { return vel_.Length(); }
	double DriftAngleDeg() const { return drift_angle_; }
	double SteerAngle() const { return steer_angle_; }
	double Boost() const { return boost_; }
	int OnRoadWheels() const { return on_road_wheels_; }
	bool WallContact() const { return wall_contact_; }
	double LastImpact() const { return last_impact_; }   // m/s velocity change of the latest hit

	// Force feedback (-1..1, + pushes the steering wheel right), damper 0..1.
	double FfbForce() const { return ffb_force_; }
	double SteerTorque() const { return steer_torque_; }   // N m at the column (kinematic steering)
	double FfbDamper() const { return ffb_damper_; }
	double FfbSpring() const { return ffb_spring_; }   // always 0: AC has no spring effect (constant force + damper only)
	// Vibrations on top of FfbForce, for the wheel driver to synthesise at its own (kHz) rate - at
	// frame rate they would alias. AC builds the same three (Car::pollControls): kerb rumble, road buzz,
	// tyre slip. Summed by the driver.
	enum class FfbWave { Sine = 0, Saw = 1, Square = 2 };
	struct FfbVib {
		double amp = 0.0, hz = 0.0;   // amp 0..1 of full force
		FfbWave wave = FfbWave::Sine;
	};
	enum FfbVibSlot { kVibKerb = 0, kVibRoad = 1, kVibSlip = 2, kVibCount = 3 };
	const FfbVib& FfbVibration(int slot) const { return ffb_vib_[static_cast<size_t>(slot)]; }
	// Strongest vibration (older single-channel wheel drivers).
	double FfbVibAmp() const { return ffb_vib_amp_; }
	double FfbVibHz() const { return ffb_vib_hz_; }
	// ACC sendFF / AC MIN_FF ramp clamp((kmh - 1) * 0.2, 0, 1). AC applies it to the minimum-force
	// floor only; DriftCore also scales the helper's optional deadzone lift by it.
	double FfbFade() const { return ffb_fade_; }
	// Force feedback settings, same names and ranges as AC (controls.ini, ff_post_process.ini,
	// assetto_corsa.ini) and ACC (Controls menu: Gain, Minimum force, Dynamic damping, Road effects,
	// Frequency / Steer lock). The force comes from the front tyres' torque about the kingpins; these
	// settings shape it the way AC does (see Vehicle.cpp, ComputeFfb).
	// Defaults = the owner's OG Assetto Corsa setup + the 2026-12-22 live AC run fit (BDC Miata, Brooklyn):
	// finalFF = clamp(T / 110 N m) x (1 - 0.70 x ramp past 0.60 of steer lock), no min-force floor,
	// gyro off, filter 0.04, gain 0.7 with FFMULT 1.8 folded into the per-car torque reference.
	struct FfbConfig {
		double gain = 0.90;             // AC FF_GAIN / ACC forceFeedbackGain, 0..1 (1 = 100 %), before the curve
		double min_force = 0.00;        // AC MIN_FF / ACC minimumForceFeedback, 0..0.3: floor for small forces (AC: 0)
		double dynamic_damping = 0.00;  // ACC dynamicDamping / AC gyro: gyroscopic weight, grows with speed, 0..1 (AC: off)
		double road_effects = 0.50;     // AC road / ACC roadEffects, 0..1: road buzz from body heave
		double kerb_effects = 0.20;     // AC kerb, 0..1: sawtooth rumble on kerbs (any wheel)
		double slip_effects = 0.09;     // AC slip, 0..1: 19 Hz buzz when tyres slide
		double abs_effects = 0.21;      // AC ABS, 0..1: 100 Hz square while ABS acts (DriftCore has no ABS yet)
		double filter = 0.04;           // AC FILTER_FF, 0..0.9: 1-pole smoothing of the column torque at 333 Hz
		double gamma = 1.0;             // AC GAMMA post-process, |x|^gamma (used when no LUT is loaded)
		double low_speed_kmh = 3.0;     // AC LOW_SPEED_FF SPEED_KMH
		double low_speed_min = 0.24;    // AC LOW_SPEED_FF MIN_VALUE
		double damper_gain = 1.0;       // AC DAMPER_GAIN
		double damper_min_level = 0.0;  // AC DAMPER_MIN_LEVEL
		// Measured AC behaviour (live run, BDC Miata/Brooklyn, 2026-12-22): AC's column torque falls past ~0.6 of
		// steering lock (near full countersteer in deep drifts AC sends 0.27, a plain linear map 0.42).
		double steer_fall = 0.70;        // force multiplier drop at full lock (0 = none, 1 = force -> 0)
		double steer_fall_start = 0.60;  // |steer| fraction of lock where the drop begins
	} ffb;
	// AC ff_post_process.ini LUT: file of "in|out" lines (0..1 -> 0..1), applied like AC's LUT curve.
	// Empty or fewer than 2 valid lines = gamma above. Returns false and keeps no table if unreadable.
	bool LoadFfbLut(const char* path);
	void ClearFfbLut() { ffb_lut_.clear(); }
	size_t FfbLutSize() const { return ffb_lut_.size(); }

	// --- External physics (e.g. Project Chrono through DriftChrono) ---------
	// The host runs ControlStep for the driver aids (steering assist, auto
	// clutch/shift, idle, limiter), feeds the result to the other model, then
	// ApplyExternal with its state so everything that reads this Vehicle
	// (cameras, HUD, telemetry, multiplayer, FFB) keeps working.
	struct Controls {
		double steer_angle = 0.0;   // mean front road-wheel angle, rad, + right
		double throttle = 0.0, brake = 0.0, handbrake = 0.0;
		double engage = 1.0;        // clutch: 0 open .. 1 engaged
		int gear = 1;
	};
	struct ExternalWheel {
		Vec3 center_local;          // body frame, relative to Origin()
		double steer = 0.0, omega = 0.0, spin = 0.0;
		bool contact = false;
		Vec3 point;
		double fz = 0.0, fx = 0.0, fy = 0.0, slip_ratio = 0.0, slip_angle = 0.0;
		Surface surface = Surface::Asphalt;
		bool has_contact = false;   // true when the host supplies contact (Chrono does)
		SurfaceContact contact_sample;
	};
	struct ExternalState {
		Vec3 origin;
		Mat3 rot;
		Vec3 vel, ang_vel;
		ExternalWheel wheel[4];
		double rpm = 0.0;
		double rack_force = 0.0;      // N, + pushes the wheels right
		double rack_force_ref = 0.0;      // rack force for full FFB; <= 0: AC's measured FFB curve on our slip
		double steer_torque = 0.0;        // N m at the steering column, + turns the rim right (kingpin moments)
		double steer_torque_ref = 0.0;    // column torque for full FFB; > 0 selects it (soft-limited)
		double steer_torque_exp = 1.0;    // output = (torque / ref)^exp: > 1 lightens small loads (AC-like linear-in-g feel)
	};
	Controls ControlStep(double dt);
	void ApplyExternal(const ExternalState& s, double dt);

	void ShiftUp();
	void ShiftDown();
	void SetGear(int gear, bool instant = false);   // -1 R, 0 N, 1..GearCount(); instant = no shift delay (replay)
	// H-shifter lever position (-1 R, 0 N, 1..): pulls out of gear at once, then the new gear goes in
	// through the synchro / dog model (see CarSpec::synchro_nm) - Gear() stays 0 until it does.
	void SelectGear(int gear);
	int SelectedGear() const { return select_gear_; }
	bool Grinding() const { return grinding_; }   // lever in a gate the box refuses (revs not matched, clutch out)
	double EngineTorque(double rpm, double throttle) const;

private:
	void SubStep(double dt, World& world);
	void UpdateSteering(double dt);
	void UpdateSuspension(World& world, double dt);
	void UpdateDrivetrain(double dt);
	void DriverControls(double dt, double& throttle, double& brake, double& engage);
	void Integrate(double dt, const Vec3& force, const Vec3& torque);
	void ResolveContacts(World& world);
	void ComputeFfb(double dt);
	// Shared by both FFB paths: low-speed fade, body heave and steering rate, vibrations (AC shapes).
	void FfbCommon(double dt);
	// AC force chain: low-speed gain, min-force floor, gain, then post-process (LUT or gamma).
	double FfbPost(double x) const;
	double FfbShape(double x, double speed_kmh) const;
	// ACC dynamic damping / AC gyro: column torque (N m) opposing the steering rate, grows with wheel spin.
	double FfbGyroTorque() const;
	double FfbFilter(double col, double dt);
	double Ratio() const;
	double GearRatio(int gear) const;
	void UpdateSelector(double dt);
	double DrivenOmega() const;
	void AxleDiff(WheelState& l, WheelState& r, double t_in, double dt) const;
	void CenterCoupling(double t_out, double dt);
	Vec2 TireForce(WheelState& wh, double omega, double dt) const;
	void SolveWheel(WheelState& wh, double brake_t, double dt);
	Vec3 InvInertiaWorld(const Vec3& v) const;

	CarSpec spec_;
	std::vector<WheelState> wheels_;
	Vec3 com_local_;
	Vec3 inertia_;         // body-frame diagonal
	Vec3 box_half_, box_center_;

	Vec3 com_;
	Mat3 rot_;
	Vec3 vel_, ang_vel_;
	Vec3 force_acc_, torque_acc_;

	int gear_ = 1;
	double engine_omega_ = 80.0;
	double boost_ = 0.0;
	double shift_timer_ = 0.0;
	int select_gear_ = 1;
	double input_omega_ = 0.0;   // clutch disc / gearbox input shaft, rad/s
	double engage_time_ = 0.0;
	bool grinding_ = false;
	double limiter_timer_ = 0.0;
	KinTable kin_f_, kin_r_;
	double steer_torque_ = 0.0;  // column torque from the kingpins (N m, + = rim right)
	double shaft_twist_ = 0.0, box_omega_ = 0.0, box_ratio_ = 0.0;   // driveline flex state
	double shaft_torque_ = 0.0;
 public:
	double ShaftTorque() const { return shaft_torque_; }   // N m at the driven wheels (driveline flex)
 private:
	double steer_ratio_ = 0.0;   // road-wheel angle per rim angle (kinematic steering)
	bool external_ = false;   // driven by external physics (ControlStep): it runs the limiter itself
	double auto_shift_cooldown_ = 0.0;
	double steer_angle_ = 0.0;
	double drift_angle_ = 0.0;
	int on_road_wheels_ = 0;
	bool wall_contact_ = false;
	double last_impact_ = 0.0;
	double accumulator_ = 0.0;

	double ffb_force_ = 0.0, ffb_damper_ = 0.0, ffb_spring_ = 0.0;
	double ffb_vib_amp_ = 0.0, ffb_vib_hz_ = 0.0, ffb_fade_ = 0.0;
	std::array<FfbVib, kVibCount> ffb_vib_{};
	Vec3 ffb_prev_vel_;
	double ffb_prev_steer_ = 0.0, ffb_steer_rate_ = 0.0, ffb_vert_g_ = 0.0;
	bool ffb_have_prev_ = false;
	double ffb_fz_lp_[2] = {0.0, 0.0};
	double ffb_torque_lp_ = 0.0;      // AC FILTER_FF 1-pole state of the column torque, N m
	bool ffb_lp_init_ = false;
	std::vector<std::pair<double, double>> ffb_lut_;   // AC LUT post-process table
	double ffb_jolt_ = 0.0, ffb_jolt_t_ = 0.0, ffb_time_ = 0.0;
	unsigned rng_ = 12345u;
	std::vector<BodyContact> contacts_;
};

}  // namespace drift
