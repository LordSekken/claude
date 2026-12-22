// Suspension kinematics from hardpoints (double wishbone or MacPherson strut). The linkage is solved once
// at load time over wheel travel x rack position into a table; at run time each corner samples it for
// the wheel centre, camber, steer angle and kingpin axis. Forces stay 1-DOF per corner (spring, damper,
// bump stops along travel); the geometry moves and tilts the wheel and gives the steering axis for FFB.
#pragma once

#include <vector>

#include "drift/Math.h"

namespace drift {

// Hardpoints of the LEFT wheel relative to its wheel centre at the design pose, in body axes
// (+X right = towards the car centre for the left wheel, +Y up, -Z forward). The right side mirrors X.
struct SuspGeom {
	bool valid = false;
	bool strut = false;
	Vec3 car_lower_front, car_lower_rear;   // lower arm chassis pivots
	Vec3 car_upper_front, car_upper_rear;   // upper arm chassis pivots (double wishbone)
	Vec3 hub_lower, hub_upper;              // ball joints (strut: hub_upper = strut point on the upright)
	Vec3 car_strut;                         // strut top mount (strut)
	Vec3 car_steer, hub_steer;              // tie rod inner / outer
	double toe_out = 0.0;                   // tie rod length change (m)
	double static_camber = 0.0;             // rad, applied on the hub (+ = top out)
};

struct KinSample {
	Vec3 centre;        // wheel centre offset from its design position (body axes, left wheel)
	double camber = 0;  // + = top out
	double steer = 0;   // + = wheel points right (DriftCore convention)
	Vec3 kp_point;      // a point on the kingpin axis (lower ball joint), relative to the design wheel centre
	Vec3 kp_axis;       // unit, pointing up
};

class KinTable {
public:
	// Builds the table for travel in [-range, range] (m, + = bump) and rack in [-rack_range, rack_range]
	// (m, + = rack towards +X). False when the linkage doesn't solve.
	bool Build(const SuspGeom& g, double range = 0.15, double rack_range = 0.09);
	bool Valid() const { return !samples_.empty(); }
	// Left wheel. For the right wheel pass right = true (mirrored geometry, rack keeps its body direction).
	KinSample Sample(double travel, double rack, bool right) const;
	// Rack position that makes the average of both wheels' steer = steer (rad), at design travel.
	double RackForSteer(double steer) const;
	double MaxSteer() const { return max_steer_; }

private:
	KinSample At(int i, int j) const { return samples_[static_cast<size_t>(i * nr_ + j)]; }
	KinSample SampleLeft(double travel, double rack) const;
	std::vector<KinSample> samples_;
	int nt_ = 0, nr_ = 0;
	double range_ = 0, rack_range_ = 0, max_steer_ = 0;
	std::vector<double> avg_steer_;   // at design travel, per rack sample
};

}  // namespace drift
