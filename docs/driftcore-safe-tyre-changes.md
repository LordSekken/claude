# DriftCore safe tyre changes (patch only, NOT applied)

Prepared from `docs/driftcore-vs-dr2-tyre-gap.md` rows 2, 3, 4 and 8 (the four safe rows).
Nothing in `unreal/DriftCore` is changed by this file. The diff below is a proposal to copy or
approve. Apply from the repo root with `git apply` (or `git apply -3` if line numbers have moved).

## 1. The five changes in the patch

All DR2 values are group 0, matching condition row and compound, per-wheel blend w = 0.5
(`docs/dr2-road-feel.md` section 18). In DriftCore's surface model tarmac (Asphalt) is 1.00,
so a ratio to tarmac is used directly as the new surface value.

1. **Gravel static grip - `unreal/DriftCore/src/Surface.cpp` line 43**
   - Current: `set(Surface::Gravel, 0.55, 0.90, 2.0, 0.12, false, 0.55, 0.20);`
   - New: `set(Surface::Gravel, 0.36, 0.54, 2.0, 0.12, false, 0.36, 0.20);`
   - `static_friction` 0.55 -> 0.36; `dynamic_friction` 0.90 -> 0.54; legacy 0.55 -> 0.36.
   - Why: DR2 gravel / tarmac = 0.431 / 1.208 = 0.357 -> 0.36 of tarmac (Asphalt = 1.00).
     Dynamic stays at the DR2 slip boost: 0.36 x 1.5 = 0.54 (DR2 gravel factor up to x1.5).
   - Touch risk: only the Gravel entry changes. Asphalt, tyre and solver code are not touched, so
     tarmac drift numbers cannot move.

2. **Ice static and dynamic grip - `unreal/DriftCore/src/Surface.cpp` line 47**
   - Current: `set(Surface::Ice, 0.18, 0.12, 1.5, 0.00, true, 0.18, 0.00);`
   - New: `set(Surface::Ice, 0.37, 0.25, 1.5, 0.00, true, 0.37, 0.00);`
   - `static_friction` 0.18 -> 0.37; `dynamic_friction` 0.12 -> 0.25; legacy 0.18 -> 0.37.
   - Why: DR2 ice / tarmac = 0.450 / 1.208 = 0.373 -> 0.37 of tarmac. The dynamic value keeps
     DriftCore's existing ice falloff: 0.37 x (0.12 / 0.18) = 0.247 -> 0.25.
   - Touch risk: only the Ice entry changes. Tarmac drift numbers cannot move.

3. **Wet tarmac surface entry - `unreal/DriftCore/include/drift/Vehicle.h` line 23 and `src/Surface.cpp` lines 55, 79, 121**
   - Add `AsphaltWet` at the end of `enum class Surface` (before `Count`):
     `..., Dust, AsphaltWet, Count };`
   - Add defaults: `set(Surface::AsphaltWet, 0.62, 0.62, 2.0, 0.00, true, 0.62, 0.00);`
     (`static_friction` and `dynamic_friction` 0.62, road = true).
   - Add detail: `detail(Surface::AsphaltWet, 0.001, 0.35, 0.0, 0.004, 16.0);` (same as Asphalt).
   - Add names in `ParseSurface`: `{"wet", Surface::AsphaltWet}, {"wet_tarmac", Surface::AsphaltWet}, {"asphalt_wet", Surface::AsphaltWet}`.
   - Why: DR2 wet tarmac / dry tarmac = TRMW h0 0.743 / TRMD h0 1.208 = 0.615 -> 0.62.
   - Touch risk: a new surface only. Asphalt stays 1.00, so dry tarmac drift numbers cannot move.
     To use it, the track must give the wet area the tag `wet` or `wet_tarmac` (DriftGame side,
     not in this patch).

4. **Wet tyre gain pair fields - `unreal/DriftCore/include/drift/Vehicle.h` (`SurfaceTuning`) and `src/Surface.cpp` (AsphaltWet row)**
   - Add to `SurfaceTuning`: `double long_gain = 1.0; double lat_gain = 1.0;` (multipliers on the
     tyre's `mu_long` and `mu_lat`; 1.0 = no change for every other surface).
   - Set the wet row with the DR2 wet pair: `long_gain = 0.667`, `lat_gain = 1.498`
     (0.999 / 0.667 = 1.498).
   - Why: DR2 wet pair is long 0.667 / lat 0.999 against dry long 1.0 / lat 0.667. In DriftCore
     the car's dry mu is near 1:1, so relative to dry this is long x0.667 (0.667 / 1.0) and lat
     x1.498 (0.999 / 0.667). With the 0.62 wet grip that gives wet long = 0.62 x 0.667 = 0.41 of
     dry and wet lat = 0.62 x 1.498 = 0.93 of dry, which matches DR2 (TRMW long = 0.62 x (0.667 / 1.0)
     = 0.41; TRMW lat = 0.62 x (0.999 / 0.667) = 0.93).
   - Touch risk: gains are 1.0 on Asphalt and every other dry surface, so dry tarmac drift numbers
     cannot move. They only act on the share of the footprint on `AsphaltWet`.

5. **Wet gain hook - `unreal/DriftCore/src/Tire.cpp` (Compute) and `src/Vehicle.cpp` (TireForce)**
   - `TireModel::Compute`: add optional `gain_long = 1.0, gain_lat = 1.0`; multiply
     `mux = p_.mu_long * mu * gain_long` and `muy = p_.mu_lat * mu * muy_lean * gain_lat`.
   - `Vehicle::TireForce`: read the `AsphaltWet` weight of `wh.contact_sample`, blend the gains
     from 1.0 and pass them to `Compute`. With weight 0 the gains are exactly 1.0 (same result as
     today). The 5-argument `Compute` overload and all tests keep their current behaviour.
   - Touch risk: Asphalt weight is 1 and AsphaltWet weight is 0 on dry tarmac, so the gains are
     1.0 and the numbers are unchanged.

## 2. Sanity check of the numbers against DR2

| Ratio | DR2 proven | Arithmetic | New DriftCore value |
|---|---|---|---|
| Gravel / tarmac grip | 0.431 / 1.208 = 0.357 | 1.00 x 0.357 | Gravel static 0.36 (error 0.8 %) |
| Gravel slip boost | up to x1.5 (h3/h7/h8: 1 + 0.5 x 1.0 / 1^0.3 = 1.5) | 0.36 x 1.5 | Gravel dynamic 0.54 |
| Ice / tarmac grip | 0.450 / 1.208 = 0.373 | 1.00 x 0.373 | Ice static 0.37 (error 0.8 %) |
| Ice slide falloff (kept from DriftCore) | DR2: none proven (h8 = 0) | 0.37 x 0.12 / 0.18 | Ice dynamic 0.25 |
| Wet tarmac / dry tarmac | 0.743 / 1.208 = 0.615 | 1.00 x 0.615 | AsphaltWet 0.62 (error 0.8 %) |
| Wet long gain / dry long | 0.667 / 1.0 = 0.667 | 0.62 x 0.667 = 0.41 | Wet long x0.667 |
| Wet lat gain / dry lat | 0.999 / 0.667 = 1.498 | 0.62 x 1.498 = 0.93 | Wet lat x1.498 |

## 3. Unified diff (copy or approve; not applied)

```diff
--- a/unreal/DriftCore/include/drift/Vehicle.h
+++ b/unreal/DriftCore/include/drift/Vehicle.h
@@ -20,7 +20,7 @@ namespace drift {
 
-enum class Surface { Asphalt, Kerb, Concrete, Dirt, Grass, Gravel, Sand, Snow, Ice, Mud, Rock, Paint, Paving, Dust, Count };
+enum class Surface { Asphalt, Kerb, Concrete, Dirt, Grass, Gravel, Sand, Snow, Ice, Mud, Rock, Paint, Paving, Dust, AsphaltWet, Count };
 struct SurfaceInfo {
 	double grip;
 	double drag;
@@ -86,6 +86,9 @@ struct SurfaceTuning {
 	double vib_gain = 0.0;
 	double vib_len = 0.0;
+	// Tyre mu multipliers for this surface (1.0 = no change). Used by wet tarmac: DR2 wet pair
+	// long 0.667 / lat 0.999 against dry long 1.0 / lat 0.667 (lat gain = 0.999 / 0.667).
+	double long_gain = 1.0;
+	double lat_gain = 1.0;
 };
--- a/unreal/DriftCore/include/drift/Tire.h
+++ b/unreal/DriftCore/include/drift/Tire.h
@@ -104,7 +104,8 @@ public:
 	// Returns (Fx, Fy) in newtons. slip_ratio > 0: wheel faster than ground -> +Fx (drive). slip_angle > 0:
 	// patch moving to +side -> Fy negative. v_slide: sliding speed of the patch (m/s). Pure (no state change).
-	Vec2 Compute(double slip_ratio, double slip_angle, double fz, double grip, double v_slide, const TireState& s) const;
+	Vec2 Compute(double slip_ratio, double slip_angle, double fz, double grip, double v_slide, const TireState& s,
+	             double gain_long = 1.0, double gain_lat = 1.0) const;
 	Vec2 Compute(double slip_ratio, double slip_angle, double fz, double grip = 1.0) const;
--- a/unreal/DriftCore/src/Tire.cpp
+++ b/unreal/DriftCore/src/Tire.cpp
@@ -58,7 +58,8 @@ double TireModel::PressureGrip(double psi) const {
 }
 
 Vec2 TireModel::Compute(double slip_ratio, double slip_angle, double fz, double grip, double v_slide,
-                        const TireState& s) const {
+                        const TireState& s, double gain_long, double gain_lat) const {
 	if (fz <= 0.0) return {};
@@ -74,7 +75,7 @@ Vec2 TireModel::Compute(double slip_ratio, double slip_angle, double fz, double g
 	const double lean = sy > 0.0 ? -s.incl : (sy < 0.0 ? s.incl : 0.0);
 	const double muy_lean = Clamp(1.0 + p_.camber_mu * lean, 0.5, 1.5);
-	const double mux = p_.mu_long * mu, muy = p_.mu_lat * mu * muy_lean;
+	const double mux = p_.mu_long * mu * gain_long, muy = p_.mu_lat * mu * muy_lean * gain_lat;
 	// Brush stiffness from the spec's peak slips at nominal friction; stiffer when inflated harder.
--- a/unreal/DriftCore/src/Surface.cpp
+++ b/unreal/DriftCore/src/Surface.cpp
@@ -40,7 +40,7 @@ SurfaceModel DefaultModel() {
 	// Loose surfaces: grip rises with sliding until the dynamic value, and they drag the car down
 	// separately from that grip (the drag coefficient multiplies Fz along the tyre's forward axis).
 	set(Surface::Dirt, 0.72, 0.90, 2.0, 0.04, false, 0.72, 0.05);
 	set(Surface::Grass, 0.58, 0.66, 2.0, 0.06, false, 0.58, 0.09);
-	set(Surface::Gravel, 0.55, 0.90, 2.0, 0.12, false, 0.55, 0.20);
+	set(Surface::Gravel, 0.36, 0.54, 2.0, 0.12, false, 0.36, 0.20);
 	set(Surface::Sand, 0.50, 0.85, 2.0, 0.22, false, 0.50, 0.30);
@@ -44,7 +44,7 @@ SurfaceModel DefaultModel() {
 	set(Surface::Snow, 0.50, 0.40, 2.0, 0.06, false, 0.50, 0.10);
 	// Hard low-grip surfaces lose grip when sliding.
-	set(Surface::Ice, 0.18, 0.12, 1.5, 0.00, true, 0.18, 0.00);
+	set(Surface::Ice, 0.37, 0.25, 1.5, 0.00, true, 0.37, 0.00);
 	set(Surface::Mud, 0.40, 0.60, 2.0, 0.10, false, 0.40, 0.15);
@@ -52,6 +52,10 @@ SurfaceModel DefaultModel() {
 	set(Surface::Dust, 0.62, 0.82, 2.0, 0.14, false, 0.62, 0.16);
+	// Wet tarmac: DR2 TRMW / TRMD = 0.743 / 1.208 = 0.615, wet gain pair long 0.667 / lat 1.498.
+	set(Surface::AsphaltWet, 0.62, 0.62, 2.0, 0.00, true, 0.62, 0.00);
+	m.surface[static_cast<int>(Surface::AsphaltWet)].long_gain = 0.667;
+	m.surface[static_cast<int>(Surface::AsphaltWet)].lat_gain = 1.498;
 	// Authored road detail (real scales): asphalt aggregate is mm-scale at a few cm wavelength, a kerb is a
@@ -71,6 +75,7 @@ SurfaceModel DefaultModel() {
 	detail(Surface::Ice, 0.0006, 0.15, 0.0, 0.0, 16.0);
+	detail(Surface::AsphaltWet, 0.001, 0.35, 0.0, 0.004, 16.0);
 	detail(Surface::Mud, 0.008, 0.30, 0.0, 0.0, 16.0);
@@ -118,6 +123,8 @@ bool ParseSurface(const std::string& name, Surface& out) {
 		{"ice", Surface::Ice}, {"mud", Surface::Mud}, {"rock", Surface::Rock}, {"paint", Surface::Paint},
 		{"paving", Surface::Paving}, {"dust", Surface::Dust},
+		{"wet", Surface::AsphaltWet}, {"wet_tarmac", Surface::AsphaltWet}, {"asphalt_wet", Surface::AsphaltWet},
 	};
--- a/unreal/DriftCore/src/Vehicle.cpp
+++ b/unreal/DriftCore/src/Vehicle.cpp
@@ -721,8 +721,15 @@ Vec2 Vehicle::TireForce(WheelState& wh, double omega, double dt) const {
 	// Surface curve evaluated on the blended footprint contact: static at standstill, dynamic once the
 	// patch slides at slip_speed. Grip is separate from the contact's roughness and drag.
 	const double grip = SurfaceContactGrip(wh.contact_sample, v_slide);
 	wh.surface_grip = grip;
 	wh.contact_sample.grip = grip;
-	return wh.tire.Compute(sr, sa, wh.fz, grip, v_slide, wh.ts);
+	// Per-surface tyre mu gains (1.0 everywhere except wet tarmac; dry tarmac has wet weight 0).
+	const int iw = static_cast<int>(Surface::AsphaltWet);
+	const SurfaceModel& sm = GetSurfaceModel();
+	const double ww = Clamp(wh.contact_sample.weights[static_cast<size_t>(iw)], 0.0, 1.0);
+	const double gain_long = 1.0 + ww * (sm.surface[iw].long_gain - 1.0);
+	const double gain_lat = 1.0 + ww * (sm.surface[iw].lat_gain - 1.0);
+	return wh.tire.Compute(sr, sa, wh.fz, grip, v_slide, wh.ts, gain_long, gain_lat);
 }
```

## 4. What a test drive would show, and how to tell if it went too far

- **Gravel**: the car should slide more and need more steering to hold a line; throttle makes the
  rear step out sooner. Too far if the car feels like ice, cannot put power down at all, or the
  gravel times fall far below the grass surface.
- **Ice**: the car should still be slippery but catchable, about as grippy as gravel, not like
  soap. Too far if the car grips and corners like dry tarmac, or feels the same as gravel.
- **Wet tarmac**: less grip than dry (about 0.62 of dry), and the rear steps out with more
  throttle than dry. The car should still turn in and stop on the wet line. Too far if the car
  feels like ice or spins on light throttle.
- **Dry tarmac check**: the drift numbers, steering feel and braking distance on dry Asphalt must
  be identical to before the patch. If they move, the gains were applied on dry tarmac by mistake.
- How to tell from numbers: compare the telemetry slip angle and yaw rate on the same corner on
  dry tarmac (must not change), and on gravel/ice/wet (should show more slide for the same
  steering and throttle). The existing surface tests in `unreal/DriftCore/tests` check the default
  surface values; update the Gravel/Ice expectations only in the same patch that turns this on.

No DriftCore file is changed in this pass.
