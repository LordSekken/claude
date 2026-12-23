# DriftCore vs DR2 tyre / grip gap list

Read-only comparison. DR2 numbers are the proven values from `docs/dr2-road-feel.md` (sections
16-18). DriftCore numbers are from `unreal/DriftCore` at this commit (Tire.h, Tire.cpp, Surface.cpp,
Vehicle.cpp) and the shipped car files. No code was changed.

## 1. How DriftCore grips (read from the code)

- **Peak friction**: per tyre `mu_lat` / `mu_long` (TireParams; default 1.10 / 1.15, BDC Miata
  1.308 / 1.283, Outback 1.11-1.14, AE86 1.08 / 1.13) times a surface grip multiplier
  (Surface.cpp defaults: Asphalt 1.00, Gravel 0.55 static to 0.90 dynamic, Ice 0.18 to 0.12, Snow
  0.50 to 0.40), times load, rubber friction law, tread temperature, pressure and camber terms.
- **Slip to force**: brush model in `TireModel::Compute`. `sx = k/(1+k)`, `sy = tan(alpha)/(1+k)`;
  normalised slip `u = c*s / (3*mu*Fz)`; combined `phi = hypot(ux, uy)`; below 1 the curve is
  `g = phi*(3 - 3*phi + phi^2)`, above 1 it is flat 1.0. The falloff at speed comes from the
  rubber friction law (Gaussian in `log10(v_slide / fric_v_peak)`, floor `tail`, default 0.80,
  `fric_v_peak` 2.0 m/s, width 0.8 decades).
- **Peak slip**: `peak_slip_angle` 8 deg and `peak_slip_ratio` 0.10 (set the brush stiffness).
- **Wet / loose**: the surface curve `static_friction -> dynamic_friction` at `slip_speed` 2.0 m/s
  (Gravel 0.55 -> 0.90, loose surfaces gain grip with slide; Ice 0.18 -> 0.12). No wet-tarmac state
  and no wet tyre state exist.
- **Load**: `LoadMuScale = (Fz / fz_ref)^(load_sens - 1)` with `fz_ref` 3500 N and `load_sens` 0.85.
- **Rolling resistance**: one global term `0.012 * mass * g` along `-vel` (Vehicle.cpp line 387);
  loose surfaces add a separate drag `drag * Fz` (Gravel 0.12).

## 2. Side-by-side table

DR2 values are group 0, matching condition row and compound, per-wheel blend w = 0.5 (section 18).

| # | Item | DR2 proven | DriftCore now | Mark |
|---|---|---|---|---|
| 1 | Tarmac peak friction | h0 = 1.208 (range 1.125-1.290) | tire `mu_lat`/`mu_long`: Miata 1.31 / 1.28, Outback 1.14 / 1.16, AE86 1.08 / 1.13, default 1.10 / 1.15; Asphalt 1.00 | close |
| 2 | Tarmac / gravel grip ratio | 1.208 / 0.431 = 2.80 (gravel = 0.36 of tarmac) | Gravel 0.55 static = 0.55 of tarmac, 0.90 dynamic = 0.90 | off |
| 3 | Ice / tarmac grip ratio | 0.450 / 1.208 = 0.37 | Ice 0.18 static = 0.18, 0.12 dynamic = 0.12 | off |
| 4 | Wet tarmac | TRMW h0 = 0.743 = 0.62 of dry | no wet-tarmac surface or state | missing |
| 5 | Peak slip speed | peak slip 20-22 mph = 8.9-9.8 m/s | `fric_v_peak` 2.0 m/s (4.5 mph), `fric_width` 0.8 dec | off |
| 6 | Curve exponent | 0.63: `pow(m, 0.63)`, `m` = normalised slip | brush `phi*(3-3phi+phi^2)` to the peak, flat 1.0 past it; Gaussian friction law in slip speed; no power exponent | off |
| 7 | Dry long / lat gain pair | 1.0 / 0.667 (mu_long : mu_lat = 1.50) | mu_long / mu_lat = 0.98 (Miata) to 1.05 (default, AE86, Outback) | off |
| 8 | Wet long / lat gain pair | 0.667 / 0.999 (ratio 0.667) | no wet tyre state | missing |
| 9 | Loose-surface slip boost | gravel: `1 + h8*h3 / pow(max(1, slip^2), h7)` with h8 0.5, h3 1.0, h7 0.3 = up to x1.5 | Gravel 0.55 -> 0.90 = x1.64 at 2.0 m/s; Dirt x1.25, Dust x1.32 | close |
| 10 | Rolling resistance per surface | h2 = 0.008 tarmac, 0.015 gravel, 0.01 ice | one value 0.012 for all surfaces, plus separate loose drag (Gravel 0.12 * Fz) | off |

Rows counted: **0 same, 2 close, 6 off, 2 missing** (10 rows).

## 3. What matching each off / missing row would change

- **2 gravel ratio (off)**: DriftCore gravel is ~1.5-2.5x grippier against tarmac than DR2.
  Lowering Gravel to 0.36 of tarmac gives a much looser feel on loose ground. Only loose
  surfaces change, so tarmac drift numbers stay the same.
- **3 ice ratio (off)**: DR2 ice has 0.37 of tarmac (close to gravel); DriftCore ice is 0.18.
  Raising it makes ice much more drivable (less like soap). Ice only, so drift numbers stay the same.
- **4 wet tarmac (missing)**: no change exists in DriftCore; rain would feel the same as dry.
  A wet surface at 0.62 of dry would add a real wet feel. New state only, dry tarmac stays the same.
- **5 peak slip speed (off)**: DR2 grip peaks at ~9 m/s slide, DriftCore at 2 m/s. Raising
  `fric_v_peak` makes sliding grip higher at drift speed (the car holds more grip in a long
  slide). This moves drift numbers on tarmac, so it needs a rig test, not a default change.
- **6 curve exponent (off)**: DR2 falls as a 0.63 power of slip; DriftCore is flat past the peak
  except for the friction law and `tail`. Adding the DR2 shape changes how fast grip falls past
  the peak. It moves drift numbers; per-car option only, with a rig test.
- **7 dry gain pair (off)**: DR2 has longitudinal gain 1.5x the lateral gain. DriftCore is near
  1:1. Raising `mu_long` against `mu_lat` changes power-oversteer and braking balance. It moves
  drift numbers; do not change defaults.
- **8 wet gain pair (missing)**: wet tyres in DR2 have lateral gain higher than longitudinal
  (0.667 / 0.999). Without a wet state nothing to match. New state only, dry numbers stay the same.
- **10 rolling resistance (off)**: DriftCore 0.012 everywhere, DR2 0.008 tarmac / 0.015 gravel.
  Per-surface values change coast-down (tarmac slightly less drag, gravel more). Small, but it
  touches tarmac, so test on the rig after the loose-surface rows.

## 4. Recommended order of work

1. **Safe now (no change to tarmac drift numbers)**: rows 2, 3, 4, 8. These only edit or add
   loose / wet surface values in Surface.cpp and a new wet-tarmac entry; Asphalt, tyre and
   solver code stay untouched. Gravel 0.36 of tarmac, Ice 0.37 of tarmac, wet tarmac 0.62 of dry.
   Can be done and checked with the existing surface tests plus a short gravel/rain drive.
2. **Rig test first (may move drift numbers)**: rows 5, 6, 10 and row 7 if wanted. Add them as
   per-car / per-surface options, keep the current defaults, and compare on the G920 and
   telemetry before turning any on.
3. **Leave alone**: row 7 dry gain pair as a default, row 9 (already close), row 1 (already close:
   per-car mu stays the reference; do not copy DR2 1.208 as an absolute value).

Safest first change: row 2 (gravel / tarmac ratio). It only changes the Gravel entry of the
surface model, so tarmac drift numbers cannot move, and it is the largest proven gap (2.80 vs 1.82).

No DriftCore code was changed in this pass.
