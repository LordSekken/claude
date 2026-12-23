# Force feedback: Assetto Corsa, ACC, DiRT Rally 2.0, and DriftCore

Measured from the game code on 2026-12-23. All addresses are virtual addresses (image base
`0x140000000`). "Proven" means read directly from disassembly/decompilation of the shipped exe
(AC with `acs.pdb`, ACC and DR2 shipping x64 exes). "Guess" means inferred from behaviour or a
constant we chose. No game code is copied; DriftCore uses its own implementation.

- AC: `E:/SteamLibrary/steamapps/common/assettocorsa/acs.exe` (AC 1.x, symbols from `acs.pdb`).
- ACC: `.../AC2/Binaries/Win64/AC2-Win64-Shipping.exe` (UE4, no PDB, symbols by pattern/RTTI).
- DR2: `D:/Games/DiRT Rally 2.0/dirtrally2.exe` (Ego engine, no PDB, RTTI names in `.rdata`).
- AC owner config (Zac): `controls.ini` FF_GAIN=0.7, FILTER_FF=0.04, LOCK=900, ABS=0.21, CURBS=0.2,
  ROAD=0.5, SLIPS=0.09, UNDERSTEER=0, CENTER_BOOST_GAIN=0, MIN_FF=0; `ff_post_process.ini` LUT
  `g920.lut`; `assetto_corsa.ini` FF_SKIP_STEPS=0, ENABLE_GYRO=0, DAMPER_GAIN=1, DAMPER_MIN_LEVEL=0,
  LOW_SPEED_FF SPEED_KMH=3 / MIN_VALUE=0.24.

## Element-by-element table

"DriftCore" is the state after this change (commit on `claude/drift-simulator-map-gen-k0sgp9`).

| Element | AC | ACC | DR2 (Ego) | DriftCore (after this change) |
|---|---|---|---|---|
| Main torque source | Surface torque about front kingpins: `Car::getSteerFF 0x140272180` sums `Suspension::addForceAtPos 0x1402c0bf0` / `addTorque 0x1402c0f10` (front suspension vtable +0x30) from tyre force + Mz; `out = -(mzCurrent + gyro) * 1.4` | Same idea, per physics step at 400 Hz: `FUN_14347dc80`, front suspension torque (vtable +0x38), `T_pure = T * clamp(1 - s*gyroGainTyres, 0, 1)`, `ff = -(T_pure + gyro) * 1.4 * ffMult(+0x74)`, debug fields FF_PURE (+0x6090) / FF_GYRO (+0x6088) | Not a physical torque: 15-point steering-position LUT effects per class (`FFBEffect*` RTTI, updates `FUN_14078f150` SAT, `0x14078e160` Suspension, `0x14078bb40` CenterWheel, `0x14078ad90` BaseFriction, `0x14078d3a0` Skid, etc.), combined by `FFBBlendCombinator FUN_140791050` (45 floats = 15 force + 15 weight + 15 gain per slot, 0xb4 bytes) | Own front-tyre torque about kingpins (real tyre force + pneumatic trail, caster/KPI), `T/ffb_torque_ref` linear; `FfbSteerFall` measured shape on top |
| Geometry | 3D suspension kinematics + caster/KPI in `Suspension` (front steer torque about kingpin axis); car `FFMULT` set via `CarAvatar::setFFMult 0x1400da160` / `getFFMult 0x1400d3490` | Same, plus gyro gains from `APhysicsAvatar::InitPhysics 0x140e7ed40` (gyroGainFF, gyroGainTyres) | Car setup fields only (steer range, speed, friction channels, steer angle); no kingpin model | Double-wishbone kinematic table (kingpin point/axis, caster/KPI/jacking), per-car `ffb_torque_ref` (FFMULT folded in) |
| Torque filter | `FILTER_FF` 1-pole on `mz` in `getSteerFF`: `mzCurrent = mz + (mzCurrent - mz)*ffFilter`, owner 0.04, at 333 Hz | None found in `FUN_14347dc80` (no filter on T before sendFF) | `ffb_high_pass` config key (`FUN_140d889d0`, struct +0x30..0x32 with `ffb_force`, `ffb_friction`); actual filter not fully traced | 1-pole on column torque, `filter` 0.04, continuous equivalent `pow(f, dt*333)` |
| Dynamic damping / gyro | `getSteerFF 0x140272180`: `((steerLock*steer - lastSteerPos)*333.33334/|steerRatio|) * (|wFL|+|wFR|) * I_front * gyroWheelGain`; owner `ENABLE_GYRO=0` → 0 | Gyro term `(steerLock*steer - prev)*400/|steerRatio| * s * gyroGainFF` plus tyre torque reduction `1 - s*gyroGainTyres`; `s` = front wheel spin speeds | Not the same: steering-rate reconstruction in SAT `FUN_14078f150` (steer angle / range, bell curve 2/(e^-x+e^x)) | `dynamic_damping` 0 default (AC gyro off); when on: `-dd * 0.30 * I * sum|w| * steer_rate` (AC form, N m scale) |
| Low-speed gain | `Car::onTyresStepCompleted 0x140274cd0`: below `LOW_SPEED_FF SPEED_KMH` (3) `lastFF *= lerp(MIN_VALUE, 1, clamp(kmh/3))`, owner MIN_VALUE 0.24; before gain/floor/LUT | No separate low-speed torque gain; whole-force ramp in `sendFF` instead (below) | SAT `FUN_14078f150` speed factor `clamp(|v|/threshold,0,1)`; Suspension `FUN_14078e160` ramp `clamp((|v|-0.44704)/1.78816,0,1)` (1→5 mph) and weight `(clamp((|v|-2)/28,0,1)*23+2)/25` (2→30 m/s) | In `FfbShape` first, on `x`, 3 km/h / 0.24 (AC order) |
| Min-force floor | `DICarControl::sendFF 0x140080e40`: if `|ff| < clamp((kmh-1)*0.2,0,1) * minFF` → `sign(ff) * ramp * minFF`; applied BEFORE gain/LUT; owner MIN_FF 0 | `sendFF 0x143465ce0`: `|ff| < min_ff(+0x1ec)` → `sign(min_ff)` first (no speed ramp), set via `setCommandsSettings 0x143465e90` | `FFBCenterWheelEffect FUN_14078bb40`: clamp((|steer|-min)/(max-min)) × clamp((channel-max)/range) × scale (`DAT_1415a9cc0`), 15 samples | In `FfbShape` second, ramped by `FfbFade()` (ACC/AC ramp), pre-gain; default 0 |
| Gain chain | `DICarControl::getFFGlobalGain 0x140080790` = FF_GAIN (0.7 owner); `Car::getFinalFF 0x140270960` = ffGain × lastFF × userFFGain; `sendFF`: `(ff + vib) * ffGain * userGain`; `InputDevice::sendFF 0x14023f9b0` ×10000 | `sendFF`: `(ff + vibration(+0x29c)) * gain(+0x1c0) * userGain`; `ForceFeedbackGain` string 0x3c6aaa8; `forceFeedbackIntervalSteps` 0x3c6a878 | Global effect gains `FUN_14051f180` from car setup (+0x148..+0x168) into `DAT_1415a9ca0..0x1415a9cc0`, clamped 0..1.5: e.g. friction `0x1415a9ca8`, suspension `0x1415a9cac`, center `0x1415a9cc0`, SAT `0x1415a9ca0`; per-device periodic/constant send `FUN_140cc2280` (DI nominal 10000) | `gain` 0.90 (FF_GAIN 0.7 × FFMULT folded into `ffb_torque_ref`), after floor, before LUT |
| Post-process | `FFPostProcessor::getProcessedFF 0x140279a80`: LUT (`g920.lut`) or gamma; applied AFTER gain, to total force including vibrations; owner TYPE=LUT ENABLED=1 | Optional post-process in `sendFF` if flag +0x200 set (call `0x1434ab830`), after gain | None found (effects are direct curves) | `FfbPost`: LUT if loaded (g920.lut), else `|x|^gamma`; applied after gain, force only (vibrations bypass LUT) |
| Whole-force low-speed fade | None (only low-speed gain + floor ramp above) | `sendFF`: whole force multiplied by `clamp((kmh-1)*0.2, 0, 1)` (1→6 km/h) | Speed ramps inside effects (SAT linear, Suspension 1→5 mph, weight 2→30 m/s) | Removed from force; `FfbFade()` kept only for helper deadzone lift |
| Steering-dependent falloff | None in `getSteerFF`/`sendFF`; torque falls with physics (pneumatic trail / caster). Flat-spot/blister sawtooth only if `|wF|sum > 7` (unverified constants) | None code-side; post-process LUT/gamma only | SAT soft clip `FUN_14078f620`: `|x|<=0.9 → x`, above: `0.9 + 0.1*(1 - exp(-10*(|x|-0.9)))`; CenterWheel band | `FfbSteerFall` 0.70 from 0.60 lock (measured AC live-run fit, NOT an AC code fact) |
| Damper | `onTyresStepCompleted`: `DAMPER_GAIN * lerp(DAMPER_MIN,1,clamp(1 - kmh*0.1))` (1 parked → min by 10 km/h); owner GAIN 1 MIN 0; `GUID_Damper` | `sendFF` damper argument: 0.8 constant in normal branch; alternate branch `lerp(0.5, physics+0x1dc, clamp(kmh/10)) * physics+0x1e0` or 0.5→+0x1dc when `FUN_14345cd90()` (condition not confirmed) | Damper not used by the effect list; DI ramp/spring effects available in device layer `FUN_140cc2280` | `damper_gain` 1 × lerp(min 0, 1, 1 - kmh/10): matches AC formula |
| Spring effect | None: `InputDevice::initFF 0x14023f580` creates only `GUID_ConstantForce` and `GUID_Damper` | Not checked (AC-style request path has no spring in sendFF) | `FFBSoftLockEffect` (RTTI, class effect) and DI spring/ramp wrappers present | **Changed: `ffb_spring_ = 0` always.** Helper source still creates a spring effect with coefficient 0 (harmless; AC creates none) |
| Road effect | `Car::pollControls 0x140274e70`: `sin(vibrationPhase*30) * clamp(|accG.y|,0,1) * clamp(speed,0,1)`, phase += speed*dt (30 rad/m); ROAD=0.5 | Strings `RoadEffects` 0x3c6ab00 / `ffRoadEffect`; vibration function not located (ACC code differs; unconfirmed) | Surface effects are separate classes (`FFBEffectSkid`, `FFBEffectSuspension`, `FFBEffectCollision`, `FFBTriggerEffect`, `FFBEffectCattleGrid`, `Split` sampler) with `ffb_surface` gain; not an IMU road-buzz formula | Same AC formula: `road_effects` 0.50 × |vertical body g| (20 ms smoothed), sine at `speed*30/2π` Hz; wheel vibration floats added by helper |
| Kerb effect | `Car::pollControls 0x140274e70`: per-wheel surface `VIBRATION_GAIN` / `VIBRATION_LENGTH` from `surfaces.ini` (stock: KERB 1.0 / 1.5 m, GRASS 0.2 / 0.6 m, SAND 0.2 / 0.3 m, others 0). A wheel counts if its surface has both > 0. Channel: amp = **max** gain, wavelength = **mean** length of those wheels; `saw(distance, wavelength) × clamp(Fz_FL,0,1) × clamp(Fz_FR,0,1) × clamp(speed,0,1)`; phase += speed·dt (distance, m) | Strings `KerbFFVibrationsGain` 0x3c652c0, `curbPressureLossMult`; formula not located (unconfirmed) | `FFBEffectSuspension` understeer/suspension curve; no per-surface kerb formula found; `ffb_surface` and surface types | **Changed**: per-surface `vib_gain` / `vib_len` on `SurfaceTuning` (Kerb 1.0 / 1.5, Grass 0.2 / 0.6, Sand 0.2 / 0.3, rest 0), blended into `SurfaceContact.vib_gain` / `.vib_len`. Channel = `kerb_effects × max gain × fronts-loaded × speed gate`, sawtooth at `speed / mean length` Hz. Old 0.6 constant removed |
| Slip buzz | `pollControls`: `s = max(0.75 * normalised slip)` over 4 wheels, `s = s*s` if <=1, `sin(slipPhase*120) * clamp(0.4*s,0,1) * clamp(speed,0,1)`; SLIPS=0.09 | Tyre sliding/friction effects in tyre solver; FFB vibration formula not located (unconfirmed) | `FFBEffectSkid` copies a stored 15-sample curve (`FUN_14078d890` returns `DAT_1415a9e80`); derived from tyre slip/friction channels, not AC's formula | Same AC formula: 0.09 × clamp(0.4*s) × 19.1 Hz sine, amps pre-multiplied by gain for helper (gain=1) |
| ABS effect | `pollControls`: 100 Hz square wave while ABS active; ABS=0.21 | Strings exist; not located | `FFBBurstWarning` (RTTI) / trigger effects | Slot silent (`abs_effects` 0.21 unused); no ABS in DriftCore |
| Other effects | Soft lock / center boost / understeer options (`FF_ENHANCEMENT`, `FF_TWEAKS`), all 0 in owner config; flat-spot sawtooth | Soft lock + center boost fields (`setCommandsSettings`: +0x1f0/+0x1f4/+0x1f8) | `FFBCenterWheelEffect`, `FFBSoftLockEffect`, `FFBEffectLateral`, `FFBEffectRev`, `FFBEffectCollision`, `FFBBurstWarning`, `FFBEffectCattleGrid`, `FFBSamplerEffect`, `FFBAddCombinator`, `FFBBlendCombinator` | Not implemented (AC owner values are 0) |
| Vibration mix point | Summed into force BEFORE gain and BEFORE LUT: `(ff + vib) * ffGain * userGain` → post-process | Same in `sendFF`: vibration +0x29c added before gain; post-process optional after | Effects combined in 15-point arrays before output | Vibrations computed with gain and added by helper AFTER `FfbShape` (gain+LUT) — **remaining ordering gap**, helper change needed for exact LUT-on-vibration |
| Update/output | Physics 333 Hz, FF skip steps 0; constant force + damper to DirectInput, ±10000 | Physics 400 Hz; `sendFF`; direct device send | FFB update task `FUN_140c2e7f0` ("FFB updateTask" / "GameFFB"), task callback `FUN_140c2f420`; DI effects created in `FUN_140cc2280` (GUIDs at 0x141421770/780/790/7a0) | 480 Hz body, FFB each substep; helper 1 kHz synthesis, 4 ms force smoothing |

## AC exact chain (as code facts)

1. `Car::getSteerFF 0x140272180`: `T = T_FL + T_FR` from the front suspension steer torques; Mz
   filtered by `FILTER_FF` (owner 0.04) at 333 Hz; optional gyro (owner off);
   `lastFF = -(mzCurrent + gyro) * 1.4`; optional flat-spot sawtooth above |wF|sum > 7 (not used
   by owner); optional understeer enhancement (owner off).
2. `Car::onTyresStepCompleted 0x140274cd0`: low-speed `lastFF *= lerp(0.24, 1, clamp(kmh/3))`
   below 3 km/h; `damper = 1 * lerp(0, 1, clamp(1 - kmh*0.1))`; calls controls provider sendFF.
3. `DICarControl::sendFF 0x140080e40`: optional center boost (off); floor
   `m = clamp((kmh-1)*0.2, 0, 1) * MIN_FF` (MIN_FF 0, so no floor); skip-steps 0; optional soft
   lock (off); `out = (ff + currentVibration) * FF_GAIN * userGain`.
4. `FFPostProcessor::getProcessedFF 0x140279a80`: `g920.lut` (|x| → table, sign kept) on the
   total force. LUT is close to linear and slightly above it (0.1→0.087, 0.5→0.479, 0.9→0.853,
   1→1).
5. `InputDevice::sendFF 0x14023f9b0`: constant force ×10000; damper ×10000. No spring.
6. Vibrations (`Car::pollControls 0x140274e70`), all × `clamp(speed m/s, 0, 1)` and clamped
   +-1 in `DICarControl::setVibrations 0x140081010`:
   - Phase: `vibrationPhase += speed × dt`, so phase is distance in metres. The slip phase
     advances with `dt` (time).
   - Curb: any tyre whose `surfaceDef` has `vibrationGain > 0` and `vibrationLength > 0` counts
     (stock AC: KERB, GRASS, SAND). Amp = max gain of those tyres; wavelength = mean length.
     `saw(phase, wavelength) × clamp(Fz_FL,0,1) × clamp(Fz_FR,0,1) × maxGain` (front loads only,
     even if a rear wheel is the one on the kerb).
   - Road: `sin(phase × 30) × clamp(|body accG.y|, 0, 1)` (30 rad/m).
   - Slip: `s = max over 4 tyres of 0.75 × ndSlip`; if `s <= 1` then `s = s²`; amp =
     `clamp(0.4 × s, 0, 1)`; `sin(slipPhase × 120 rad/s)` (19.1 Hz).
   - ABS: `squareWave(physicsTime, 100 Hz) × clamp(speed)` while ABS is active.
   - Engine: rpm fraction `(rpm/60)/(limiter fraction)` is also passed to the provider.
7. Surface data for the curb formula comes from `SurfaceDef` (see `docs/dr2-road-feel.md`
   section 10). `SurfacesManager::loadSurfaceDefinitions 0x1401afad0` never reads a
   `GRANULARITY` key (the field stays 0), and no stock surface sets it.

## What was different in DriftCore after b30db16, and status now

| Difference | Numbers | Status | Proof |
|---|---|---|---|
| Whole-force 1→6 km/h fade | DriftCore multiplied all force by `clamp((kmh-1)*0.2)`; AC does not (only floor ramp + <3 km/h gain) | **Fixed**: removed from `FfbShape`; `FfbFade()` kept for deadzone lift | Proven (AC `onTyresStepCompleted` / `sendFF`) |
| Steering spring at rest | DriftCore sent spring 0.12 parked (0 by 5 m/s); AC `initFF` creates no spring | **Fixed**: `ffb_spring_ = 0` always; helper still creates zero-strength spring | Proven (AC `InputDevice::initFF 0x14023f580`) |
| Chain order | DriftCore was gain → LUT → floor → low-speed; AC is low-speed → floor (ramped) → gain → LUT | **Fixed** in `FfbShape` (tests added: floor 0.13 at gain 0.9 → 0.117; no fade at 4.32 km/h) | Proven (AC `sendFF` + `getFinalFF` + `getProcessedFF`) |
| Vibrations bypass LUT / added after gain | AC `(ff+vib)*gain` then LUT; DriftCore adds vib after `FfbShape` (helper sums `f + v*gain`, gain field 1) | **Open**: needs helper protocol/table change (helper source `drift-sim/native/ffb/ffb_helper.c`); magnitude difference is small with `g920.lut` (≤ ~5 % at mid force) | Proven gap (AC `sendFF` order) |
| `FfbSteerFall` 0.70 from 0.60 | AC code has no steer-dependent multiplier | **Kept** as measured AC live-run compensation; label as fit, not code fact. Do not remove without a new AC log at high steer | Measured, not in code |
| `FfbGain` 0.90 vs AC FF_GAIN 0.7 | AC final gain = FF_GAIN × FFMULT; DriftCore folds FFMULT 1.8 into `ffb_torque_ref` (0.7 × 1.8 ≈ 1.26 before torque scaling, tuned to 0.90) | Equivalent by design; not a code gap | Proven structure, calibrated values |
| Kerb stripe 0.6 m and load gating | AC: per-surface `VIBRATION_GAIN` / `VIBRATION_LENGTH`; amp = max gain of vibrating wheels, wavelength = mean length; gated by clamp(Fz_FL)×clamp(Fz_FR) | **Fixed**: per-surface gain/length (stock KERB 1.0 / 1.5 m, GRASS 0.2 / 0.6, SAND 0.2 / 0.3). Kerb rate is now `speed/1.5` Hz (was `speed/0.6`), kerb amp 1.0/0.6 = 1.67x higher. Test updated | Proven (AC `pollControls`, stock `surfaces.ini`) |
| Fuel/damper matches | AC damper formula vs DriftCore identical | Match | Proven |
| Filter | AC 1-pole at 333 Hz with weight 0.04 per step; DriftCore `pow(0.04, dt*333)` = same continuous pole | Match | Proven |
| Gyro | AC owner off; DriftCore `dynamic_damping` 0 | Match (default) | Proven |
| Min force default 0 | AC owner 0; LUT does the centre lift | Match | Proven |
| Flat spot / center boost / soft lock / understeer | AC owner all 0/off | Not implemented; no effect at owner settings | Proven |

## ACC: what changed from AC

Source: `FUN_14347dc80` (steering FF), `0x143465ce0` (`sendFF`), `0x143465e90`
(`setCommandsSettings`), tyre solver `0x1434cabd0`, `APhysicsAvatar::InitPhysics 0x140e7ed40`,
strings `KerbFFVibrationsGain`, `forceFeedbackIntervalSteps`, `ForceFeedbackGain`,
`DynamicDamping`, `RoadEffects`, `MinimumForceFeedback`, `Wheel*` variants.

- Physics step 400 Hz (AC 333 Hz). Steering torque from two front suspension torques (vtable
  +0x38). No `FILTER_FF` on the torque. `FF_PURE`/`FF_GYRO` debug split.
- Dynamic damping is real: `s = |spinL|*k + |spinR|`; pure torque multiplied by
  `clamp(1 - s*gyroGainTyres, 0, 1)`; gyro torque `(lock*steer - prev)*400/|ratio| * s *
  gyroGainFF`. Gains from car physics data, not just a slider.
- Gain chain: `sendFF` has `min_ff` floor without speed ramp, then whole-force speed factor
  `clamp((kmh-1)*0.2, 0, 1)` (1→6 km/h) multiplied into the force, soft lock branch,
  `(ff + vibration) * gain * userGain`, optional post-process (`+0x200` flag), separate damper
  (0.8 in the normal branch).
- Low-speed torque gain (<3 km/h) is replaced by the whole-force 1→6 km/h ramp. No `MIN_FF`
  ramp; min force is a step.
- Damper default 0.8 (AC formula gives 1 at rest, 0 by 10 km/h). Alternate damper branch uses
  car physics fields +0x1dc/+0x1e0/+0x1e4 (condition `FUN_14345cd90` unresolved).
- Tyre model (`0x1434cabd0`, same SCTM skeleton, double precision): camber thrust; rubber-friction
  law is a bell over log10 sliding speed that shifts with temperature, with a friction floor;
  water channel; shape `t<=1: 1-(1-t)^1.3`, `t>1: 1` (AC exponent is 3); anisotropic combined slip;
  Mz trail; energy-conserving thermal model with airflow and wet cooling.
- Effects in physics avatar: puddlesGain, marblesAccumulationGain, marblesDissipationGain,
  gyroGainFF, ffRoadEffect, gyroGainTyres, rainRRMult, curbPressureLossMult. Strings exist for
  per-wheel FFB gains/damping/road/min-force (`WheelForceFeedbackGain`, `WheelDynamicDamping`,
  `WheelRoadEffects`, `WheelMinimumForceFeedback`).
- Track state vs physics grip (pass 3): the physics grip path has a per-contact wet/rubber-like
  scalar. `Tyre::step 0x1434945b0` computes `L = FUN_143476320(settings, *(.)) *
  (1 + 0.5 * Perlin(x*0.1, z*0.1))` plus a per-vertex puddle term; `FUN_143476320` ramps with
  `|v|` from 1.5 to `settings+0xc0`, lerps between `settings+0xbc` and `settings+0xc4`, and
  multiplies by `settings+0x214`. `L` then selects per surface record
  `grip = lerp(dry(+0x28), wet(+0x30), L^exp(+0x38))` in `Tyre::addTyreForcesV10 0x143490be0`.
  The track-state fields serialized by `FUN_1434ff6e0` / `FUN_143505450` (`rubberLevel`,
  `wetDryLineLevel`, `marblesLevel`, `puddlesLevel`) still feed the road shader only; no proven
  write from that track state into `settings+0xbc/0xc0/0xc4` was found. Is the
  `car+0x601c[wheel]` input (`Car::postStep` copies it from `car+0x6300`) the rubber/wet line
  value? The writer of `car+0x6300` is not located, so the link is **not proven**.

What matters for our feel:
- Large: tyre shape exponent 1.3 vs AC 3 (peak and post-peak falloff change the aligning-torque
  curve we copy through the kingpins); gyroGainTyres torque reduction + gyroGainFF (steering-rate
  feel at speed); no torque filter (slightly quicker rim response); whole-force 1→6 km/h ramp
  (parked/creep only, visible).
- Small: sendFF min-force step vs ramp (ours MIN_FF is 0); damper 0.8 vs AC 1 parked (moderate
  at standstill, zero by 10 km/h); optional post-process flag (owner uses LUT in AC, ACC UI may
  not); vibration formula (not located in ACC; likely analogous but different constants).
- Not needed for DriftCore now: ACC puddles/marbles/rain/curb pressure loss/thermal wet cooling
  (surface model already has rubber/marbles and wet/loose grip).

## DiRT Rally 2.0 (Ego engine)

Source: `dirtrally2.exe`, image base `0x140000000`, RTTI names in `.rdata`
`0x1415cde08..0x1415d21f0`: `ffb@vehicleDynamics::FFBOutputEffect<0..5>`,
`FFBBaseFrictionEffect`, `FFBBurstWarning`, `FFBCenterWheelEffect`, `FFBEffectCollision`,
`FFBEffectRev`, `FFBEffectLateral`, `FFBEffectSkid`, `FFBSoftLockEffect`, `FFBEffectSuspension`,
`FFBTriggerEffect`, `FFBEffectPrototypeSelfAligningTorque`, `FFBSamplerEffect`,
`FFBEffectCattleGrid`, `FFBAddCombinator`, `FFBBlendCombinator`, `IFFBEffectConfig`,
`ICarFFBAccumulationListener`; DirectInput wrappers `FSCmdFFBEffect*` (constant, ramp, spring,
damper, sine/saw/square/triangle).

Architecture (proven from decompiled constructors/updates):
- Each effect class builds a 15-sample curve over steering position into an output slot
  (`0xb4` bytes = 45 floats: 15 force, 15 weight/direction, 15 gain). Effect update signatures:
  `(this, speed_or_dt, car_state, slots_array)`.
- Constructors: friction `0x14078ac90`, center `0x14078b920`, collision `0x14078bea0`,
  rev `0x14078c560`, lateral `0x14078cb50`, skid `0x14078d070`, soft lock `0x14078d8b0`,
  suspension `0x14078dd90`, trigger `0x14078e690`, SAT `0x14078ee00`, sampler `0x14078f6e0`,
  cattle grid `0x14078fd40`, add-comb `0x140790430`, blend-comb `0x140790c80`, outputs
  `0x140767860` / `0x140768070`.
- Updates: friction `FUN_14078ad90`; center `FUN_14078bb40`; suspension `FUN_14078e160`;
  SAT `FUN_14078f150` (soft clip `FUN_14078f620`); add `FUN_140790900`; blend `FUN_140790e50`
  -> `FUN_140791050`; skid `FUN_14078d3a0`; copies `FUN_14078d7b8`.
- Config parsing: `FUN_140d889d0` reads `ffb_force`, `ffb_friction`, `ffb_high_pass`, priority,
  device sections (struct fields +0x24/+0x28/+0x2c etc); `FUN_14051f180` reads car setup channels
  +0x138..+0x168 (`ffb_engine`, `ffb_surface`, `ffb_cabin`) into nine global gains
  `DAT_1415a9ca0..0x1415a9cc0`, clamped 0..1.5; `FUN_140038010` registers per-wheel keys
  (`wheel.soft_lock`, `self_aligning_torque`, `wheel.friction`, `tyre.friction`, `tyre.slip`,
  `soft_lock`, `centre_force_enabled`, `centre_force`, `ffb_override`, `ffb_enabled`);
  `FUN_140b5e4e0` reads rumble keys (`maxRumbleDelay`, `minRumbleDelay`, `speedForMaxRumble`,
  `roughnessForMaxRumble`, `roughnessForMinRumble`, `minRumbleMagnitude`,
  `maxRumbleSteeringValue`, `maxRumbleBodyValue`).
- FFB task: `FUN_140c2e7f0` ("FFB updateTask" / "GameFFB"), task callback `FUN_140c2f420`,
  8 wheel/device objects created in `FUN_140c2f2f0` (0x610-byte objects), device effect setup
  `FUN_140cc0870` / `FUN_140cc2280` (DirectInput enum at 0x141421770..0x1414217a0, nominal
  10000). Output effect versions 0..5 map to DirectInput effect types (constant, ramp, periodic,
  spring, damper, etc. — vtable slots not individually decoded).

Effect formulas found (constants in code):
- **BaseFriction** `FUN_14078ad90`: `level = 0.5 * (wheel_friction(+0xa4) +
  tyre_friction(+0x4c)) * scale(+0x10)`, low-passed/ramped over 15 points from previous to
  current, clamped ±1, times global friction gain `DAT_1415a9ca8`.
- **Suspension** `FUN_14078e160`: builds opposite-sign step curves over steering position
  relative to a moving band (two thresholds +0x24/+0x28), speed gating
  `clamp((|v|-0.44704)/1.78816, 0, 1)` (1→5 mph) and weight `(clamp((|v|-2)/28,0,1)*23+2)/25`
  (2→30 m/s), scale +0x10, global gains `0x1415a9cac`/`0x1415a9ca8`.
- **SAT** `FUN_14078f150` + soft clip `FUN_14078f620`: front friction/load normalised torque
  estimate, steering-angle bell curve `2/(e^-x+e^x)`, speed factor `clamp(|v|/threshold,0,1)`,
  scale +0x10, global gain `0x1415a9ca0`, then soft clip: linear to 0.9, then
  `0.9 + 0.1*(1 - e^(-10*(|x|-0.9)))`.
- **CenterWheel** `FUN_14078bb40`: `clamp((|steer|-min)/(max-min)) *
  clamp((channel-max)/range) * scale`, global gain `0x1415a9cc0`.
- **Blend** `FUN_140791050`: blends two 15-sample effect sets by `clamp(1 - w*|input|, 0, 1)`
  and renormalises weights; **Add** `FUN_1407909b0` serialises parameters.

Mapping to our tyre model: DR2 is not a physical kingpin-torque model. It is a bank of synthetic
steering-position curves driven by friction, speed, steering angle and car setup channels, then
sent as DirectInput effects. Our kingpin torque from real tyre forces already carries load,
caster/KPI, pneumtic trail, slip and surface grip; DR2's effect list is mostly a cheaper
approximation of that. Worth taking:
- The SAT soft-clip shape above 0.9 (cheap, smooth saturation; we use LUT/gamma, could add as a
  curve option).
- The idea of precomputing 15-point curves per effect if we ever need to blend effects at low
  cost (our 480 Hz torque path does not need it).
- Wheel-vs-tyre friction averaging for a "base friction" feel term if we want a tyre-independent
  scrub rumble (we already have slip/kerb/road).
- Not worth taking: center-wheel band, understeer threshold bands, synthetic suspension and
  collision/trigger/cattle-grid effects, DR2's speed ramps (they conflict with AC's 3 km/h gain
  and no whole-force fade).
- DR2 surface effects are class-based (`Skid`, `Suspension`, `Collision`, `CattleGrid`,
  `ffb_surface` gain) with no AC-style measured formula; no constants map 1:1 to our surface
  model. Pass 4 found one direct surface link: the vibration effect updates `FUN_14095b330`
  (driven by `FUN_1409a7e40`, two 4-float channels) and `FUN_140a5ae00` read the surface
  bump magnitude and wavelength per wheel (`FUN_140733cb0` / `FUN_140733d00`, with the
  degradation blend `g = FUN_140753a70(FUN_140753a30())`) and turn them into vibration
  amplitude and phase (`speed / wavelength * 2*pi * dt`). So in DR2 the XML bumps change the
  FFB vibration, not the physics contact height (details in `docs/dr2-road-feel.md` 13.3).

## Changes made in DriftCore

Only AC-code-proven gaps were changed:
1. `FfbShape` order now matches AC `sendFF`: low-speed gain (<3 km/h) → minimum-force floor
   (ramped by `clamp((kmh-1)*0.2)`, pre-gain) → gain → `FfbPost` LUT/gamma.
2. Whole-force 1→6 km/h fade removed from the returned force. `FfbFade()` remains as the
   MIN_FF ramp and helper deadzone scale.
3. Steering spring removed (`ffb_spring_ = 0` always). AC creates only constant force + damper.
4. Tests: `ffb parked` updated (no spring, damper > 0.9); new `ffb min force before gain`
   (0.13 at gain 0.5 → 0.065, and the settings test expects 0.90×0.13 = 0.117); new
   `ffb no whole-force fade` (20 N m / 100 N m at 4.32 km/h, gain 0.5 → 0.100, though
   `FfbFade()` = 0.664).

Remaining known differences (documented, not changed):
- Vibrations are added by the helper after the LUT; AC adds them before gain/LUT. Needs a helper
  protocol/LUT change.
- Helper source still creates a DirectInput spring effect (strength 0); AC creates none.
- `FfbSteerFall` is a measured compensation, not AC code.
- Kerb stripe length and gain now follow AC (1.5 m / 1.0 for the kerb, 0.2 for grass and sand).
  The front-load gate is still a boolean (AC uses clamp(Fz,0,1) × clamp(Fz,0,1)).

## Still needed from Zac

- Another AC drive with the FFB logger at high countersteer angles (to re-check `FfbSteerFall`
  against the real torque path). The kerb 0.6 m guess is now replaced by AC's `VIBRATION_LENGTH`.
- An ACC run with logging on the rig (to confirm the vibration formula and the `FUN_14345cd90`
  damper branch, which are unconfirmed from static analysis).
- A DR2 run with logging only if we want its per-car effect gains/curves; no code change is
  proposed from DR2.
