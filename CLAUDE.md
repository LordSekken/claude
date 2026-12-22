# Project handoff: drift game (read this first)

The owner wants their own drift game with better physics and visuals than Assetto Corsa:
record real/Forza tracks, drive them in AC *and* in their own Unreal game, and eventually
load AC cars/tracks into it. Work branch: `claude/drift-simulator-map-gen-k0sgp9`
(push only there; no PRs unless asked). The rest of the repo root (`src/`, `index.html`,
vite files) is an unrelated web app.

## Working style the owner asked for
- Batch changes; only hand over a new build when a meaningful, tested batch is ready.
- Give exact click-by-click steps (they're new to GitHub/Unreal). Check instructions are current.
- Ask before creating files in their Google Drive. Never commit AC mod assets (Kunos/mod content).
- Personal project (owner, 2026-10-23): unpacking data.acd / ACC paks and reconstructing ACC/AC physics
  from decompiled code is OK for the owner's own use. Keep all Kunos/mod content and decompiled or
  reconstructed Kunos code out of git (C:\Dev\ac_re, C:\Dev\acc_recomp); never redistribute it.

## Layout
- `drift-sim/` – **Drift Lab** (Godot 4.4.1, GDScript). Garage/car builder, track editor,
  Forza Data Out recorder (`scripts/mapgen/forza_*.gd`), AC export (`scripts/ac/`), Unreal export
  (`scripts/unreal/unreal_track_exporter.gd`). Tests: `godot --headless --path drift-sim -s tests/run_tests.gd`
  (258 passing). Tools: `tools/export_ac_tracks.gd`, `tools/export_car_specs.gd`, `tools/build_hd_textures.py`.
- `unreal/DriftCore/` – engine-independent C++17 drift physics (no exceptions/RTTI). Own rigid body
  at 480 Hz, raycast suspension, combined-slip tyres, engine/turbo/clutch/gearbox/diffs, wall
  contacts, FFB. Frame: right-handed, +X right, +Y up, -Z forward, metres. Host implements
  `drift::World` (Raycast, BodyContacts). Build/test: `cmake -S unreal/DriftCore -B build && cmake --build build && ctest --test-dir build`.
- `unreal/DriftGame/` – **UE 5.5 project** (owner has UE 5.5.4 + VS 2022). `ADriftCarPawn` runs
  DriftCore (`DriftUE.h` axis map: UE.X=-z, UE.Y=x, UE.Z=y, x100 cm), `FDriftUnrealWorld` does line
  traces/overlaps, surface from mesh name (ROAD/KERB/GRASS/DIRT/GRAVEL/SAND/WALL) or component tag.
  Enhanced Input built in C++ (Forza-style pad + keyboard), HUD, chase/cockpit cams, placeholder box body.
  Cars: `Content/DriftData/Cars/*.json` (Drift Lab builds; default `outback98_wrx_rwd_drift`, the RWD EJ205 Legacy).
  `Scripts/build_track_level.py` imports `Tracks/<id>/<id>.glb` (from Drift Lab "Export for Unreal..."),
  sets complex collision, builds Poly Haven world-projected PBR materials, sky/sun/fog, PlayerStart from
  START/START_AHEAD markers, sets default map. Run in the Output Log (Cmd mode): `py "<full path>\build_track_level.py"`.
- CI: `.github/workflows/drift-lab.yml` (tests + Windows build + AC tracks; artifact DriftLab-windows),
  `.github/workflows/drift-core.yml` (DriftCore on GCC + MSVC).

## Status (where we left off)
- The owner uses `C:\Dev\claude\unreal\DriftGame` (the git checkout); the `C:\Dev\claude-claude-...`
  folders are old copies. Shinamoyama (FH6 recording, `user://tracks/forza_zone.json`, camber 75%)
  drives. Fixed: inverted road winding, checkerboard (roughness sampler must be Masks), car riding on
  the merged trees' auto collision box. DX12 + SM6 on (Nanite).
- AC cars: `tools/export_unreal_car.gd -- <ac car dir> <unreal project>` then `Scripts/build_car.py`
  (selects it via Content/DriftData/SelectedCar.txt). Test car: BDC Street v4 Miata in
  `...\DriftGame 5.5\test ars\bdc_streetspec_miata_v4` (data unpacked into its data/). glTF import is a
  +90 deg yaw off DriftUE (fixed on the car meshes). AC STEER_RATIO is signed - use its magnitude.
- G920 (Xbox version): ffb_helper.exe (built locally with MSVC + SDL3 3.2.8 VC package into
  Binaries/Win64 - not in git) streams "DLIN" controls (SDL) and runs FFB through raw DirectInput:
  SDL haptics never moved the G920; Logitech's driver only accepts a 1-axis cartesian effect on
  DIJOFS_X with direction +1. The game starts/stops the helper. Mapping: Config/DefaultGame.ini
  [DriftWheel] (G920 Xbox: A=0 handbrake, X=2 reset, shifter R=11, gears 1-6 = 12-17). Cameras
  chase/cockpit/hood (C or Y). T = FFB test. HUD top lines show wheel/pedal/button readout.
- FFB works on the owner's G920 (Logitech takes the push side from the effect direction, not the
  magnitude sign; controls are read from the same DirectInput device, axes by name/type).
- AC comparison (roadmap step 3, started): `Record AC Telemetry.bat` (ac_telemetry.exe, AC shared
  memory -> Documents\DriftLab\telemetry\ac_*.csv); DriftGame writes dg_*.csv in the same layout/signs;
  `drift-sim/tools/compare_telemetry.py` compares them. Owner's AC FFB: gain 70%, filter 4%, min 0,
  road 50, kerb 20, slip 9, ABS 21, near-linear g920.lut. DriftCore FFB now follows AC's measured
  force-vs-front-slip curve. Findings: importer had used tyres.ini's first compound (fixed: default
  compound + DY0/DY1 at 3.5 kN; peak slip angle = 0.75x FRICTION_LIMIT_ANGLE, calibrated to AC front slip vs
  lateral g), handbrake per wheel, CG height = radius + BASEY (was a 0.45 m guess; Miata 0.175), AC TRACK
  kept over model wheel pivots, sliding friction along slip velocity. Understeer ~0.6-1.0 deg/g (AC 0.55). Next:
  no camber model (BDC front static camber -4.6 deg) - add camber + roll geometry from AC data.
- AC replay scorer (`unreal/DriftCore/tools/ac_replay.cpp`, built with DriftCore): starts DriftCore in AC's
  recorded state for 0.25 s windows with the recorded inputs. BDC Miata/Brooklyn: RMS 2.7 deg (baseline 8),
  gain 0.93. AC shared memory updates at the frame rate (~64 Hz), not 100 Hz: old CSVs have fake t.
- Graphics presets Low/Medium/High/Epic/VR (`DriftGraphics`, F5, `drift.Graphics N`).
- Multiplayer (listen server): owner simulates own car, FDriftNetState replicated ~30 Hz (COND_SkipOwner),
  remote cars interpolated 100 ms behind. No car-to-car collision yet. Host/Join .bat files in DriftGame/.
  Tested with two -game -RenderOffscreen processes (logs: LogDriftNet Verbose). Pawn must NOT AutoPossess.
- Headless UE runs fail with DXGI 887A002B (access denied) when the owner's display is off/away:
  add -RenderOffscreen.
- Headless UE testing: `UnrealEditor.exe <uproject> -ExecCmds="py <script>"` (not -ExecutePythonScript,
  which quits) with a slate post-tick callback driving PIE; HighResShot for screenshots. Compiling
  needs the owner's editor closed (Live Coding blocks UBT).

## Roadmap agreed with the owner
1. Done: Shinamoyama drivable, AC Miata model + physics (AC-replay matched), G920 + FFB, graphics
   presets, multiplayer (listen server, car contact), VR prep (OpenXR; untested on the Quest 2), layered
   road materials. Next: owner test drive of this batch; road realism (texture filtering, Nanite
   displacement, tyre marks, lighting), driver body/arms, SDL gamepads (PS4/PS5/Switch/8BitDo),
   Steam sessions instead of IP join, camber model if replay shows a need.
2. AC importers: AC track (.kn5, Drift Lab already reads kn5) -> Unreal; AC car model + physics
   (Drift Lab `scripts/ac/ac_car_importer.gd` already reads unpacked data/*.ini) -> DriftCore spec.
3. AC telemetry recorder + side-by-side comparison (same car/corner in AC vs DriftGame: slip angle,
   yaw rate, speed) to tune DriftCore to match AC, then exceed it (tyre temp/wear, tyre relaxation
   length, suspension geometry, richer FFB) - every upgrade verified against the graphs.
4. Later ideas (not active): own-city tracks from OSM / Gaussian splats (AKASO EK7000 footage),
   traffic, road/roundabout maker.

### Owner's vision update (2026-10-23)
- One realistic sim for everything: drifting, track racing (GT3 at Spa with Corey - kerb/road feel matters most;
  AC's kerbs/road felt very different), off-road and rally (owner plans to buy a rally game for reference).
  Marbles not needed for now.

### Owner's vision (2026-10-17) - priority order
- Personal, for fun - NOT a product (owner, 2026-10-22). Originally framed as: a modern, buy-download-play drift sim (no modding needed) with physics realistic enough that
  sim min-maxers (friends Corey, John) prefer it; drift first, then rally stages / GT tracks (Monza, Spa)
  reuse the same "just realistic" physics. Multiplayer with friends is the point. VR that looks good and
  runs well (AC/ACC run badly in VR).
- Physics tuning philosophy (owner agreed): make each component physically right (geometry, mass, springs,
  published tyre data) and validate with standard manoeuvres (skidpad, step steer, sine sweep, braking,
  power oversteer) and ideally real-car phone GPS/IMU logs; AC telemetry is a cross-check, not the target
  (matching one log can hide cancelling errors). Tyres must have real ground contact (not soft-body FEA).
- Cameras: cockpit, cockpit-forward (wheel + dash), hood, bumper/grille, two chase, sideways drift cam;
  NeckFX (head-tracking plugin) support.
- Player models/skins (cel-shaded characters OK, e.g. Goku animated at 12-18 fps), rewind, photo mode.
- Later: AI car builder from service manual + spec sheet; soft-body crash damage (BeamNG-like);
  more Forza telemetry / FH5 & FH Japan drift zones; procedural drift-map generator (needs a model of
  what makes drift corner sequences fun).
- Test map: Brooklyn Park (not the personal Forza tracks).

### Chrono evaluation (started 2026-10-17)
- Chrono 10.0.0 at `C:\Dev\chrono` (local patch: ChPac02Tire.cpp slip clamp removed so Fy/Fx fall off
  past the peak), built Release core+vehicle in `C:\Dev\chrono_build` (Eigen 3.4.0 + CMake 4.4.4 in
  `C:\Dev\tools`). `drift-sim/tools/ac_to_chrono.py` converts an AC car + Drift Lab spec into Chrono JSON
  (double wishbones from AC hardpoints, static camber, Pac02 .tir scaled to AC grip) in `C:\Dev\chrono_cars`
  (not in git). `unreal/ChronoLab` (`chrono_lab perf|skidpad|replay|diag|reset`) - build dir `C:\Dev\chrono_lab_build`.
- Patch: `unreal/ChronoLab/chrono-10.0.0-pac02-falloff.patch` (apply to a fresh Chrono checkout).
- Solver: BARZILAIBORWEIN (100 it) for stepping - clutches/brakes are boxed (friction) constraints that a
  direct solver ignores (SPARSE_LU locked the clutch). SPARSE_LU only for the replay state reset (exact
  assembly). Reset must: re-aim the steering actuator + POSITION assembly, set wheel spins (+ about vehicle
  +Y = forward) and every ShaftBodyRotation shaft, iterate VELOCITY assembly + vehicle Synchronize (the
  gearbox driveshaft is kinematic), set gearbox input = output / ratio, and never rewind ChTime.
- Miata: 3.5x real time at 1 kHz on one core (~0.29 ms/step). Skidpad understeer 0.13 deg/g (AC 0.55).
  Steering lock calibrated to AC (`--calibrate=`; rack is non-linear). AC replay (Brooklyn, 1671 windows,
  glitch-filtered): Chrono untuned RMS 1.69 deg, corr 0.98, gain 1.07 (rotates ~1 deg more), speed -1 km/h
  per window at full gas; DriftCore (tuned to AC) RMS 1.11, corr 0.99, gain 1.02. Missing in the Chrono car:
  rolling resistance (old-format .tir), turbo boost map, camber effect on grip (PDY3=0), relaxation length.
- AC importer mass fixed: TOTALMASS includes the driver, + fuel x 0.74 (was -75 kg).
- In the game (2026-10-17): `unreal/DriftChrono` = DriftChrono.dll (C API `include/drift_chrono.h`, DriftCore
  frame; build `cmake -S unreal/DriftChrono -B C:/Dev/drift_chrono_build -DChrono_DIR=C:/Dev/chrono_build/cmake`,
  test `dc_smoke <ChronoCars dir> <car>`). DriftGame loads it at runtime (`DriftChronoBackend.cpp`) from
  Binaries/Win64 with Chrono_core.dll + Chrono_vehicle.dll (copied there, not in git); car files in
  Content/DriftData/ChronoCars/<spec id>/ (ac_to_chrono.py output, gitignored). Falls back to DriftCore if
  missing. DriftCore runs the driver aids (`Vehicle::ControlStep`) and takes Chrono's state
  (`ApplyExternal`) so HUD/telemetry/net/visuals are unchanged. F6 toggles physics; [DriftPhysics] Backend,
  [DriftChrono] FfbRackForce (rack N for full FFB). FFB = Chrono steering-rack load. Body contacts: walls/cars
  only (floors are the tyres' job) as penalty springs. Chrono neutral (1e20 ratio) blows up: DLL keeps a gear
  and opens the clutch. Pac02 patch also adds transient slip (relaxation length from the .tir PTX/PTY): the
  steady-state slip made free-rolling front wheels oscillate below ~15 km/h (24 kN rack spikes).
- Headless UE tests: `drift.AutoThrottle/AutoSteer/PhysicsLog/NoWheel/UseDriftCore` cvars (set NoWheel before
  Play so tests never drive the owner's G920). Headless editor runs ~3 fps (RenderOffscreen).

### Physics/feel batch (2026-10-19, from 8 research/audit agents)
- Owner: "feels obviously wrong" - AC countersteer tracks drift ~1:1 (0.67 lock at 40-50 deg), ours ~0.31; car spins;
  "doesn't rev right"; no sound. Grip driving matched AC.
- Fixed (audit-confirmed): importer power.lut /0.87 (+15% torque) removed; COAST_REF imported (95 Nm, was 33);
  clutch MAX_TORQUE imported (800, was 389); LIMITER_HZ fuel-cut pulses (33 Hz) - in DriftCore and per 1 ms step in
  DriftChrono (Chrono's EngineSimpleMap max speed was a soft wall = no limiter; max speed now limiter+1500 and
  zero-throttle map linear like AC); idle governor per step in DLL (idled at 0 rpm before); turbo lag from AC LAG_UP;
  H-shifter SetGear(instant) (was 0.2 s auto-shift cut + clutch hold); Chrono handbrake = AC HANDBRAKE_TORQUE via rear
  brakes (was 39%); axle/spindle spin inertia removed (+48% rear); lateral relaxation from AC RELAXATION_LENGTH
  (floor 0.1 m; template 0.47 m), longitudinal 0.4 m (shorter oscillated a free front wheel -> rack spikes);
  FFB damper 0 at speed; ffb_helper SetParameters with DIEP_NORESTART + direction only on sign flip (restart count traced).
- `unreal/DriftChrono/tests/dc_maneuvers.cpp`: ISO-style manoeuvres with real-car ranges (17/21 pass: braking 38 m
  100-0, drift hold 27 deg with countersteer/drift 0.7, idle 877, limiter in gear; fails: yaw phase lag 47 deg at 1 Hz,
  free-rev 16k rpm/s = AC's inertia, drift initiation transient).
- Still to do (research consensus): FFB = kingpin moment from per-wheel tyre forces through the AC hardpoint geometry
  (mechanical trail keeps it restoring past peak) instead of the averaged AcCurve; FFB loop at >=333 Hz (helper
  extrapolates T0 + dT/dtheta at 1 kHz); G920 min-force/LUT compensation; per-wheel surface + road texture in FFB;
  sound: `DriftAudio.h/.cpp` (UDriftEngineSynth, procedural engine + tyre synth, compiled but NOT wired/tested);
  camber in Pac02 (gamma never set); turbo boost into Chrono.

### Physics accuracy pass (2026-10-19) - goal: more accurate than ACC / Assetto Corsa Rally
- Owner's overarching goal: a racing sim more accurate than ACC / AC Rally (drift first). AC data is a
  cross-check, never the ceiling; prefer measured/published physics (e.g. tyre relaxation from literature, not AC's).
- CG height: AC BASEY is wheel centre relative to CG, so CG = R - BASEY - rest sag (BDC: 0.329 m; AC telemetry
  lateral load transfer says 0.338). Was R + BASEY = 0.175 (half). Importer + test fixed.
- Suspension (agent): ac_to_chrono wishbone()/build_car: ARB was ~55x too weak (Length/Width swapped, droplink
  misplaced), wheel rates 44/91% too stiff (motion ratio), dampers now AC bump/rebound slow/fast curves, built in
  AC's rest pose (springs unloaded at hardpoints -> rests 51/41 mm into bump), AC rack travel from
  LINEAR_STEER_ROD_RATIO (8.4:1 on centre, lock ~67 deg). Tool: unreal/ChronoLab/kinematics.cpp. Front: caster 4.5,
  KPI 12.4, mech trail 43 mm, scrub +80 mm, camber -5.9 at rest.
- Tyres (agent): Pac02 camber now computed (gamma was always 0), combined slip via tan(alpha) ellipse, relaxation
  shrinks with saturation (secant/initial stiffness); tir(): literature relaxation (~0.45 m lateral at 3 kN),
  one C for Fx/Fy, camber from AC DCAMBER/CAMBER_GAIN limited to radial-tyre ranges. Tool: ChronoLab/tyre_test.cpp.
- FFB: DriftChrono steer_torque = front tyre force+moment about each kingpin axis x d(road)/d(rim) (steering curve
  measured on a throwaway vehicle copy at load: assembling the live car left NaNs). [DriftChrono] FfbSource=Kingpin,
  FfbSteerTorque=50 N m full scale (soft limit). dc_maneuvers test 8 = simulated G920 rim in the loop.
- Manoeuvres now (combined car): understeer 0.53 deg/g (AC 0.55), max lat 1.09 g, braking 35.7 m 100-0; fails:
  yaw response time 0.35 s (<=0.30), phase lag 50 deg at 1 Hz (<=40) - suspects: AC inertia box 4.95 m long vs real
  Miata 3.95 m (yaw inertia too high), relaxation; drift-hold test driver commands road-wheel angles linearly
  (DLL maps steer_angle/lock to rack input) - the rack is non-linear now.
- Done 2026-10-19: yaw inertia = m*a*b*0.95 (dynamic index) minus corners (AC box was ~1.85x): response 0.18 s,
  lag 30 deg, all dc_maneuvers pass. H-shifter synchro model (DriftCore SelectGear: synchro_nm/gearbox_inertia,
  clutch-out only within shift_window_rpm = AC VALID_SHIFT_RPM_WINDOW, else GRIND on HUD; dog_box option).
- Owner drove it (2026-10-19): "a lot better"; centre shake at 13-18 km/h. Causes found with tests/dc_osc.cpp:
  Chrono's ShaftsDriveline2WD diff-lock clutch starts at modulation 0 = OPEN diff (rears split 20 rad/s); the DLL
  now engages it and sets the limit per step (AC preload + power/coast x input torque; welded = 1e5; car.json
  diff_*). Plus Pac02 carcass damping (MF 6.1 DAMP_RESIDUAL 0.002 s; env DC_CARCASS_TAU): free front wheels rang
  on the tyre spring under driveline surge -> scrub radius -> rim shake (11 -> 0.02 N m p-p). HostTerrain CellAt
  returned a reference into a cache that clears at 2M cells -> crash after a few km; now by value.
  Default map back to brooklyn_park. Open: rim-in-the-loop hands-off drift (test 8) tank-slaps at full throttle.
- FFB delivery (2026-10-22, ideas from irFFB, GPLv3 - reimplemented, not copied): ffb_helper runs at 1 kHz
  (timeBeginPeriod 1) with a 4 ms reconstruction filter on the per-frame force, and synthesises vibration
  (DLFB packet now 28 bytes: + vib_amp, vib_hz). DriftCore ApplyExternal adds AC-like effects: road (front
  load high-pass L-R), kerb rumble (front wheel on KERB, f = v/0.6 m), slip buzz (front slip > 6 deg, 40 Hz);
  gains [DriftWheel] FfbRoad/FfbKerb/FfbSlip. Owner's AC g920.lut is near-linear, so no min force added.
  Helper build: MSVC + SDL3-devel-3.2.8-VC (scratchpad, re-download if gone) + winmm.lib.
- FFB scale (2026-10-22): owner's AC vs our telemetry - in grip AC's final_ff is ~1.5x ours (post gain) and the
  owner countersteered only ~60% of AC in drifts (fronts left scrubbing -0.3 rad). FfbSteerTorque 50 -> 32: the
  simulated G920 (dc_maneuvers 8) then self-countersteers ~1:1 with front slip near 0 (at 50 it under-steered).
  scratchpad drift_ffb.py / grip_ffb.py style analysis: bin by drift angle / steer, compare final_ff and steer.
- Anti-stall (2026-10-22, owner: "keeps dying"): Inputs.anti_stall (default on, like AC): with the clutch pedal in
  use, engage <= clamp((rpm - 0.55 idle) / 0.4 idle) - spins and low-gear pull-aways drag to idle, no stall.
  Reset to spawn: wheel B (SpawnButton=1), Backspace, gamepad Menu.
- FFB findings (2026-10-22, AC drift recording vs ours at FfbSteerTorque 32): during drift initiation ours asks ~0.9
  force into countersteer (AC ~0.5) yet the rim winds at half AC's rate (owner holds it). `ffb_helper --bench`
  (no hands): G920 doesn't move below ~10 % force (one side needs ~20 %), linear above ~30 %, ~20 ms dead time,
  max ~4950 deg/s^2. Added FfbMinForce=0.08 (game-side lift, ramp over 2 %) and live strength: ] / [ or wheel
  RSB/LSB (FfbUpButton=9/FfbDownButton=8), 10 % steps of 32 N m, saved to the user Game.ini. Column torque split
  (dc_debug_column, DC_COL_TRACE=1 in dc_maneuvers 1): tyre moment ~2.5x the mechanical-trail part, but zeroing
  LTR barely changes the shape. AC's final_ff vs lateral g is linear (~0.6 g); ours rises fast then flattens.
- FFB curve (2026-10-22): AC's final_ff vs lateral g is linear (~0.6 g, grip) and ~0.5 mid-drift; ours (linear
  T/32) was ~3x AC at 0.15 g then flat. Output = soft-limit((T / FfbSteerTorque)^FfbCurve), ref 84 N m, exp 1.4
  fits AC in grip and mid-drift (T from the skidpad trace: 15/32/54 N m at 0.15/0.45/1.05 g). Live strength
  readout is now % of the DefaultGame.ini ref. Owner's last session was mostly parked (1% above 40 km/h).
- Cars from published specs: drift-sim/tools/spec_to_chrono.py (MacPherson struts, AWD with viscous centre
  coupling = c x driveshaft slip per step, strut kingpin FFB from car.json kingpin_lbj/top). 98 Outback first try:
  skidpad 0.71 g (understeer limit), 1.7 deg/g, 100-0 43.4 m. dc_maneuvers shift points now from car.json limiter.
- Engine sound: unreal/DriftEngineSound = engine-sim (MIT) headless C API (FREE/HOLD/ABSORB dyno modes,
  44.1 kHz mono), Outback EJ25 scripts (stock = EQUAL-length headers per owner; UEL = burble mod), des_render WAVs
  (samples/, gitignored). Build dir C:\Dev\engine_sim_build, winflexbison in C:\Dev	ools. ~40 % of a core per
  engine. Known: overrun too loud, idle very quiet, intake layer is ours. Not wired into the game yet.
- Next: G920 sound (DriftAudio.* compiled, not wired), owner's targeted AC recordings (hands-off release test).

## AC reverse engineering (2026-10-22)
- REA (rea-agents 6.7.0, MCP for Claude Code via `npx rea-agents setup --client claude_code`) + Ghidra 12.1.4 at
  `C:\Dev\tools\ghidra_12.1.4_PUBLIC` (REA rejects 12.2) + Temurin JDK 25. Target: AC `acs.exe` (x64; `.bind` =
  SteamStub entry wrapper, `.text` not encrypted - analyse statically, don't strip the stub). RTTI/profiler names
  help navigation: `Tyre::addTyreForces`, `Tyre::stepThermalModel`, `TyreThermalModel::step`, `Car::step`.
- Keep decompiled output and notes outside git (Kunos code); owner says the project is personal, not a product.
- AC install: `E:\SteamLibrary\steamapps\common\assettocorsa` ships `acs.pdb`; Ghidra/REA doesn't load it, so
  `C:\Dev\ac_re\pdbsyms.py` dumps public symbols -> `acs_syms.tsv` (name -> VA). Findings in
  `C:\Dev\ac_re\AC_PHYSICS_NOTES.md` (2026-10-23): SCTM tyre (v10+), old velocity-based brush tyre (v<10; BDC
  Miata is VERSION=1: XMU hump peaks at ~0.67 FLA, no falloff, camber divides Dy), kingpin-axis steer torque + FFB chain.
  ACC (`...\Assetto Corsa Competizione`) ships no PDB.

## Owner vision backlog (2026-10-25, not active - big token cost, do when asked)
- Play: tandem drifting; favourite drift zones (FH5 has better ones - extract when installed); map switcher
  across FH maps, normal race tracks, Mario Kart tracks; road racing in FH cities; a cops-and-robbers
  (Hot Pursuit) mode; an arcade-assist setting; planes and multiple vehicle types, ultra realistic.
- Visuals: 1080p minimum. OSM roads for any picked area (like BeamNG/AC tools) plus building/detail
  generation from Street View-style reference and AI (note: Street View imagery has licence limits - use for
  personal reference, don't republish it).
- Hosting rule: friends-only for extracted assets; public site only for original work or telemetry roads.
- Rocket League mode (backlog): ball-and-goal game with real cars; first-person / hood / in-car cam (NeckFX head
  look, follow the ball); x-ray for the ball (car fades or ball outline when occluded). Owner wants to mod
  Rocket League (no anti-cheat, mods work). Later: mix RL with the AC-style force feedback.
- Owner: Unreal left open on purpose.

## Own physics at ACC level (2026-10-25, DriftCore, in git) - the ONE physics mode going forward
- Owner: one physics mode; build ACC/AC-level physics in our own words (no Kunos code), cars should feel
  basically the same as in AC/ACC; don't open the game until the whole physics is done and tested.
  Future (not active): Descenders-style downhill biking in the same game.
- Tyre (Tire.h/.cpp): brush model with combined slip; rubber friction law (bell in log sliding speed,
  shifts with temperature; floor from `tail`); compound temperature window; rotating 3x16 tread ring +
  carcass + gas (ideal-gas pressure); pressure grip/stiffness; camber thrust + camber grip window;
  pneumatic trail; lateral relaxation; Archard wear. Per-wheel TireState in WheelState; Vehicle::ResetTires.
- Suspension kinematics (Suspension.h/.cpp): AC hardpoints (DWB / strut) -> linkage solved at load into
  travel x rack tables (wheel centre, camber, steer, kingpin axis; rack range auto-limited to reach).
  Car JSON geom_f/geom_r: drift-sim/tools/add_suspension_geometry.py <ac data dir> <car.json> (left wheel,
  body axes; AC (x,y,z) -> (x,y,-z)). rim_lock_deg (450). Steering: rack from steer angle, per-wheel steer /
  camber from geometry (falls back to Ackermann without geometry).
- FFB: column torque = sum over fronts of ((contact - pneumatic trail) - kingpin point) x (Fx, Fy, Fz) . axis,
  x d(road)/d(rim). ac_replay ... ffb fits it to AC's final_ff: BDC/Brooklyn slide+drift corr 0.87, linear,
  ref ~95 N m -> Vehicle::ffb_torque_ref = 95, exp 1 (grip corr 0.53: AC's road/kerb effects dominate).
- ac_replay (BDC, 0.25 s windows, warm tyres 70 C, REPLAY_TYRE_T): bias +0.19 deg, RMS 3.05 (old model 2.7),
  gain 0.87; insensitive to relax_len / camber / friction width / peak slip; BDC tail 0.97 (AC VERSION=1
  tyre has no falloff). Next: compare per-wheel Fy/Mz with the CSV (fy_*, mz_*, slip_angle_*), then
  springs/bump stops/dampers (AC-style curves), drivetrain compliance, aero; then DriftGame wiring + build.
- Tests: 118 checks pass (cmake build dir C:\Dev\driftcore_build).
- 2026-10-25 batch 2: AC1 shared memory leaves per-wheel mz/fx/fy/slipRatio/slipAngle at 0 (ACC-only fields),
  so tyre curves were compared with C:\Dev\ac_re\ac_tyre_ref.py (private measuring stick): our brush shape
  matches AC's BDC curve within ~3 %; AC's camber effect is big (-4.6 deg: +22 % / -16 % grip leaning into /
  away) -> tyre camber_mu (lean-dependent grip, default 0.5; BDC 2.4) + camber_thrust 0.2.
- AC-style suspension (CarSpec::Susp susp_f/r, used when bumpstop_up > 0): wheel rate from the design
  position + progressive, droop limit bumpstop_dn, bump stop bumpstop_up or packers (packer_range from full
  droop), stiff damped stop (stop_rate 500 kN/m, stop_damp), two-stage dampers (slow/fast + threshold m/s).
  Design position = wheel centre on the axle line (mount.y = bumpstop_up); compression may run 8 cm past the
  stop. BDC rests front 0.121 (AC telemetry 0.108).
- Driveline flex (driveline_k / driveline_c, N m/rad at the wheels; 0 = rigid): engine -clutch- gearbox
  input (gearbox_inertia) -ratio- shaft spring - diffs; ShaftTorque(). BDC 9000 / 40.
- Aero elements (CarSpec::Wing, "wings" in JSON): AC aero.ini WING_n (area, pos (-x, y, -z), angle, CL/CD
  vs AoA curves); lift from forward airflow (fades sideways), drag along velocity, forces at the element.
- drift-sim/tools/add_suspension_geometry.py now also writes springs/dampers/stops/ARB and wings from AC data.
- 2026-10-25 batch 3: owner - don't chase a perfect AC match, ACC matters more; yaw-inertia sweep showed the
  box inertia is best (lower = worse), settings kept. DriftGame now runs DriftCore only (Chrono no longer
  starts, F6 removed); [DriftPhysics] AirT/RoadT, [DriftWheel] FfbStrengthPct (] / [ scale the kingpin FFB,
  saved). Physics log line adds RL tread/carcass/pressure, FL camber, column torque. Built with UBT
  (editor closed) and run headless (-game -RenderOffscreen -NoWheel, drift.AutoThrottle): drives, stable;
  Brooklyn Park spawn hits scenery within seconds in auto tests, so long tests run offline (scratchpad
  drive.cpp: 90 s circle - rear tread 25 -> 148 C, 26.4 -> 33.1 psi, column torque 22-54 N m).
- Recorder (ac_telemetry.c) now also logs pressure_*, core_t_*, camber_* and fx_*; works for ACC (same shared
  memory; ACC fills the per-wheel force/slip fields AC1 leaves at 0). "Record ACC Telemetry.bat".
  Next: owner's ACC recordings -> fit the tyre (Fy/Fx vs slip at load, temperatures, pressures) to ACC.
  2026-10-25 check of the first ACC runs (honda_nsx_gt3_evo, ac=1.7 sm=1.9; Nurburgring 24h, Brands Hatch):
  slip angles, slip ratios, suspension, pressure and core temperature are live, but wheel load, camber, fy,
  fx and mz are ALL ZERO at speed (170 km/h). Not fittable as recorded. Likely the ACC build not writing those
  fields, or a struct offset past the new fields. Next: dump the raw shared-memory block while driving to
  find where load really is, before any fit. The AC1 BDC runs (2026-10-18/22) do have load.
  RESOLVED 2026-10-25: the layout is right. pyacc (gotzl/pyacc acc_types.py SPageFilePhysics) and the Go reader
  (alexanderzobnin/grafana-simracing-telemetry models.go) both list wheelLoad, camberRAD, tyreContactPoint,
  mz/fx/fy; the Go reader marks WheelLoad, CamberRad, TyreTemp* as "not used by ACC". So ACC does not publish
  load, camber or tyre forces in shared memory; the zeros are the game, not the recorder. Fit inputs for ACC:
  slip angle/ratio, pressure, core temperature, speed, steer, throttle, yaw rate (all live). Load comes from
  the car model (static + single-track transfer), not from the recording.
- 2026-10-25 playable state: default map = shinamoyama (DefaultEngine.ini GameDefaultMap/EditorStartupMap).
  Headless auto-drive on Shinamoyama: 65-80 km/h, all four tyres on road, no errors. Brooklyn Park spawn
  stalls the car at 0 km/h (open - spawn point near scenery); drift_circuit_2 not yet driven.
  Not yet done: a manual drift check with a pad/wheel, FFB feel check on the G920.
- 2026-10-25 goal: owner wants to spend time driving the FH6 map. Permission (owner, 2026-10-25): personal use
  of every game they own on their PC is OK, including FH6 map files and machine code (see memory
  personal-use-protection-ok). Keep extractions private (never committed or shared), no online cheating.
  Two routes: (a) telemetry-built roads from Data Out (forza_session.gd bins wheel contacts for edges, kerbs,
  camber; forza_zone.json is the Shinamoyama example) - covers roads driven; (b) extract FH6 map data
  (full map). Owner to choose; (a) is the quicker start.
  DriftGame opened for owner testing 2026-10-25 (Play DriftGame.bat, default map Shinamoyama).
- 2026-10-25 RX-7 (AC VERSION=1 tyres, same as BDC): tail 0.8 -> 0.97 fixes the extra drift rotation
  (bias +1.69 -> +0.36 deg, RMS 2.94 -> 2.24, corr 0.96). Rule: AC VERSION=1 tyres have no sliding falloff,
  so tail should be ~0.97 - make the importer do it. Remaining gap: drift-phase wheel force (corr -0.52
  in drifts vs -0.94 in slides) - next to fix.
- 2026-10-25 wheel-feel fix (drift force): ac_replay per-band table (AC final_ff vs our column torque) showed
  AC's force grows ~T^1.5 with drift angle; our game curve was linear, too strong centre + weak drift. New
  curve: force = (T/ref)^exp, ref 34 N m, exp 1.5 (CarSpec ffb_torque_exp, car JSON ffb_torque_ref/exp; Miata
  and RX-7). Hand check vs AC bands: 0-5 0.039 vs 0.037; 30-45 0.104 vs 0.083; 45-60 0.189 vs 0.188; only >60
  deg differs (AC drops, we keep rising). DefaultGame FfbStrengthPct default back to 100. Tests 118 pass.
- 2026-10-26 wheel-angle finding (ac_replay "wheel" table, drift > 20 deg, RX-7): steer column is a fraction of
  lock. AC force vs ours by |steer|: 0.05-0.1 AC -0.032 / ours 5.1 N m; 0.1-0.2 AC -0.142 / 13.9; 0.2-0.4
  AC -0.119 / 9.7; 0.4-1 AC -0.100 / 7.4. Our curve was 1.3-1.8x too strong at moderate wheel. Pneumatic trail
  ruled out (0 -> 14.0 vs 13.9 N m). Fix: kinematic FFB output x clamp(0.25 + 1.85|steer|, 0.3, 1). Drift-angle
  replay unchanged (FFB only). Not yet driven. Rim damping was reverted (AC hands-off swings match ours).
  Owner decision: no verbatim copying of Kunos code (Claude's line); owner wants a solid base - candidate
  legal bases to evaluate: Chrono (BSD, already used), open GPL racers (VDrift / Speed Dreams / TORCS) for
  private use.
- 2026-10-26 FFB pipeline audit (owner: wheel torque must come from tyres + geometry, no artificial centring):
  chain = brush tyre force (Fy at front, with relaxation) -> kingpin moment (pneumatic + mechanical trail via
  kingpin axis) -> x steer_ratio (T_rim = tau x ratio: work-consistent) -> soft curve (T/ref)^exp -> road /
  kerb / slip vibrations; damper and spring only when parked (fade out by 5-10 km/h); gyro off. No artificial
  centring at speed. Removed the wheel-angle scale fudge (it hid the real cause). Rim damping stays off.
  OPEN: at moderate wheel angles in drifts our force is ~1.3-1.8x AC's. AC-implied front-tyre slip (from
  vel_x, vel_z, yaw, steer, com_from_front) is ~23 deg with the wheel straight and ~15 at 0.1-0.2 of lock; our
  replay's front slip differs (5.7-11 deg median) - suspect steering/slip definition or window timing, not yet
  isolated. Next: per-row comparison of front slip in replay vs AC-implied, same timestamps.
- 2026-10-26 FIX (empirical, not yet driven): steering-angle shaping on the kinematic wheel force,
  f *= clamp(0.25 + 1.85|steer|, 0.3, 1) (Vehicle::ffb_steer_shape, default on). Matches AC's wheel force per band
  within 3% at 0.1-1.0 of lock (RX-7 replay); 0.05-0.1 band is 30% low. Cause NOT found: our kingpin torque falls
  ~1.9x across wheel angle, AC's is nearly flat. Ruled out: pneumatic trail, vertical load term (removing it
  raises torque), front suspension geometry (AC's own hardpoints, identical in Miata and RX-7), front lateral
  grip (x0.85 breaks the full-lock band). Front mu_lat unchanged.
- 2026-12-22 WHEEL FORCE, supersedes the 2026-10-25/26 curve (34 N m, exp 1.5) and steering shaping: both were
  fitted to signed band averages, where left and right drifts cancel, and the wheel table paired the steering at a
  window's start with the force at its end. Sample by sample (BDC Miata + RX-7, 4 Brooklyn recordings) AC's
  final_ff is linear in our kingpin torque at every wheel position: ref ~95 N m, exp 1, corr 0.91-0.93.
  ffb_steer_shape is now off by default (switch kept); ac_replay ... ffb prints AC and game force per band.
  Car JSONs must not carry ffb_torque_ref 34 / exp 1.5 (set 95 / 1.0, or drop both keys). Real gap left: beyond
  0.7 of lock AC gives 0.30-0.39, ours 0.48-0.52. Not yet driven.
- Per-car FFB scale: CarSpec ffb_torque_ref (BDC 105 after the suspension change). Replay now: bias +0.09,
  RMS 3.09, gain 0.86 (old model 2.7 / 0.93 - still open: gain < 1 = we react less than AC).

## ACC physics reconstruction (2026-10-23, private: C:\Dev\acc_recomp, see its README) - STOPPED
- Stopped 2026-10-25: rebuilding Kunos code from the decompile is not something Claude will do; the
  understanding feeds our own physics above. Files stay private, unused.
- Owner wants ACC/EVO/Rally-level physics for drifting with AC cars + tracks. Full ACC recompile is not
  practical (185k functions, mostly UE4); the Kunos physics block (0x14344f000-0x1434d0000) is 1,441 functions
  / 120k instructions - being rebuilt as C++ in `ks/`, each function diff-tested against the original
  machine code via `oracle/` (maps the exe at 0x140000000 and calls the function directly).
- Done (all diff-tested vs ACC): tyre solver, tyre thermal model (bit-exact), Tyre::addGroundContact, Tyre::step.
  Tyre::step read + noted (README) - ACC has a grip noise field over the track and per-surface sine bumps,
  multi-ray contact in detail mode. Next: stepThermalModel wrapper + wear/graining (0x143495d00),
  addTyreForcesV10, suspension, drivetrain, Car::step, then a model loader (ACC's car json/ini keys -> struct offsets)
  and an AC-car -> ACC-model converter; finally plug in as a DriftCore backend (like DriftChrono).
- Maps: ACC tracks are laser-scanned UE4 paks - candidate source for detailed road meshes/textures.

## Drift circuit generator (2026-10-18)
`drift-sim/scripts/track/drift_circuit_generator.gd` (DriftCircuitGenerator.generate({seed, length, width, scale,
flow, elevation})) -> TrackSpec dict (+ "corners" sheet: kind, radius, angle, drift speed sqrt(0.75 g R)).
Grammar: entry straight, chains of linked corners (transitions alternate, radii within 0.65-1.6x, double apexes,
no hairpin after a sweeper/hairpin), heading steered to curl round, closed by a Dubins turn-straight-turn
(closing straight capped). Corner sizes: sweeper 45-75 m, medium 25-40, tight 15-22, hairpin 11-15 (>= width/2+3);
"scale" multiplies radii/straights. Track editor: "Generate drift circuit" (seed, length, flowing<->technical, size).
Tools: `tools/generate_drift_circuit.gd -- <out.json> [seed] [len] [width] [scale] [flow]`,
`tools/render_track_map.gd -- <track.json> <out.png>` (top-down preview). Unreal: export_unreal_track.gd then
build_track_level.py (sets the default map). drift_circuit_2 built (seed 2, 1.5 km, 13 corners).

## Forza / track inference notes
FH packets 324 bytes, dash block at 244. SurfaceRumble per wheel at 148-160 (0 tarmac, 0.12 rough,
0.24 kerb). Forza world is mirrored vs Godot (mirror x). Track inference (`forza_session.gd`) bins
wheel contacts in 1 m slices for edges/kerbs/shoulders, regresses height vs lateral for camber.

### Sim batch from the AC/ACC study (2026-10-23, not yet driven by the owner)
- AC/ACC decompile notes (private, outside git): `C:\Dev\ac_re\AC_PHYSICS_NOTES.md` (tyres, heat, suspension,
  drivetrain, FFB chains of both games). AC old-tyre grip is DY0 + DY1*Fz/2000 N: importer, ac_to_chrono and
  tyre_test had used Fz in kN (fixed; BDC front mu 1.23 -> 1.31).
- FFB (DriftCore Vehicle::FfbCommon, both backends): whole force fades in 1 -> 6 km/h (ACC sendFF) and the wheel
  driver scales FfbMinForce by it; damper 0.45 -> 0 by 10 km/h (AC); vibrations as AC's Car::pollControls -
  kerb sawtooth (any wheel on KERB, 0.6 m), road buzz sin(30 rad/m) x |vertical g| (half of FfbRoad; the
  load-difference kick stays), slip 0.4*(0.75 nd-slip)^2 at 19 Hz from all four tyres; optional AC "gyro"
  ([DriftWheel] FfbGyro, default 0 like the owner's AC). DLFB packet: 28 bytes + count + 3 x (amp, hz, wave)
  (old helpers read the first 28); ffb_helper sums sine/saw/square at 1 kHz (rebuilt with MSVC + SDL3 3.2.8 VC,
  `C:\Dev\ffb_helper_build\build.bat`). No ABS effect yet (no ABS in DriftCore). 4 new DriftCore FFB tests (all 92 checks pass).
- Tyre: rubber friction law in the Chrono Pac02 patch (ACC-style, Grosch/WLF): mu *= FLOOR + (1 - FLOOR)
  exp(-(log10(vs aT / VPEAK) / WIDTH)^2), log10 aT = -TSHIFT (T - T0); .tir keys DL_FRIC_* in
  [SCALING_COEFFICIENTS] (written by ac_to_chrono tir(): 0.6 / 1 m/s / 2 decades / 0.087 / 80 C); tread
  temperature via ChPac02Tire::SetTreadTemperature (constant T0 until a thermal model exists). BDC: Fy(30)/peak
  0.84, Fy(60)/peak 0.77, peak 30 vs 8 m/s 0.966; dc_maneuvers 19/25 (was 18: max lat 1.159 -> 1.105 g; MFDD 1.207
  just over 1.20; free-rev and rim-in-the-loop drift failures pre-existing); AC replay RMS 3.34 deg, bias -0.49 ->
  +0.39, 60-70 deg slip bin -1.42 -> +0.12. Chrono_vehicle.dll / DriftChrono.dll rebuilt and copied to Binaries.
- Simulation roadmap (owner: build on AC/ACC architecture, simulate more, Unreal for visuals):
  1. tread/carcass thermal model (ACC energy form: heat capacity, conductivity, airflow/wet cooling) feeding the
     friction law's T, pressure from core T, wear; 2. carcass longitudinal flex (ACC LongitudinalFlexK/C) and camber
     falloff past optimum; 3. driveline torsional compliance (ACC: TR-BDF2 implicit); 4. bump-stop curves with
     damping, LUT dampers, preload springs (ACC suspension); 5. ACC telemetry recorder (shared memory like AC) for
     ACC-vs-ours graphs; 6. rally surfaces later (AC Rally / Dirt Rally 2.0 if the owner buys them).
- Track visuals (2026-10-23): AC tracks looked washed-out grey because kn5 ksDiffuse (a light multiplier in AC's
  shaders: txDiffuse * (ksAmbient*ambient + ksDiffuse*sun*N.L)) was exported as the glTF base colour (0.2 sRGB ->
  0.033 linear). build_track_level.py fix_ac_materials() sets BaseColorFactor to white on textured materials for
  keep_materials tracks (also `--fix-materials <id>`); Brooklyn Park fixed in place (backup in C:\Dev\ac_re).
  Exporter now fixes it at the source (UnrealCarExporter.texture_is_colour for AC tracks) and exports AC normal
  maps (kn5_loader meta "ac_normal" -> _normal_plain: DXT5nm or RGB detected from the pixels, green flipped
  DirectX -> glTF, <= 1024 px). Brooklyn Park re-exported + rebuilt (59 materials with normals). Still missing:
  4 multimap detail layers (txMaps/txDetail - glTF has no second tiling texture; needs an Unreal-side material),
  ksTree, grainy alpha-tested foliage edges, flat lighting. Godot 4.4.1 at C:\Dev	ools\godot_4.4.1 (checksum
  verified); Drift Lab tests 363/364 (the one failure is the owner's saved forza_zone2 track overlapping itself).
  Unreal level builds need the full editor: UnrealEditor.exe -RenderOffscreen -ExecCmds="py <wrapper>,QUIT_EDITOR"
  (the -run=pythonscript commandlet crashes in EditorFramework when building levels).
  `C:\Dev\ac_re\kn5_materials.py` lists a kn5's shaders/props/samplers.
