# Engine model and car sound (DriftCore)

The engine sound now comes from a simulated engine in DriftCore, not from samples.

## Research (open projects, links and licence)

| Project | Link | Licence | Fit |
| --- | --- | --- | --- |
| AngeTheGreat/engine-sim | https://github.com/AngeTheGreat/engine-sim | MIT | Real-time crank/cylinder/exhaust simulation driving audio; public source frozen (~v0.1.14a). Existing wrapper in `unreal/DriftEngineSound` measured ~40% of a core per engine, too heavy for this synth. |
| nicholas477/EngineSimulatorPlugin | https://github.com/nicholas477/EngineSimulatorPlugin | MIT | Unreal Engine 5.1+ wrapper around engine-sim. |
| NEXSTEAD-GAMES/engine-sim-unity | https://github.com/NEXSTEAD-GAMES/engine-sim-unity | MIT | Unity port of engine-sim with turbo. |
| rawcommit-dev/engine-sound-synth | https://github.com/rawcommit-dev/engine-sound-synth | MIT | Procedural synth from firing-order pulses + exhaust, turbo and limiter. |
| YigitSalihEmecen/Engine_Sim | https://github.com/YigitSalihEmecen/Engine_Sim | MIT | 720 deg pressure cycle, waveguide exhaust, turbo. |
| DasEtwas/enginesound | https://github.com/DasEtwas/enginesound | MIT | Procedural engine sound synthesis reference. |
| VinZu17/Engine-Sound-Simulator | https://github.com/VinZu17/Engine-Sound-Simulator | MIT | Procedural engine sound synthesis reference. |
| zolaski333/EngineLab | https://github.com/zolaski333/EngineLab | MIT | Engine simulation reference. |
| carlesonielfa/open-engine-sim | https://github.com/carlesonielfa/open-engine-sim | MIT | Engine simulation reference. |

No third-party code was copied. The pick is a small analytical model in DriftCore, inspired by
the engine-sim cylinder/exhaust pulse chain and by the MIT procedural synths that drive additive
harmonics from firing pulses. It runs in well under 1% of a core and needs no samples.

## What was built

### `drift::EngineModel` (`include/drift/EngineModel.h`, `src/EngineModel.cpp`)

- `EngineSpec`: cylinders (1..12), firing order (default 1-3-4-2 for 4-cyl; validated or
  replaced with even firing), displacement, idle/limiter rpm, turbo, runner delay, compression.
- Per cylinder: piston volume from the crank angle, compression/combustion/exhaust/intake
  strokes, smooth burn whose duration shrinks with rpm, the limiter fuel cut, and small
  cylinder-to-cylinder flow gains (half-order lope).
- Exhaust: one blowdown/exhaust pulse per cylinder per 720 deg cycle, summed into the collector
  after the primary runner acoustic delay, in firing order.
- Outputs (`EngineOutput`): crank angle/cycle phase, firing frequency (`cylinders/2 * rpm/60`),
  instantaneous crank torque waveform and cycle-mean torque, per-cylinder exhaust pulse and
  chamber pressure, collector pressure, intake pulsation, active firing slot/cylinder, and the
  main harmonic orders (`harmonics_cos/sin/amp`, order k = k * rpm / 120 Hz; k = cylinders is
  the firing order).
- Cheap: only sin/cos, sqrt and divisions at audio rate; harmonics are a 64-point rotating DFT
  refreshed at control rate.

### `drift::AudioRenderer` (`include/drift/AudioSynth.h`, `src/AudioSynth.cpp`)

- Engine tone is built from the model's collector pulses (per-cylinder exhaust pulses in firing
  order) plus an additive layer from the model's harmonic orders (cosine/sine recurrence, one
  sincos per sample).
- Exhaust path: DC block, muffler/tailpipe resonances (140 Hz / 480 Hz configurable), 24 dB
  low-pass that opens with rpm and throttle (load-dependent brightness), rasp noise riding on
  the pulses.
- Intake roar follows throttle and the model's induction strokes; turbo whistle from boost
  (compressor speed ~ sqrt(pressure rise)), blow-off on lift, overrun/limiter crackle on firing
  slots, limiter fuel cut through the model, gear whine.
- Tyres and road/wind: per-wheel scrub/squeal/off-road rumble and rolling noise (as before).
- No samples. `AudioRenderer::Render` is pure C++ and tested offline; Unreal's
  `UDriftEngineSynth` (`DriftAudio.h/.cpp`) converts `FDriftAudioParams` to `AudioParams` and
  calls it in `OnGenerateAudio`.

### Wired to the car

- `FDriftAudioParams::FromVehicle` reads rpm, throttle, load (torque / full-throttle torque),
  gear, limiter, boost, speed, wheel slip angles/ratios/loads/surface/pan, plus the car spec's
  cylinder count and turbo flag (`CarSpec` now parses `"cylinders"`).
- `DriftCarPawn.cpp/.h` engine-sound wiring (component creation, `StartSound`, per-frame
  `SetParams`, remote cars with `FromRemote`) is kept and committed with this work.

## AC car import: engine data from the car's own files

When an AC car is imported (`AcCarImporter.import_folder`, used by `export_unreal_car.gd`, and
`add_suspension_geometry.py`), its engine data goes into the car spec and the engine model:

- `engine.ini [ENGINE_DATA]`: `LIMITER` (redline; 0 falls back to `[DAMAGE] RPM_THRESHOLD` or
  7500), `MINIMUM` (idle), `LIMITER_HZ`, `INERTIA`; `[TURBO_n]` `MAX_BOOST` / `WASTEGATE` set
  the turbo flag and boost (stock = target = min(MAX_BOOST, WASTEGATE)).
- Optional geometry keys, which stock AC files do not carry but some mods add (read from any
  section): `CYLINDERS` (or `NUM_CYLINDERS` / `CYLINDER_COUNT`), `FIRING_ORDER` ("1-5-3-6-2-4",
  "18436572", "1 8 4 3 6 5 7 2"), `DISPLACEMENT_L` / `DISPLACEMENT_CC` / `DISPLACEMENT`, and
  `BORE` / `BORE_MM` + `STROKE` / `STROKE_MM` (displacement = pi/4 x bore^2 x stroke x cylinders).
- Missing geometry: cylinders come from the car/engine name when it says V8, V6, I6, 2JZ, LS3,
  rotary, etc., else 4; the firing order is the common order for that cylinder count (4: 1-3-4-2,
  6: 1-5-3-6-2-4, 8: 1-8-4-3-6-5-7-2, ...); displacement defaults to 2.0 L, as before.
- `CarSpec` carries `cylinders`, `firing_order`, `displacement_l`, `idle_rpm`, `limiter_rpm`,
  `turbo` and `boost_stock` / `boost_target`. `FDriftAudioParams::FromVehicle` passes them to
  `drift::AudioRenderer`, which configures `EngineModel` (firing order, displacement, idle,
  limiter, turbo) from the car.
- Encrypted cars (`data.acd` only, no loose `data/engine.ini`): `AcCarImporter` and
  `UnrealCarExporter.export_car` skip the car and return a note to unpack the data first;
  `add_suspension_geometry.py` prints SKIP and leaves the JSON untouched.

## Tests and cost

- `drift_tests`: 291 checks, 0 failed. Engine model checks: firing order 1-3-4-2 (0,2,3,1),
  250 Hz firing at 7500 rpm (100 Hz at 3000), pulses and crank torque rise with load/boost and
  collapse on fuel cut, torque ripple, firing-order harmonic (order 4) dominates.
- Audio buffer checks (48 kHz stereo, offline): finite output, sane idle RMS/peak, limiter and
  overrun finite, model follows cylinder count (8-cyl), tone follows firing frequency
  (100 Hz stronger at 3000 rpm, 200 Hz stronger at 6000 rpm).
- CPU cost: 37.3 ms to render 4 s of 48 kHz stereo at 5000 rpm WOT with slipping tyres =
  **0.93% of one core** (about 107x real time), measured in `drift_tests`.
- Unreal: `DriftGameEditor Win64 Development` builds (exit 0, 16.3 s); headless run on
  Brooklyn Park for 15 s with audio device initialised (XAudio2) logs
  `LogDriftAudio: EngineSound: procedural engine/tyre audio at 48000 Hz (engine model:
  cylinders/firing order/pulses/harmonics)`, drives 0 -> ~110 km/h and exits cleanly with no
  errors.
