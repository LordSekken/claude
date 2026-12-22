# Drift game — working instructions

Swap this in when working on the drift game. It's the durable context and rules;
the long dated changelog lives in `CLAUDE.md` / the memory files, read those only when
you need history.

## What this is
The owner's own realistic driving sim (drift first, then rally + GT track racing), aiming to
feel as good as or better than Assetto Corsa / ACC. Personal project, for fun — **not a product**.
Record real/Forza tracks, drive them in AC *and* in the owner's own Unreal game, and load
AC cars/tracks into it. One physics mode going forward: DriftCore (our own ACC-level physics,
no Kunos code).

- Work branch: `claude/drift-simulator-map-gen-k0sgp9`. **Push only there. No PRs unless asked.**
- The rest of the repo root (`src/`, `index.html`, vite files) is an unrelated web app — ignore it.

## Working style the owner wants
- Batch changes. Only hand over a new build when a meaningful, **tested** batch is ready.
- The owner is new to GitHub/Unreal — give exact, current, click-by-click steps.
- Search the web/GitHub for existing repos & workflows before building anything new.
- I may close/relaunch Unreal myself for builds (compiling needs the editor closed — Live Coding
  blocks UBT). Never hand the owner raw terminal commands to run.
- Don't open the game for the owner to drive until the whole batch is built and tested.
- Build on the AC/ACC architecture and published/measured physics; AC telemetry is a **cross-check,
  not the target**. Validate with standard manoeuvres (skidpad, step steer, sine sweep, braking,
  power oversteer), not by matching one log.

## Hard rules (don't break these)
- **Never commit Kunos/mod content or decompiled/reconstructed Kunos code.** Keep it in
  `C:\Dev\ac_re` and `C:\Dev\acc_recomp` (gitignored). Never redistribute it.
- **No verbatim copying of Kunos code** into our physics — reconstruct in our own words.
- Personal-use only: unpacking the owner's own game installs (AC/ACC/Forza) for personal use is OK;
  extracted assets stay private (never committed or shared), friends-only at most, no online cheating.
- **Ask before creating files in the owner's Google Drive.**
- Chrono/ACC-recomp routes are **stopped** — DriftCore is the one physics mode. Don't revive them
  unless the owner asks.

## Layout
- `drift-sim/` — **Drift Lab** (Godot 4.4.1, GDScript): garage/car builder, track editor, Forza Data
  Out recorder, AC export, Unreal export. Godot at `C:\Dev\tools\godot_4.4.1`.
  Tests: `godot --headless --path drift-sim -s tests/run_tests.gd`
- `unreal/DriftCore/` — engine-independent C++17 physics (own rigid body @480 Hz, raycast suspension,
  brush/combined-slip tyres w/ thermal + wear, suspension kinematics from AC hardpoints, driveline
  flex, aero, FFB = kingpin moment from tyre forces). Frame: right-handed, +X right, +Y up, -Z fwd, m.
  Build/test: `cmake -S unreal/DriftCore -B build && cmake --build build && ctest --test-dir build`
  (build dir used: `C:\Dev\driftcore_build`).
- `unreal/DriftGame/` — **UE 5.5 project** (owner has UE 5.5.4 + VS 2022). The git checkout at
  `C:\Dev\claude\unreal\DriftGame` is the live one (`C:\Dev\claude-claude-*` folders are old copies).
  `ADriftCarPawn` runs DriftCore; cars in `Content/DriftData/Cars/*.json`.
- CI: `.github/workflows/drift-lab.yml`, `.github/workflows/drift-core.yml`.

## Key commands & paths
- DriftCore manoeuvre/replay tools: `unreal/DriftCore/tools/` (`ac_replay`, built with DriftCore).
- AC car -> Unreal: `tools/export_unreal_car.gd -- <ac car dir> <unreal project>` then `Scripts/build_car.py`.
- AC/Forza track -> Unreal: Drift Lab "Export for Unreal...", then `Scripts/build_track_level.py`.
- Add suspension geometry/springs/dampers/aero from AC data:
  `drift-sim/tools/add_suspension_geometry.py <ac data dir> <car.json>`.
- Car from published specs: `drift-sim/tools/spec_to_chrono.py`.
- Telemetry compare: record AC/ACC via the `.bat` files, then `drift-sim/tools/compare_telemetry.py`.
- Headless UE test: `UnrealEditor.exe <uproject> -RenderOffscreen -ExecCmds="py <script>"`; cvars
  `drift.AutoThrottle/AutoSteer/NoWheel/PhysicsLog` (set `NoWheel` before Play so tests never grab the
  owner's G920). Add `-RenderOffscreen` always (DXGI 887A002B when the display is off).
- Default map: shinamoyama. Test map the owner likes: Brooklyn Park (spawn needs fixing).

## Hardware / FFB
- Wheel: Logitech G920 (Xbox). FFB runs through `ffb_helper.exe` (built locally, not in git) at 1 kHz;
  the game starts/stops it. FFB = kingpin torque from tyre forces -> soft curve -> road/kerb/slip vibes;
  no artificial centring at speed. Mapping in `Config/DefaultGame.ini [DriftWheel]`.

## Where things stand (keep this short — details in CLAUDE.md)
- DriftCore is the live physics; game builds & runs headless, drives on Shinamoyama.
- Open physics items: drift-phase wheel force vs AC, FFB gain <1 vs AC, camber/relaxation tuning,
  Brooklyn Park spawn.
- Not yet wired: engine sound (engine-sim), `DriftAudio.*`.
- Next per owner: owner test-drive + feel check on the G920; road realism; FH6 map (telemetry roads
  first, then full extract — owner to choose).

Full history, decisions and dated findings: `CLAUDE.md` and `~/.claude/.../memory/`.
