# Road surface and feel: DiRT Rally 2.0 (Ego) and DriftCore

Reference doc for DriftCore's road surface model. Companion to `docs/ffb-ac-acc-dr2.md`,
which covers the force-feedback side. All DR2 facts come from static analysis of
`D:/Games/DiRT Rally 2.0/dirtrally2.exe` (24,668,160 bytes, image base `0x140000000`, no PDB)
in Ghidra, and from DR2's own `surface_materials.xml` read out of the `game_1` NEFS archive
with private tools. The raw game data and the decompiled code stay private and are not in the
repo; no DR2 code is copied. "Proven" means seen in decompiled code or in the game's data file.
"Not traced" means inferred or not confirmed.

## 1. Surface representation

DR2 stores road surfaces as named materials in `surface_materials.xml` (in the `game_1`
archive). The loader chain is:

- `FUN_1409c37f0` loads the file, then `FUN_140db02d0` builds the material table.
- Per `MATERIAL` element, `FUN_140df8240` fills the MATERIAL struct.
- Per `MECHANICS`, `AUDIO`, `PARTICLE`, `SCRATCH`, `MUD2` element, `FUN_140da3430` fills the
  mechanics struct (`0x34` bytes) and registers it with listeners through `FUN_140db6e50`
  (registered in `FUN_140525c20`), so physics, audio and effects each get a copy per material.
- Table lookup: `FUN_140df5f40` / `FUN_140df5f90`. Material names hash as
  `*4CC * -0x3f188e97` (4CC = the four ASCII bytes).
- A material with `base_name` inherits the missing attributes from that parent. `remap_name`
  points to the wet / alternate variant. Names ending in `+` (checked as `name[3] == '+'` in the
  loader) are remap variants and `!` variants are handled by the same path.
- The extracted file has 316 `MATERIAL` records under `MATERIALS_V2`. Four are roots with no
  parent (`DEPR`, `DEVL`, `PBSE`, `PHYS`); the rest inherit through `base_name`.

MATERIAL struct (about `0x44` bytes), offsets proven in `FUN_140df8240`:

| Offset | Field | Default |
|---|---|---|
| +0x00 | name hash | |
| +0x04 | remap hash | |
| +0x08 | restitution | |
| +0x0c | friction | 0.4 |
| +0x10 | unnamed attribute (`DAT_141402400`) | 0.1 |
| +0x14 | correctionVel | 1.0 |
| +0x18 | minBounceVel | |
| +0x1c / +0x20 | minSoftK / minSoftS | |
| +0x24 / +0x28 | maxSoftK / maxSoftS | |
| +0x2c | speedForMaxSoftness | |
| +0x30 | dynamicFrictionMax | |
| +0x34 | 1 / dynamicFrictionSpeed (stored reciprocal, 0 if speed <= 0.01) | |
| +0x38 | RGBA packed | |
| +0x3c | bool ellipsoid / `+` variant | |
| +0x3d | lightweightObject | |
| +0x40 | unused | |

MECHANICS struct (`0x34` bytes), offsets proven in `FUN_140da3430`:

| Offset | Field | Default / note |
|---|---|---|
| +0x00 | bumpswavelength | 0.001, clamped >= 0.001 |
| +0x04 | bumpsmagnitude | 0 |
| +0x08 | bumpswavelength_degraded_scale | 1.0 |
| +0x0c | bumpsmagnitude_degraded_scale | 1.0 |
| +0x10 | depth | 0 |
| +0x14 | depth_degraded_scale | 1.0 |
| +0x18 / +0x1c / +0x20 | wear-related (XML has `wear`; parser offset not located) | |
| +0x24 | tyre_code (4CC) | |
| +0x28 | slowdown | |
| +0x2c | minimumSpeedForSlowdown | |
| +0x30 | speedForMaximumSlowdown | |

Each road contact carries a **surface type byte**. `FUN_14073be80` (contact / ground query)
reads the surface-type data from `FUN_14057d550(phys+0x2bd0) + 8`: per-wheel bytes at
`+0x118[4]`, plus floats at `+0x3c`, `+0x40`, `+0x48`, `+0x4c`. Behaviour of the type byte in
code (values proven, name mapping not proven):

- type `0x01`: flag tested in the per-wheel force step `FUN_140737930`.
- type `0x02`: special path: in the friction solver one input is multiplied by `wheel+0x34c`,
  and `FUN_140730300` returns `0.5` instead of `1.0` for a suspension force factor.
- type `0x03`: excluded from part of the wheel update in `FUN_1407501a0` and `FUN_14073f220`.

## 2. Tyre-road contact and force pipeline

Call chain (all proven by decompilation):

- Car physics step `FUN_14074b8f0`, called from `FUN_140731ca0` -> `FUN_140dbc430` <-
  `FUN_140da0d50`.
- Per-wheel step `FUN_140730ac0`; wheel struct stride `0x84` at `car+0x290`.
- Wheel ground raycast through the world interface at `phys+0x1198` (vtable `+0x18`, `+0x20`,
  `FUN_140749190`). The ray hits the track physics mesh; the surface material of the triangle
  supplies the type byte and mechanics struct above.
- Suspension / springs `FUN_140736cc0` (uses `FUN_140760a10`, `0xab0`, `0xb50`, `0xb80`).
- Tyre / contact update `FUN_14073f220`; substep count from `FUN_14073e570` and the global
  `_DAT_1415a9ce4`.
- Per-wheel tyre forces `FUN_140737930` for four wheels (wheel state at `phys+0x1480 + n*0x420`),
  calls the friction solver below; after-forces `FUN_140738cc0`; integration `FUN_140748670`
  and `FUN_14074b340`.
- Other physics globals near the FFB block: `_DAT_1415a9ce4` (substep), `_DAT_1415a9cfc`,
  `_DAT_1415a9d00`, `DAT_1415a9d04`.

### Friction solver `FUN_140760bd0`

Inputs: a float block `param_1` taken from wheel fields `+0x324..+0x358`, `+0x2d0`, `+0x27c`,
`+0x2e4`, `+0x2f4`, `+0x2f8`, `+0x350`; a state block `param_3`; surface type 2 multiplies one
input by `wheel+0x34c`. Outputs: `param_2[0] = Fx`, `param_2[1] = Fy`, `param_2[2] = grip usage`
(0..1).

- Speed term: `*(param_3 + 0x28) * 2.2369363` (m/s -> mph). A ramp runs between `param_1[4]`
  and `param_1[5]` (or `param_1[6]`, `param_1[7]` for negative speed) to the multiplier
  `param_1[8]`.
- Combined slip `m = sqrt(a^2 + b^2)`.
- Curve: `slip^2 * param_1[0] / (param_1[3] / 2.2369363)^2`, capped at `param_1[0]`, times
  `pow(clamp(slip_ratio), param_1[9])`, times `param_3[0x30] * load`, divided by
  `param_3[0x10]`, then split into the two components by `component / m`.
- The exact field mapping of `param_1` / `param_3` to MATERIAL / MECHANICS fields is **not
  fully traced**. What is proven: the surface material supplies friction, a dynamic friction
  maximum and a dynamic friction speed, and a load- and slip-shaped combined-slip force (the
  same structure DriftCore already uses).

## 3. Surface parameter table (DR2 data, measured)

Values read from DR2's own `surface_materials.xml` (resolved through `base_name`; all 316
materials parsed). Materials without a listed field inherit it from their parent.

| DR2 group / material | friction (static) | dynamicFrictionMax | dynamicFrictionSpeed | bumpswavelength (m) | bumpsmagnitude (m) | degraded scale (mag / wave) | depth (m) / degraded | tyre_code | slowdown min -> max |
|---|---|---|---|---|---|---|---|---|---|
| Tarmac `TRM_` | 0.7 | 0.3 | 30 | 0.5 | 0 | none | 0 | `TRMD` | |
| Tarmac wet `TRW_` | 0.7 | 0.3 | 30 | 0.5 | 0 | none | 0 | `TRMW` | |
| Gravel `GLD_`, `GVH_`, `GMD_`, `GVW_` | 0.55 | 1.45 | 30 | 0.2 | 0 | 2.0 / 0.9 | 0 / 0.95 | `GVLD` | |
| Gravel wet `GLW_`, `GMW_`, `GHW_` | 0.55 | 1.45 | 30 | 0.2 | 0 | 2.0 / 0.9 | 0 / 0.95 | `GVLW` | |
| Dirt `DRT+` (child of `GLD_`) | 0.55 | 1.45 | 30 | 0.2 | 0.016 | 2.0 / 0.9 | 0.01 / 0.95 | `GVLD` | |
| Sand `SND+` (child of `GLD_`) | 0.25 | 1.45 | 30 | 0.2 | 0.04 | 2.0 / 0.9 | 0.03 / 0.95 | `GVLD` | |
| Mudbank `MDB+` (child of `GLD_`) | 0.55 | 1.45 | 30 | 0.2 | 0.02 | 2.0 / 0.9 | 0 / 0.95 | `GVLD` | |
| Grass `GSD_`, `GSW_` | 0.55 | 1.15 | 30 | 0.35 | 0 | none | 0 | `GRSD` / `GRSW` | |
| Ice `ICE_` | 0.55 | 0.35 | 30 | 0.1 | 0 | none | 0 | `ICET` | |
| Snow light `SWL_` | 0.55 | 1.45 | 30 | 0.2 | 0 | none | 0 | `SNWL` | |
| Snow `SNOW` | 0.2 | none | | 0 | 0 | none | 0 | | 20 -> 40 |
| Concrete `CONC` | 0.7 | none | | 0.1 | 0.01 | none | 0 | | 20 -> 40 |
| Tarmac children `DEFA`, `HOLE`, `MKNG` | 0.7 | 0.3 | 30 | 0.5 | 0 | none | 0 | `TRMD` | 20 -> 40 |
| Loose debris `DUD_` | 0.7 | 0.3 | 30 | 0.01 | 0.3 | none | 0 | `TRMD` | 20 -> 40 |
| Vegetation `VEGL/M/S` | 0.5 | 1.5 | | 0 | 0 | none | 0 | | |
| Metal `MET*` / wood `WOD*` / plastic `PLA*` | 0.25 / 0.2 / 0.4 | 0.45 / 0.5 / none | 30 | | | | | `TRMD` | 20 -> 40 |
| Rubber objects `RUBB`, `RUBW`, `TYRW` | 1.0 | none | | | | | | `TRMD` | 20 -> 40 |
| Car body / wing `CAR_`, `BODY`, `CARW` | 0.25 | 0.45 | 30 | | | | | `TRMD` | 20 -> 40 |

Notes on the values:

- `dynamicFrictionSpeed = 30` on every material that has it. Hard surfaces have
  `dynamicFrictionMax` below `friction` (tarmac 0.7 -> 0.3, ice 0.55 -> 0.35): sliding grip
  falls. Loose surfaces have it well above `friction` (gravel 0.55 -> 1.45, grass 0.55 -> 1.15):
  sliding grip rises. This is the same static-to-dynamic curve DriftCore already implements.
- `bumpsmagnitude` is only set on the rough materials (dirt 0.016 m, mudbank 0.02 m, sand
  0.04 m, concrete 0.01 m, debris 0.3 m); smooth materials leave it at 0. `bumpswavelength` is
  set on the physics base materials (tarmac 0.5, gravel 0.2, grass 0.35, ice 0.1).
- Softness fields (`minSoftK/S`, `maxSoftK/S`, `speedForMaxSoftness`) appear on only three
  records: the vegetation materials (`minSoftK 1000`, `minSoftS 10`, `maxSoftK 1000`,
  `maxSoftS 5000`, `speedForMaxSoftness 50`). No road material uses them.
- `tyre_code` has 8 values only: `TRMD`/`TRMW` (tarmac dry/wet), `GVLD`/`GVLW` (loose
  dry/wet), `GRSD`/`GRSW` (grass), `ICET` (ice), `SNWL` (snow). Surface -> tyre choice is a
  table lookup by code, not by per-material friction.
- Slowdown: 101 records set `minimumSpeedForSlowdown = 20` and `speedForMaximumSlowdown = 40`;
  11 records set `0 -> 0` (no slowdown). The `slowdown` magnitude is parsed into MECHANICS
  `+0x28` (string `SURFACE_SLOWDOWN` at `0x141400d48`); it is not a separate XML attribute in
  the extracted file.
- Audio and effects channel per material: `AUDIO name` and `name_degraded` (for example
  `DIRT` -> `DIRT_DEG`, `GRAV_LIGH` -> `GRAV_DEG`, `GRAV_MEDM_WET` -> `GRAV_WET_DEG`),
  `PARTICLE name` with `persistance`, `persistance_linear`, `soloCollisionEffect`, and
  `MUD2 name` (`TARMAC`, `DIRT`, `MUD`) for the dirt layer that builds up on the car/tyres.
  `SCRATCH type` is 0 on 158 materials, 1 on `RUBB`, 2 on `WALL`, `BBND`, `CPO+`, `DEFA`,
  `CARD`, `COUT`, `DTYR`, `GRSH`, `ROCK` (scratch / tyre-mark decal layer).

Key strings near the material parser: `bumpsmagnitude 0x141400cc0`, `bumpswavelength
0x141400cd0`, `bumpsmagnitude_degraded_scale 0x141400ce0`, `dynamicFrictionMax 0x141402470`,
`dynamicFrictionSpeed 0x141402488`, `minimumSpeedForSlowdown 0x141400c70`,
`speedForMaximumSlowdown 0x141400c88`, `tyre_code 0x141400d38`, `minSoftK 0x141402418`,
`speedForMaxSoftness 0x141402458`, `SURFACE_SLOWDOWN 0x141400d48`, `surface_materials.xml
0x141399210` (other reference `0x1410d4bf2`).

## 4. Bumps and rough surfaces

- Each material carries its own bump magnitude and wavelength (table above). The physics loader
  puts them in the MECHANICS struct (`+0x00`, `+0x04`) and copies them to registered
  listeners. The wheel contacts the track physics mesh through the raycast; the exact line
  where a wheel turns `bumpsmagnitude` / `bumpswavelength` into a contact force or
  suspension displacement was **not traced**.
- Degraded surface: the fields `bumpswavelength_degraded_scale`,
  `bumpsmagnitude_degraded_scale` and `depth_degraded_scale` exist per material. For the entire
  gravel family (`GLD_`, and every dirt/sand/mud material that inherits it) they are 2.0
  (amplitude doubles), 0.9 (wavelength shortens) and 0.95 (depth). The track file
  `surface_deg.xml` and the profile/race fields `surface_degradation_level` and
  `surface_degradation_enabled` exist (`FUN_1404e9030`, `FUN_1404e6d90` are save/telemetry
  serializers, not physics). The code that blends fresh -> degraded values was **not traced**.
- Other surface-related strings found: `surfaceMoisture` `0x1412a2dd0`,
  `surfaceWaterAmount` `0x1412a2de0` (in `FUN_1406bec30`), `surfaceSwitch`, `surfaceWeight`,
  `surfaceScalar`, `surfaceStoneDuration` around `0x1413b1960` (in `FUN_140b070b0`, effect /
  audio side), `bump_likelihood 0x1413a3db8`.
- Slowdown: minimum and maximum speed fields exist per material (20 and 40), with the magnitude
  in MECHANICS `+0x28`. The consumer was **not traced**.

## 5. Rubber and marbles

DR2 has **no marbles and no rubbered racing line** in its road model:

- The strings "marble" and "rubber" do not occur in `dirtrally2.exe` (string dump of the whole
  executable).
- No surface material has a rubber or marble attribute. `RUBB`/`RUBW`/`TYRW` are rubber
  objects (tyre walls, barriers), with friction 1.0. Tyre marks are the `SCRATCH` layer
  (types 1 and 2 above), and loose material effects are `PARTICLE` plus the per-material `MUD2`
  dirt layer.
- `wear` is an XML attribute of `MECHANICS` and `tyre_compounds.tmep` exists in the game
  archive (6144 bytes, high entropy / encrypted, not decoded). Tyre wear is a compound state,
  not a road-surface grip field.

DriftCore's rubber film + loose marbles field is therefore an addition beyond DR2. It is
already implemented and tested (section 8).

## 6. Curve-effect feedback channels

From the FFB analysis (details and addresses in `docs/ffb-ac-acc-dr2.md`). DR2 does not send
a physical kingpin torque. Each effect class builds a 15-sample curve over steering position
into a slot of 45 floats (15 force, 15 weight, 15 gain, `0xb4` bytes); effects are combined by
an add-combinator (`FUN_140790900`) and a blend-combinator (`FUN_140791050`) and sent as
DirectInput effects.

| Effect | Update function | How it is computed |
|---|---|---|
| Base friction | `FUN_14078ad90` | `0.5 * (wheel friction + tyre friction) * scale`, ramped over 15 points, clamped +-1, times global gain `DAT_1415a9ca8` |
| Suspension | `FUN_14078e160` | Moving-band step curves over steering position, speed gate 1 -> 5 mph, weight ramp 2 -> 30 m/s, global gains `0x1415a9cac` / `0x1415a9ca8` |
| Self-aligning torque | `FUN_14078f150` | Front friction/load torque estimate, steering bell curve `2/(e^-x + e^x)`, speed factor, gain `0x1415a9ca0`, soft clip `FUN_14078f620` (linear to 0.9, then `0.9 + 0.1*(1 - e^(-10*(x-0.9)))`) |
| Skid | `FUN_14078d3a0` | Copies the stored curve from `FUN_14078d890` (`DAT_1415a9e80`); derived from tyre slip/friction channels |
| Center wheel | `FUN_14078bb40` | Steering band clamp times channel band clamp times scale, gain `0x1415a9cc0` |
| Collision, cattle grid, trigger, rev, lateral, soft lock, burst warning | constructors `0x14078bea0`, `0x14078fd40`, `0x14078e690`, `0x14078c560`, `0x14078cb50`, `0x14078d8b0` | Synthetic curves per event |
| Rumble | `FUN_140b5e4e0` | Reads `maxRumbleDelay`, `minRumbleDelay`, `speedForMaxRumble`, `roughnessForMaxRumble`, `roughnessForMinRumble`, `minRumbleMagnitude`, `maxRumbleSteeringValue`, `maxRumbleBodyValue` |

How surface data reaches these channels: the setup channels `ffb_force`, `ffb_friction`,
`ffb_surface`, `ffb_cabin` are read by `FUN_14051f180` into nine global gains
`DAT_1415a9ca0..0x1415a9cc0` (clamped 0..1.5), and per-wheel keys (`wheel.friction`,
`tyre.friction`, `tyre.slip`, ...) are registered in `FUN_140038010`. DR2 has no per-material
FFB constants: the surface reaches FFB through the tyre friction/slip channels and the
`ffb_surface` gain. There is no separate kerb or marble FFB channel found in code.

## 7. Surface type and parameter mapping

| DR2 surface | DriftCore `Surface` | DR2 friction -> dynamicFrictionMax | DriftCore static -> dynamic (unchanged) |
|---|---|---|---|
| `TRM_`, `TRW_` tarmac | `Asphalt` | 0.7 -> 0.3 | 1.00 -> 1.00 (tyre law supplies slide falloff) |
| `GSD_` grass | `Grass` | 0.55 -> 1.15 | 0.58 -> 0.66 |
| `GLD_` gravel | `Gravel` | 0.55 -> 1.45 | 0.55 -> 0.90 |
| `DRT+` dirt | `Dirt` | 0.55 -> 1.45 | 0.72 -> 0.90 |
| `SND+` sand | `Sand` | 0.25 -> 1.45 | 0.50 -> 0.85 |
| `SWL_` / `SNOW` snow | `Snow` | 0.55 -> 1.45 / 0.2 | 0.50 -> 0.40 |
| `ICE_` ice | `Ice` | 0.55 -> 0.35 | 0.18 -> 0.12 |
| `CONC` concrete | `Concrete` | 0.7 (no dynamic value set) | 0.95 -> 0.95 |
| `MDB+` / mud / `MUD*` | `Mud` | 0.55 -> 1.45 | 0.40 -> 0.60 |
| `ROCK` (object material, not a road base) | `Rock` | not used as a road surface | 0.90 -> 0.80 |
| paint / lines | `Paint` | no separate DR2 material | 0.35 -> 0.28 |
| `PAV*` paving | `Paving` | concrete-like | 1.00 -> 1.00 (coarse texture) |

DR2's absolute friction values were not copied into DriftCore: Oct's drift numbers must stay.
The table records the relation (hard surfaces fall when sliding, loose surfaces rise) that
DriftCore already matches, plus the bump and degradation parameters.

## 8. What Oct can borrow, and what changed in DriftCore

Already in DriftCore before this job (same shape as DR2, own numbers):

- Per-surface static -> dynamic grip curve reached at a contact-patch slip speed
  (`Surface.cpp`, `SurfaceContactGrip`).
- Footprint 5 x 3 sampling that blends surfaces across paint, kerbs and dirt
  (`ContactFromFootprint`, `NormalizeSurfaceContact`), so an edge affects one side of the tyre
  first.
- Roughness amplitude and wavelength per surface with a deterministic height field
  (`SurfaceHeightOffset`), seam grooves, kerb raise.
- Surface drag as a separate contact input applied along the tyre forward axis.
- Rubber film (racing line) and loose marbles field with grip effect, deposition and sweep
  (`AddRubber`, `AddMarbles`, `SweepMarbles`). This has no DR2 counterpart (DR2 has none).

Added in this job, from the DR2 surface material data:

- **Surface degradation** of the bump texture, matching DR2's degraded scales. `SurfaceModel`
  has a `degradation` level 0..1 (0 = fresh, the default). At level 1 the bump amplitude and
  wavelength of dirt, gravel, sand and dust scale to the DR2 gravel-family values: amplitude
  x2.0 (`bumpsmagnitude_degraded_scale = 2`) and wavelength x0.9
  (`bumpswavelength_degraded_scale = 0.9`). Intermediate levels interpolate linearly. Grip and
  drag are not changed, so drift numbers are identical at every degradation level. Hard
  surfaces have scale 1.0 and never change. New tuning keys in `[DriftSurface]`:
  `Degradation`, `<Surf>DegradedAmp`, `<Surf>DegradedWave`.

Deliberately not borrowed:

- DR2's absolute friction values (would change Oct's drift numbers) and its `tyre_code` table.
- The slowdown speed ramp: DR2's `minimumSpeedForSlowdown` / `speedForMaximumSlowdown` fields
  and the ramp consumer are stored, but the `slowdown` magnitude is not in the extracted XML
  and the consumer was not traced, so there is no proven number to apply.
- The softness fields: they are only used by vegetation, not by any road material.
- The surface-type byte branches (types 1/2/3): the values are proven, the material-to-type
  mapping and meaning are not.
- Rubber walls / `SCRATCH` decal layer / `MUD2` dirt layer: those are body and effect layers,
  not tyre-road contact.

## 9. Open points

1. Where `bumpsmagnitude` / `bumpswavelength` and the `*_degraded_scale` fields are consumed
   in the wheel or contact step (candidate: the surface mechanics listener copy from
   `FUN_140db6e50`; the writer to the wheel-state surface block was not located).
2. The exact field mapping of the friction solver inputs (`FUN_140760bd0`) to MATERIAL and
   MECHANICS fields, including the surface type 2 multiply by `wheel+0x34c`.
3. The surface type byte enum meaning (which type is loose ground, kerb or tarmac).
4. `tyre_compounds.tmep` (encrypted) and the `wear` fields in the mechanics struct.

None of these blocks the items implemented above: the degraded scales, the bump values and
the static-to-dynamic relation are read directly from DR2's data file and loader code.
