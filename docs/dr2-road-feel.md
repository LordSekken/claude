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

MECHANICS values are stored as plain 32-bit floats (no obfuscation). The parser sets these
defaults when the element is missing: `+0x00 = 0.001`, `+0x04 = 0`, `+0x08 = 1.0`,
`+0x0c = 1.0`, `+0x10 = 0`, `+0x14 = 1.0`, `+0x18..+0x20 = 0`. The `SURFACE_SLOWDOWN`
element holds `slowdown` (`+0x28`), `minimumSpeedForSlowdown` (`+0x2c`) and
`speedForMaximumSlowdown` (`+0x30`); a missing element keeps the defaults (0, 0, 0).

### Per-wheel condition byte (not a surface type)

The physics surface manager (`phys+0x2bd0`) holds a per-wheel **condition byte** at
`FUN_14057d550(phys+0x2bd0) + 0x118 + wheel`. It is not a material or surface-type enum: the
writers show it is a per-wheel damage / state level.

- `0` = intact. Set by the service / repair path `FUN_14018f400` (`FUN_140732580(car, wheel, 0)`).
- `1` = light damage. Set by the impact handler `FUN_1407636b0` when the impact force is above
  the lower threshold (`param_1+0x34`, clamped to >= 1.0) and the current level is `0`; also
  set by the service event `FUN_1400d0cf0`. The state update `FUN_140744c10` can raise `1` to
  `2` when the wheel is loaded and fast.
- `2` = heavy damage. Set by the impact handler `FUN_1407636b0` when the impact force is above
  the upper threshold (`param_1+0x38`); also set by `FUN_1400d0830`.
- `3` = destroyed / removed. Set by the damage component `FUN_1400d0930` (component types 9, 10
  and 12 map to wheel indexes 2, 3 and 1) through `FUN_140732580(car, wheel, 3)`.

Where the level changes wheel physics:

- `1`: the tyre model call `FUN_1407410f0` gets a `true` flag (`FUN_140737930`) that scales two
  tyre parameters by `2.0` and `1.5`; `FUN_14073d900` blends a contact value 5 % toward a
  load-derived value. In the condition update `FUN_140763bc0` a `1` wheel can add to the
  contact accumulator `+0x40 + wheel*4`.
- `2`: `FUN_140730300` returns `0.5` (suspension force factor); `FUN_14073d900` zeroes three
  contact targets; the friction solver input `param_1[1]` is multiplied by the decoded
  `wheel+0x34c`; `FUN_140737930` replaces the tyre split with a direct `velocity / |v| * k`
  term (`k` = decoded `wheel+0x350`).
- `3`: the wheel is skipped in `FUN_1407501a0`, `FUN_140749590`, `FUN_14073a070` (raycast hit),
  `FUN_14073be80` and `FUN_140744c10`; `FUN_1407305b0` returns `1` for it.

### Per-wheel condition block (`phys+0x3018`)

`FUN_140743680(phys+0x2bd0)` returns `phys+0x3018`, a `~0x100`-byte block built by
`FUN_140762720` and filled every frame by `FUN_140744c10` (called from the surface-condition
update `FUN_1407424d0`). Layout:

- Header (`0x2c` bytes): `+0x00`, `+0x04`, `+0x08`, `+0x0c`, `+0x10`, `+0x14`, `+0x18`,
  `+0x1c`, `+0x20`, `+0x24`, `+0x28` floats; several are clamped ratios (`+0x0c`, `+0x1c`
  in `1..4`; `+0x00`, `+0x10` in `0..2`). The wheel step reads header `+0x14`, `+0x18`,
  `+0x1c`, `+0x20` and the flags at `+0xdc`, `+0xe4`, `+0xec`.
- Four wheel records of `0x2c` bytes at `+0x2c + wheel*0x2c`. Record floats: `+0x00`, `+0x04`,
  `+0x08`, `+0x0c`, `+0x10` (clamped <= 0.1), `+0x14` (random phase angle 0..2pi),
  `+0x18`, `+0x1c`, `+0x20`, `+0x24`, and a bool at `+0x28`. `FUN_14073be80` reads record
  `+0x10` and `+0x14` as an angle scale and angle offset for the contact frame; `FUN_14073f220`
  reads `+0x14`, `+0x1c`, `+0x20`; `FUN_140736cc0` reads `+0x04`; `FUN_1407479a0` reads
  record `+0x18`; `FUN_14074fcd0` reads the `+0x28` bool.
- The values come from the surface state object `*(phys+0x2bd0+0x440)` (interpolated pairs of
  start/end values, e.g. `+0x84/+0x88`, `+0xc0/+0xc4`, `+0xb8/+0xbc`, `+0xec/+0xf0`,
  `+0xf4/+0xf8`, `+0xfc/+0x100`, `+0x144/+0x148`, `+0x18c/+0x190`), i.e. the track surface
  condition (mud, water, dust, wear) and not the MECHANICS bump fields.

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

### Friction solver `FUN_140760bd0` (proven field mapping)

Caller `FUN_140737930` builds the inputs and calls `FUN_140760bd0(block, out, state)`.

`param_1` is a local copy of 11 floats from the wheel tyre state (wheel base
`phys+0x1480 + n*0x420`):

| Slot | Wheel field | Role read from the formula |
|---|---|---|
| `[0]` | `+0x324` | peak friction coefficient (force cap); `<= 0` gives zero force |
| `[1]` | `+0x328` | longitudinal slip gain; multiplied by decoded `+0x34c` when the condition byte is `2` |
| `[2]` | `+0x32c` | lateral slip gain |
| `[3]` | `+0x330` | slip speed at peak, mph (`/ 2.2369363` to m/s) |
| `[4]`, `[5]` | `+0x338`, `+0x33c` | forward speed ramp start / end, mph |
| `[6]`, `[7]` | `+0x340`, `+0x344` | reverse (negative speed) ramp start / end, mph |
| `[8]` | `+0x348` | ramp multiplier at the end of the ramp |
| `[9]` | `+0x334` | force-curve exponent (`pow(m, [9])`) |
| `[10]` | `+0x358` | grip-usage rate per second |

`param_3` is the per-call state block built in `FUN_140737930`:

| State | Source | Role |
|---|---|---|
| `+0x08` | dt | time step |
| `+0x0c` | per-wheel slip input | normalised by `+0x30 * dt` |
| `+0x10` | `mass * 9.81 * 0.25 * dt` | weight per wheel times dt |
| `+0x28` | forward contact velocity (m/s) | forward slip; `* 2.2369363` gives mph |
| `+0x2c` | lateral contact velocity (m/s) | lateral slip |
| `+0x30` | `wheel+0x2d0` | slip normaliser |
| `+0x34` | `wheel+0x27c` | grip already used (0..1) |

Output: `param_2[0] = Fx`, `param_2[1] = Fy`, `param_2[2] = grip usage` (0..1).

Solver steps, in order:

1. `G = min(1, [10] * dt + state[0x34])`. `D = state[0x30] * dt`. `s = state[0x0c] / D`;
   if `s <= 1e-6` or `[0] <= 0`, return `Fx = Fy = 0` and grip `G`.
2. Speed `v = state[0x28] * 2.2369363` mph. Ramp `f = 1`; for `v > 0` (start `[4]`, end `[5]`)
   or `v <= 0` with `-v` (start `[6]`, end `[7]`), if `end > start + 1` then
   `t = clamp((v - start) / (end - start), 0, 1)` and `f = 1 + t * ([8] - 1)`; clamp `f` to
   `0..1`. Grip factor `g = min(G, f)`.
3. `lat = state[0x2c] * [2] * g`, `lon = [1] * state[0x28]`, `m = sqrt(lat^2 + lon^2)`.
4. Curve `Fc = m^2 * [0] / ([3] / 2.2369363)^2`, clamped to `0..[0]`. Force magnitude
   `F = Fc * pow(m, [9]) * D / state[0x10]`. `Fy = lat / m * F`, `Fx = lon / m * F`.

So the solver is a peak-friction times slip-shape model over combined slip, with a
speed-dependent grip ramp and an exponent. The 11 slots are the tail of a 14-float tyre-model
parameter block stored in packed form at `wheel+0x324..+0x358`. Pass 3 decoded the block and
the blend that fills it (section 12). The block comes from the car tyre controller selected by
the surface interface; the link from a MATERIAL field (`friction`, `dynamicFrictionMax`,
`dynamicFrictionSpeed`) to the selection id is **not proven**.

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
  puts them in the MECHANICS struct (`+0x00` wavelength, `+0x04` magnitude, `+0x08` wavelength
  degraded scale, `+0x0c` magnitude degraded scale, `+0x10` depth, `+0x14` depth degraded
  scale) and copies the `0x34`-byte struct to the listener registered by `FUN_140525c20`
  (`FUN_140db6e50` -> `FUN_1409bd0e0`). The wheel step per-wheel block (`phys+0x3018`, see
  section 1) does **not** hold these fields: it is the surface-condition block (mud / water /
  dust / wear), filled by `FUN_140744c10` from the surface state object, not from MECHANICS.
  Pass 4 found the readers: bump magnitude and wavelength feed the FFB vibration effects
  (`FUN_14095b330`, `FUN_140a5ae00`), and `depth` shifts the visual wheel contact point
  (`FUN_14044c130`, `FUN_1404bee10`). The wheel contact height in the step is set from the
  raycast hit and suspension geometry only (no bump term). See section 13.3.
- Degraded surface: the fields `bumpswavelength_degraded_scale`,
  `bumpsmagnitude_degraded_scale` and `depth_degraded_scale` exist per material. For the entire
  gravel family (`GLD_`, and every dirt/sand/mud material that inherits it) they are 2.0
  (amplitude doubles), 0.9 (wavelength shortens) and 0.95 (depth). The track file
  `surface_deg.xml` and the profile/race fields `surface_degradation_level` and
  `surface_degradation_enabled` exist (`FUN_1404e9030`, `FUN_1404e6d90` are save/telemetry
  serializers, not physics). Pass 4 proved where the scales are applied: `FUN_140733cb0`
  (bump magnitude), `FUN_140733d00` (wavelength) and `FUN_140733d50` (depth) compute
  `(g * (degraded_scale - 1) + 1) * base` with `g = clamp(FUN_140753a70(FUN_140753a30()), 0, 1)`
  (global degradation 0..1). See section 13.3.
- Other surface-related strings found: `surfaceMoisture` `0x1412a2dd0`,
  `surfaceWaterAmount` `0x1412a2de0` (in `FUN_1406bec30`), `surfaceSwitch`, `surfaceWeight`,
  `surfaceScalar`, `surfaceStoneDuration` around `0x1413b1960` (in `FUN_140b070b0`, effect /
  audio side), `bump_likelihood 0x1413a3db8`.
- Slowdown: minimum and maximum speed fields exist per material (20 and 40), with the magnitude
  in MECHANICS `+0x28`. They are parsed as plain floats (`FUN_140da3430`), default 0. Pass 4
  proved the reader: `FUN_1407500b0` (called each step from `FUN_14074b8f0`) reads `+0x28`,
  `+0x2c`, `+0x30` per wheel and `FUN_14074f700` adds a force `-slowdown * clamp((|v| - min) /
  (max - min), 0, 1) * mass * v_hat` at the wheel contact point. See section 13.4. The speed
  ramp inside the friction solver (`param_1[4..8]`) is a separate grip ramp over speed.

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

Added in this pass (2026-12-23), from AC `surfaces.ini` and `Car::pollControls`:

- **Per-surface FFB rumble gain and length.** `SurfaceTuning` has `vib_gain` and `vib_len`
  (AC `VIBRATION_GAIN` / `VIBRATION_LENGTH`): Kerb 1.0 / 1.5 m, Grass 0.2 / 0.6 m, Sand
  0.2 / 0.3 m, others 0 (AC stock `system/data/surfaces.ini`). `SurfaceContact` blends them over
  the footprint (gain share-weighted, length = mean over vibrating surfaces). The kerb FFB
  channel now uses max gain, mean length, front-load gate and speed gate like AC: amplitude is
  1.67x the old value and frequency is `speed/1.5` Hz (was `speed/0.6`). This changes FFB
  vibration only; tyre forces, grip and drift numbers do not change.

Added earlier, from the DR2 surface material data:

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
- The per-wheel condition byte (`1/2/3`): it is a wheel damage level, not a surface type (see
  section 1). DriftCore has no wheel damage model, so it has no counterpart to apply.
- Rubber walls / `SCRATCH` decal layer / `MUD2` dirt layer: those are body and effect layers,
  not tyre-road contact.

## 9. Open points

Resolved in this pass:

- Friction solver field mapping (`FUN_140760bd0`): all 11 `param_1` slots and all `param_3`
  fields are mapped (section 2).
- The per-wheel `1/2/3` byte is a wheel damage level, not a surface type (section 1).
- `MECHANICS` fields are plain floats; defaults and `SURFACE_SLOWDOWN` parsing are proven
  (section 1).
- `tyre_compounds.tmep` (extracted copy `cars/tyres/tyre_compounds.tmep`, 6520 bytes): byte
  entropy is 7.96 of 8 with all 256 byte values present and no repeated blocks, so it is
  encrypted or compressed. No key or loader routine for the `.tmep` content was found, so it
  **cannot be read**. The `wear` fields (`MECHANICS +0x18..+0x20`) are parsed by name but their
  consumer was not traced.

Still not proven:

1. Where `bumpsmagnitude` / `bumpswavelength` and the `*_degraded_scale` fields are consumed
   in the wheel or contact step. The per-wheel block at `phys+0x3018` is the surface-condition
   block and does not carry them.
2. Which MATERIAL field (`friction`, `dynamicFrictionMax`, `dynamicFrictionSpeed`) maps to
   which solver slot through the compound setter `FUN_140743780` / `FUN_140741f10`.
3. The consumer of the `slowdown` magnitude (`MECHANICS +0x28`) and its speed ramp fields.

Correction on item 2 (pass 3, 2026-12-23): `FUN_140743780` is **not** a compound setter. It
is the per-wheel surface-condition normaliser (24 selectors). `FUN_140732420` is only a thunk
to it and has about 14 call sites with different selector numbers, so "setup channel 9" was a
misread. The wheel tyre-model parameters are packed at `wheel+0x324..+0x358` and are picked by
an id from the physics-mesh surface interface, not by the XML record. Details in section 12.

Status of the four items after pass 5 (details in sections 13 and 14):

1. `bumpsmagnitude`, `bumpswavelength`, `*_degraded_scale`: **resolved**. The interface
   resolves the hit to the MATERIAL record's MECHANICS block. `FUN_140733cb0` / `FUN_140733d00`
   (with `FUN_140753a30/70` degradation) give bump magnitude and wavelength; they feed the FFB
   vibration effects `FUN_14095b330` / `FUN_140a5ae00` (amplitude and phase) and the wheel
   presentation update `FUN_140b82700` / `FUN_140da3720`. `FUN_140733d50` (depth) feeds the
   contact/visual wheel offset. No bump term in the physics contact height: DR2 contact height
   comes from the collision mesh raycasts.
2. MATERIAL -> compound -> solver slot: **resolved at the field level**. The selection id is
   `MECHANICS.tyre_code` (`+0x24`, 4 chars) read from the interface handle; `FUN_140741f10`
   passes it to the tyre controller (`car+0xc08` vtable `+0x68`) together with condition value
   (normaliser selector 9, per-wheel damage byte) and unpacks the 34-int blob. The segment
   `tyre_code` -> parameters is now decoded: `tyre_compounds.tmep` is a VEF3 stream with 6
   parameter groups x 8 codes, decoded in section 14. The slot map (section 12.3) is complete.
3. `slowdown` (`+0x28`) and its speed ramp (`+0x2c`, `+0x30`): **resolved**. `FUN_1407500b0`
   reads them per wheel; `FUN_14074f700` applies a velocity-opposing force at the contact
   point: `strength = clamp((|v| - min) / (max - min), 0, 1) * slowdown`, `F = -strength * mass
   * v_hat`.
4. Fields `+0x18..+0x20`: **dead**. `FUN_140da3430` reads only the seven MECHANICS keys and
   the three SURFACE_SLOWDOWN keys; no key writes `+0x18..+0x20`, and no reader exists (every
   reader of the MECHANICS block was checked). They only carry a parent copy (default 0).

None of these blocks the items implemented above: the degraded scales, the bump values and
the static-to-dynamic relation are read directly from DR2's data file and loader code.

## 10. Assetto Corsa road surface and tyre path (proven, acs.exe with acs.pdb, 2026-12-23)

Source: `E:/SteamLibrary/steamapps/common/assettocorsa/acs.exe` (names from the shipped PDB),
decompiled into `C:/Dev/ac_re/decomp_acs` (private), and the game's own
`system/data/surfaces.ini` and track `data/surfaces.ini` files.

### 10.1 Surface table: per-track `surfaces.ini` -> `SurfaceDef`

- `SurfacesManager::loadSurfaceDefinitions 0x1401afad0` reads `[SURFACE_n]` sections in order
  (`SURFACE_0`, `SURFACE_1`, ... until a section is missing). Keys read: `KEY`, `FRICTION`,
  `DAMPING`, `SIN_HEIGHT`, `SIN_LENGTH`, `VIBRATION_GAIN`, `VIBRATION_LENGTH`, `WAV`,
  `WAV_PITCH`, `DIRT_ADDITIVE`, `BLACK_FLAG_TIME`, `IS_VALID_TRACK`, `IS_PITLANE`. The file has
  `FF_EFFECT` too, but the loader does not read it. No `GRANULARITY` key is read; the only
  write to `granularity` is the local initialized to 0, so the field is 0 on every surface
  (confirmed pass 3: `uStack_60` has one set-to-0 and one store, no key parse).
- `SurfaceDef` fields (PDB names, copied by value into `TrackAvatar::getSurfaceDescFromMeshName
  0x1401c8300`): `wavString`, `wavPitchSpeed`, `userPointer`, `gripMod` (= FRICTION), `sectorID`,
  `dirtAdditiveK`, `collisionCategory` (default 1), `isValidTrack`, `blackFlagTime`,
  `sinHeight`, `sinLength`, `isPitlane`, `damping`, `granularity`, `vibrationGain`,
  `vibrationLength` (default 1.5).
- Selection: the track physics mesh node name is uppercased and looked up in the surface map by
  `KEY` (`TrackAvatar::getSurfaceDescFromMeshName`, `SurfacesManager::getSurface 0x1401af340`).
  A leading integer in the node name becomes `sectorID`. Each collision object stores its
  `SurfaceDef` pointer; `Track::rayCast 0x140278bb0` returns it with the hit. With a numeric
  prefix the default def keeps grip 1.0, damping 0, granularity 0, vibrationGain 0, length 1.5.
- Changes are instant at a mesh boundary: `Tyre::step` overwrites `this->surfaceDef` from the
  ray hit every step, so there is no footprint blend across surfaces (ACC has an N-ray
  footprint blend when a detail flag is set).
- No spatial grip map: `Track::step 0x140278d20` computes one `dynamicGripLevel` for the whole
  track = `baseGrip + laps × gripPerLap`, clamped 0.85..1.0.

Stock AC `system/data/surfaces.ini` (measured):

| KEY | FRICTION | DAMPING | SIN_HEIGHT / LENGTH | VIBRATION_GAIN / LENGTH | DIRT_ADDITIVE | IS_VALID_TRACK |
|---|---|---|---|---|---|---|
| ROAD | 1.0 | 0 | 0 / 0 | 0 / 0 | 0 | 1 |
| KERB | 0.92 | 0 | 0 / 0 | 1.0 / 1.5 m | 0 | 1 |
| GRASS | 0.6 | 0 | 0.03 / 0.5 | 0.2 / 0.6 m | 1 | 0 |
| SAND | 0.8 | 0.1 | 0.04 / 0.5 | 0.2 / 0.3 m | 1 | 0 |

Track `data/surfaces.ini` files override these per track and add their own keys (for example
`CUT`, `WIDECORNER`, `RUMBLE`, `CONCRETE`, `OLD-TARMAC`, `NEW-PATCH`). Measured examples: a mod
track sets `GRASS FRICTION 0.93` and `CUT 0.98` (IS_VALID_TRACK 0), another sets `GRASS 0.85`.
So "extra grip outside the track" is just the track's own `FRICTION` for its off-track keys;
AC has no hidden off-track grip bonus. `IS_VALID_TRACK = 0` only feeds penalties:
`LapInvalidator::step 0x1402c0580` counts wheels on invalid surfaces and `allowedTyresOut`,
and `TimeAttack::updatePenalties 0x1401be2c0` takes points when more than 2 wheels are off.

### 10.2 What each surface field does in the wheel step

- `Tyre::step 0x140283800`: one ray per wheel, from hub + 2 m straight down (world -Y), only if
  the hub's up axis y > 0.35. The contact normal is clamped to 16.3 deg from the wheel up axis
  (`acos 0.96`). Load = point spring-damper on the ray depth (`Tyre::addGroundContact
  0x14027d980`), no footprint.
- Roughness: `sinHeight`/`sinLength` lower the contact point:
  `contact.y -= (sin(L·x)·cos(L·z) + 1) · H`. It is a dip of 0..2H (never a lift) at wavelength
  2π/L; the normal is not changed, so the suspension load changes. `granularity` (if ever set)
  would add 3 sine layers (freq 1, 5.8, 11.4; amp 0.005, 0.005, 0.01, × -0.6).
- Damping: `damping > 0` adds a body force `-damping · v_body · mass` per wheel (SAND 0.1).
- Grip: in `Tyre::addTyreForcesV10 0x14027ed60` the SCTM grip input is
  `getCorrectedD(1.0, wearMult) · surface.gripMod · track.dynamicGripLevel`. `getCorrectedD
  0x140280190` = thermal model (temperature, camber) × pressure correction × wear curve.
  The old model (`Tyre::addTyreForces 0x14027e1a0`, `tyres.ini VERSION < 10`) multiplies Fx
  and Fy by `dynamicGripLevel · gripMod` at the end instead.
- Dirt: `Tyre::stepDirtyLevel 0x1402843d0` (called every step with rim speed `|ω|·R_eff` and
  dt): while `dirty < 5`, `dirty += rimSpeed · dirtAdditiveK · 0.03 · dt`; on surfaces with
  `dirtAdditiveK == 0` it cleans at `0.015 · rimSpeed · dt`. The result scales Fx, Fy and Mz by
  `max(0.8, 1 - 0.05 · dirty)` (up to 20 % loss). The dirt stays on the tyre when the car
  returns to the track.
- Special surface path (`Tyre::addTyreForces`): if `SurfaceDef.granularity != 0`, the shape
  becomes `1 - exp(-14·slip)`, `D = 0.65`, and `gripMod` is forced to 1.0. Stock AC never sets
  `granularity`, so this is dead code in the shipped game.

### 10.3 Tyre grip curve (both AC models)

- SCTM (`SCTM::solve 0x14044bc20`, `Tyre::addTyreForcesV10`): camber thrust as a slip offset
  `alpha + sin(gamma)·CAMBER_GAIN`; `Dy = DY(Fz)·mu / (1 + 0.2·wear%)`; camber on Dy via
  `DCAMBER_0/1` or a LUT; `SPEED_SENSITIVITY` reduces D with slip speed; peak slip
  `s_pk = tan(FLA)·(1 + 0.75·(mu-1))·(1 + grain%) / (1 + PRESSURE_FLEX_GAIN·(P/P_ideal-1))`;
  combined slip `s = (|ty|^n + |tx|^n)^(1/n)`; shape `1-(1-t)^3` to the peak, then
  `L + (1-L)/(1 + (s - s_pk)·FALLOFF_SPEED)`; forces `D·Fz·g·component/s`; aligning trail
  `(1.1·(3-2t2)·t2² - 0.1)·len·0.12` with `t2 = clamp(1 - 0.8·ns)`; relaxation length
  `lerp(2·RL·(1 + 0.3·(Fz/FZ0 - 1)), RL, clamp(ns,0,1))` low-passed with `k = |v|·dt/L_r`
  clamped 0.04..1.
- Old model (`Tyre::addTyreForces 0x14027e1a0`, VERSION < 10, used by the Miata and RX-7):
  friction opposite the sliding velocity; `Dy = (DY0 + DY1·Fz/2000)/(1 + 0.2·wear)`; camber
  boost when camber and lateral slide have opposite signs; `D / (1 + SPEED_SENSITIVITY·V_s)`;
  shape `3t(1-t)²(1+XMU) + 3t² - 2t³` below the peak (peak 1.034 at t = 0.673) and flat 1.0
  past the peak (no falloff).
- Surface grip is applied as a straight multiplier on D in both models, so a surface change
  moves the whole force curve by the same factor.

### 10.4 How AC values reach the tyre force and the FFB

- Force: `Tyre::addTyreForcesV10` builds the force at the contact patch, then `Tyre::step`
  adds the hub force (suspension `addForceAtPos`, `0x1402c0bf0`) and the wheel Mz torque.
- FFB torque: `Car::getSteerFF 0x140272180` = sum of the two front `Suspension::getSteerTorque`
  values (tyre force × kingpin axis + Mz · axis, accumulated by `Suspension::addForceAtPos`
  and `Suspension::addTorque 0x1402c0f10`), 1-pole filtered with `FILTER_FF` (owner 0.04 at
  333 Hz), `×(1.4·FF_MULT)`, then low-speed gain, gain, LUT and DirectInput send
  (`DICarControl::sendFF 0x140080e40`). Surface data reaches this torque only through the
  tyre force and the tyre Mz; surface damping is a body force and does not enter FFB.
- FFB vibrations: `Car::pollControls 0x140274e70` builds them from the per-tyre `surfaceDef`
  fields (`VIBRATION_GAIN` / `VIBRATION_LENGTH` for the curb sawtooth, plus road and slip
  buzz; exact formula in `docs/ffb-ac-acc-dr2.md`). They are added before gain and LUT.
- `WAV` / `WAV_PITCH` (pass 3): `WAV` loads into `SurfaceDef.wavString` (a 64-wchar string,
  `0x00..0x7f`; `wavPitchSpeed` is at `+0x80`, `gripMod` at `+0x90`). `Car_getPhysicsState`
  copies the whole `SurfaceDef` per wheel into `CarPhysicsState.tyreSurfaceDef[4]`.
  `CarAudioFMOD::updateSurfaces 0x140068450` reads `wavString` and calls `playSurface`
  (`0x140066700`) to load/start one skid `AudioEvent` per wheel. `CarAudioFMOD::updateSkids
  0x140067f30` reads the surface grip (`+0x90` = `gripMod`) to set skid volume/pitch.
  `WAV_PITCH` is stored and copied to the physics state (sound, net, replay), but no
  decompiled `acs.exe` function reads `wavPitchSpeed`; it is unused in the shipped game
  (available for mods/CSP). `FF_EFFECT` is not read by any function in `acs.exe`.
- `granularity` (pass 3): truly dead in stock AC. The loader never reads a key for it, the
  collision copy (`Track_addSurface 0x140277e50`) copies the 0 value, so the `Tyre::step`
  noise layers and the old-model `1 - exp(-14s)` special path never run. Only a track that
  sets the field through code (mod/CSP) would enable them.
- So AC has three ways a surface changes the wheel: (1) grip multiplier on D (FRICTION +
  track `dynamicGripLevel` + dirt), (2) vertical contact-point dip (`SIN_HEIGHT`) and body
  damping (DAMPING), (3) FFB vibration gain and wavelength (`VIBRATION_GAIN` / `VIBRATION_LENGTH`).
  ACC replaces FRICTION with dry/wet grip + a Perlin/puddle grip level and adds an N-ray
  footprint (section 10.1).

## 11. AC compared with DR2, and what DriftCore can borrow

| Road-feel item | DR2 | AC |
|---|---|---|
| Surface description | `surface_materials.xml`: 316 named materials with inheritance; `MATERIAL` + `MECHANICS` structs; per-material friction, dynamicFrictionMax/Speed, bumps, degraded scales, tyre_code, slowdown | Per-track `surfaces.ini`: one flat `SurfaceDef` per mesh key; FRICTION, DAMPING, SIN_HEIGHT/LENGTH, VIBRATION_GAIN/LENGTH, DIRT_ADDITIVE, IS_VALID_TRACK |
| Where it is stored | Per material, parsed by `FUN_140da3430`; copied to listeners | Per track file, loaded by `SurfacesManager::loadSurfaceDefinitions`; copied into every collision object |
| Surface lookup | Raycast hit -> material handle -> tyre compound (`FUN_1407307f0`); physics also uses the hit normal/slope from `FUN_14073be80` | Raycast hit -> `SurfaceDef` pointer stored on the collision object (`Track::rayCast`) |
| Roughness | bumpsmagnitude / wavelength per material, degraded scales; consumer not proven | `sinHeight` / `sinLength` sine dip at the contact point (0..2H), applied every step; dead `granularity` noise layers |
| Grip change with slip | Material friction + dynamicFrictionMax/ Speed; the solver uses peak friction (`p1[0]`) and a slip curve per tyre compound (section 2) | `FRICTION` multiplies the whole tyre D curve; the curve itself comes from the tyre model (SCTM or old) |
| Track-wide grip change | None proven (no laps-based global grip found) | `dynamicGripLevel = base + laps × perLap`, clamped 0.85..1.0 |
| Loose surface drag | Solver uses `dynamicFrictionMax` above static on loose surfaces (data) | Body force `-DAMPING · v · mass` per wheel (SAND 0.1) |
| Dirt on tyres | No per-tyre dirt grip loss found | `stepDirtyLevel`: pick up at 0.03·rimSpeed·dt, clean at 0.015, up to 20 % grip loss |
| Off-track | Material selection via mesh name; no penalty logic in physics | `IS_VALID_TRACK` only for penalties; off-track grip is the track's own FRICTION (0.6 stock grass, up to 0.93 on mod tracks) |
| Kerb FFB | No per-material kerb formula; class-based effects | `VIBRATION_GAIN` / `VIBRATION_LENGTH` sawtooth over distance, max gain and mean length over the wheels, front-load gate |
| Tyre model | Tyre compound state (14 solver slots) + brush tyre (`FUN_1407412e0`) | SCTM (v10+) or velocity brush (v<10); single ray, point spring-damper |

What AC has that DR2 does not (proven in code or data): a per-track editable surface table
with explicit sine roughness and damping, a tyre dirt layer, a track-wide lap grip, and a
per-surface FFB vibration channel. DR2 has a richer material list (inheritance, wet remaps,
tyre codes, degraded scales) but its per-wheel physics consumer of the bump and slowdown
fields is still not traced.

What DriftCore can safely borrow without copying Kunos code (all implemented already or added
in this pass):

- Surface material data shape (static/dynamic grip, slip speed, drag, bump amplitude and
  wavelength, degradation) - already in DriftCore, own numbers.
- AC's three-channel surface model: grip multiplier, contact-point height dip and FFB
  vibration gain/length - the vibration channel per surface is added in this pass (section 8).
- AC's dirt carry-over (pickup on loose surfaces, clean on hard surfaces, soft grip loss) is
  a simple, data-driven rule; DriftCore has the loose/road flags to support it, but it is not
  implemented (it would change drift numbers if applied during a run, so it stays a proposal).
- AC's `dynamicGripLevel` (lap-based track grip) is a single multiplier; DriftCore's rubber
  film already gives a spatial version.

Not borrowed: AC's `FRICTION` absolute values, `SIN_HEIGHT` numbers for asphalt (0 in stock),
and the `granularity` path (dead in stock AC).

## 12. Pass 3 (2026-12-23): DR2 material record, tyre-model block, condition state

New DR2 findings (same private decomp, no game run):

### 12.1 XML material record and its readers

- `FUN_140db02d0` builds one record per `MATERIAL` in `MATERIALS_V2`. `FUN_140de7d00`
  reserves a `0x44`-byte base (`MATERIAL`) rounded up to the 16-byte alignment (`0x50`), then
  adds the sub-element blocks (each element type has a 0x40-aligned block; `MECHANICS` size
  `0x34`, registered by `FUN_140db6e50`). `FUN_1409bd0e0` shows the block base plus the
  per-element offset from the table at `+0x10` (stride `0x30`).
- Record lookup: by name hash `FUN_140df5f40`, by index `FUN_140df5f90`. Only callers outside
  the loader: `FUN_1404bd5f0` and `FUN_140b14e00` (effect/audio side: match a material
  sub-block name to a runtime object) and `FUN_1409bd0e0` (script getter: takes a key pair,
  resolves the record and calls `FUN_140ec9960`). No wheel, suspension, contact,
  solver or condition-block function calls either lookup. So the XML `MECHANICS` fields
  (bumps, degraded scales, slowdown, wear) are not read in the wheel step by direct lookup.
- The wheel step gets surface data from the physics-world interface at `phys+0x1198`:
  - Raycast in `FUN_14073a070`: vtable `+0x30` (fallback `+0x28`) casts three rays per wheel
    (hub, two contact-patch edges) and returns hit point, normal and surface handle. Up to
    three handles are kept at `wheel+0xb8..+0xc8`.
  - `FUN_1407307f0` stores the active handle at `wheel+0xb0` and calls the interface to get a
    small id (`out int[2]`, `0` when the handle is null).
  - `vtable+8(handle)` (pass 4: `0x140d9fcf0`) returns a pointer to the loaded MATERIAL
    record's MECHANICS block: 4 floats (`+0x00..+0x0c`) copied to `wheel+0x2a4..+0x2b0`,
    `+0x10`/`+0x14` used by `FUN_140733d50` for the surface depth (stored at `wheel+0x290`).
    `vtable+0x10` (`0x140d9fd20`) returns `def+0x24` = `MECHANICS.tyre_code` (the tyre-model
    selection id). `vtable+0x20` (`0x140d9fd60`) returns the material-name hash code used by
    `FUN_14074ec60`. Details in section 13.1.
  - `FUN_14073be80` reads the per-wheel slope/normal contact and `FUN_140743680(phys+0x2bd0)`
    = `phys+0x3018` (condition block, section 1).

### 12.2 `FUN_140743780` is the condition-state normaliser (not a compound setter)

- `FUN_140743780(phys+0x2bd0, selector, wheel)` has 24 selectors (`FUN_1407435c0` gives the
  count/limit per selector: 4 for 0..9, 3 for 10..11, 1 for 12..0x17; selector 0xe is
  conditional). Each selector reads one per-wheel input from the car surface-condition state
  (base `phys+0x2bd0`, i.e. `state-8`), runs `FUN_140743570` (current value against a minimum
  threshold -> 0..1) and stores the ratcheted state value into the condition block's state
  area (for example selector 9 -> state `+0x144/+0x148` from input state `+0x60+4w`,
  selector 6 -> `+0x18c/+0x190`, selector 0 -> `+0x84/+0x88`).
- `FUN_140732420` is a bare thunk to `FUN_140743780`. Call sites pass selectors 0..0x17 across
  about 14 functions (`FUN_140741f10` selector 9, `FUN_140b17e40` selector 6, `FUN_140afa180`,
  `FUN_140b1a9d0`, ...). There is no "setup channel 9".

### 12.3 Tyre-model parameter block (wheel base `phys+0x1480 + w*0x420`)

- Header: 19 fields at `wheel+0x2d8..+0x320`. Model parameters: 14 ints at
  `wheel+0x324..+0x358`, stored XOR/obfuscated with six constants. Decode helpers
  `FUN_1407406d0` (scale by factor), `FUN_140740b70` (add two sets), `FUN_1407408c0`
  (scale header+model), `FUN_140740df0` (add header+model), `FUN_1407401d0` (unpack a blob),
  `FUN_1407405c0` (copy+scale 33 ints).
- Model index -> solver slot (constants in `FUN_140760bd0` caller `FUN_140737930`):

| Model idx | Wheel field | Constant | Solver / use |
|---|---|---|---|
| 0 | `+0x324` | `-0x6902190b` | `p1[0]` peak mu |
| 1 | `+0x328` | `-0x63d56f71` | `p1[1]` long slip gain |
| 2 | `+0x32c` | `0x797c1b51` | `p1[2]` lat slip gain |
| 3 | `+0x330` | `0x797c1b51` | `p1[3]` peak slip (mph) |
| 4 | `+0x334` | `-0x272c8bc5` | `p1[9]` exponent |
| 5 | `+0x338` | `-0x272c8bc5` | `p1[4]` fwd ramp start |
| 6 | `+0x33c` | `0x797c1b51` | `p1[5]` fwd ramp end |
| 7 | `+0x340` | `0x797c1b51` | `p1[6]` rev ramp start |
| 8 | `+0x344` | `-0x272c8bc5` | `p1[7]` rev ramp end |
| 9 | `+0x348` | `-0x6902190b` | `p1[8]` ramp multiplier |
| 10 | `+0x34c` | `-0x63d56f71` | heavy-damage multiplier on `p1[1]` |
| 11 | `+0x350` | `0x797c1b51` | heavy-damage force split speed |
| 12 | `+0x354` | `-0x272c8bc5` | torque term when `>= 0` |
| 13 | `+0x358` | `-0x272c8bc5` | `p1[10]` grip-use rate per second |

- Fill and blend:
  - Base set: when the surface handle changes, `FUN_140741f10` asks the car tyre controller
    `*(car+0xc08)` vtable `+0x68` for a parameter blob with `(wheel index, MECHANICS.tyre_code,
    condition value)`, then `FUN_1407401d0` unpacks it. `tyre_code == 0` uses the default set
    `FUN_140741df0`. The base is written to `wheel+0x2d8` when the block is fresh
    (`wheel+0x2c0+0x14 == 0`); a second copy goes to `wheel+0x35c`.
  - Per step `FUN_14073fea0(dt, |v|^2)`: `a = clamp(|v|^2 / 8.9408, 0, 1)`;
    `f = 0.2 ^ ((a * dt) / 0.2)`; calls `FUN_140730d30(wheel, 1 - f)` ->
    `FUN_1407421d0(wheel+0x2c0, t = 1 - f)` = `(1 - t) * base + t * condition copy`
    (`FUN_1407408c0` scale, `FUN_1407405c0` copy+scale, `FUN_140740df0` add). So the
    condition set takes over as the car moves and settles back at low speed.
  - `FUN_140743770`/`FUN_140743b70` reset the condition state; `FUN_1407424d0` and
    `FUN_140744c10` update it each frame from the 4 wheel contacts plus 4 body contacts
    (records at `state+0x210..+0x420`).

### 12.4 Still unproven after pass 3

- Item 1: consumer of the XML bump fields (`bumpsmagnitude`, `bumpswavelength`,
  `*_degraded_scale`).
- Item 2: which XML MATERIAL field produces the surface interface id that selects the tyre
  controller parameter blob.
- Item 3: consumer of `slowdown` and its speed ramp.
- Item 4: consumer of the wear fields (`+0x18..+0x20`).

No code change in DriftCore this pass: no new rule was proven for the road feel, and the
findings above only correct the map of DR2's internals.

## 13. Pass 4 (2026-12-23): the surface interface, bumps, slowdown, wear

### 13.1 The physics-world surface interface

`phys+0x1198` is a global two-part singleton, passed in the car-physics constructor chain
`FUN_140da13d0 -> FUN_140730ef0 -> FUN_1407469f0` (`&DAT_1420209e0`). It is not a module
DLL: DR2 ships one exe and no physics or script modules.

- Wrapper object `0x1420209e0`, vtable `0x141400a98` (`FUN_14009c5f0`):
  - `+0x00` `0x140c73bd0`: returns the registry object `*(this+8)` = `0x1415bb178`.
  - `+0x10` `0x140df5930`: returns global `DAT_1415bb5a0` (float, used as a blend alpha).
  - `+0x18` `0x140515e20`: returns 0 (unused stub).
  - `+0x20` `0x141089990`: contact-offset helper. `+0x28` `0x140d9fdd0`: segment cast.
  - `+0x30` `0x140da0000`: raycast. `+0x38` `0x140da0470`: slide query.
- Raycast `0x140da0000`: builds the query (`FUN_140da1d00`), calls the world query
  (`FUN_140dfba40`), copies the hit surface (`FUN_140da0640`), returns normal, distance and
  surface handle. When the surface has a hit list it blends the normal over several hits.
- Registry object `0x1415bb178`, vtable `0x141400a68` (surface data):
  - `+0x08` `0x140d9fcf0`: `handle -> blockBase + handle`. `blockBase` is the offset of the
    current element registered by `FUN_140db6e50` (entry size 0x34, the MECHANICS block of
    the loaded MATERIAL record; the loader table is built by `FUN_140db02d0`).
  - `+0x10` `0x140d9fd20`: `handle -> *(uint*)(def+0x24)` = `MECHANICS.tyre_code`
    (4 chars stored little-endian, for example `TRMD` = 0x444d5254).
  - `+0x20` `0x140d9fd60`: `handle -> dword[handle] * 0x9bf02ed9` = material-name hash
    code; `FUN_14074ec60` compares it with `0x2b424f43` and `0x2b574243` (two cobblestone
    material codes) to add extra slowdown.
- MECHANICS fields read through the interface: `+0x00..+0x0c` (copied to `wheel+0x2a4..`),
  `+0x10/+0x14` (depth), `+0x24` (`tyre_code`), `+0x28/+0x2c/+0x30` (slowdown). Every caller
  of the interface slots was checked: `FUN_14073a070`, `FUN_14074ec60`, `FUN_1407500b0`, and
  the callers of `FUN_140dae560` (`FUN_140da3720`, `FUN_140b82700`, `FUN_14095b330`,
  `FUN_140a5ae00`, `FUN_14044c130`, `FUN_1404bee10`).

### 13.2 Item 2: surface -> tyre-model block

Chain: raycast -> handle -> MECHANICS block (`0x140d9fcf0`) -> `tyre_code` (`0x140d9fd20`) ->
`FUN_1407307f0` -> `FUN_140741f10(wheel+0x2c0, id)`. If the code is 0, defaults
`FUN_140741df0`. Else the controller `*(car+0xc08)` vtable `+0x68` is called with
`(wheel index, tyre_code, condition value)`; the condition value is
`FUN_140732420(FUN_1407315c0(car), 9, wheel index)` (normaliser selector 9, the per-wheel
condition). The controller returns the 33-int blob (header + 14 model params, section 12.3)
unpacked by `FUN_1407401d0`.

So the surface selection key is `tyre_code` only. The XML `friction`, `dynamicFrictionMax`
and `dynamicFrictionSpeed` fields are not part of the wheel tyre-block path. The segment
`tyre_code -> numbers` is decoded in section 14 (`tyre_compounds.tmep`, VEF3 stream).

### 13.3 Item 1: bump fields

- Blended values: `FUN_140733cb0(def)` = `(g*(mag_degraded_scale-1)+1) * bumpsmagnitude`;
  `FUN_140733d00(def)` = same for `bumpswavelength`; `FUN_140733d50(def)` = same for
  `depth`; `g = clamp(FUN_140753a70(FUN_140753a30()), 0, 1)` (global degradation/wetness).
- FFB vibration: `FUN_1409a7e40` seeds two 4-float vibration channels and calls
  `FUN_14095b330(this, chA, chB, dt)`. Per wheel it reads bump magnitude and wavelength,
  averages them, computes phase from `speed / wavelength * 2*pi * dt`, and adds the amplitude
  to channel `[1]` in both channels. `FUN_140a5ae00` does the same with normal-load weights:
  weighted mean of magnitude, mean of wavelength -> sin/cos phase -> adds a force to the
  effect output. `FUN_140da3720` (called from `FUN_1400b84a0`, a vehicle presentation
  update) returns the mean magnitude and wavelength over the four wheels. `FUN_14082700`
  uses the magnitude for a UI/telemetry value.
- Ride height: `FUN_14073a070` sets the wheel contact distance (`wheel+0x244`) only from the
  raycast hit and the suspension geometry; no bump field enters it. `FUN_14044c130` and
  `FUN_1404bee10` use `depth` (`FUN_140733d50`) to shift the visual wheel/contact pose.
  No sin/cos bump term exists in the wheel, suspension, tyre or solver code. So in DR2 the
  XML bumps change FFB vibration and visual depth, not the physics contact height; physical
  bumps come from the collision mesh raycasts.
- Unused copies: `FUN_14073a070` copies `MECHANICS +0x00..+0x0c` to `wheel+0x2a4..+0x2b0`
  and `FUN_140730d30` smooths them into `wheel+0x294..+0x2a0` (and depth to `wheel+0x28c`).
  No reader of the smoothed wheel fields was found in the exe.

### 13.4 Item 3: slowdown

- `FUN_1407500b0` (called every step from `FUN_14074b8f0`) reads `def+0x28` (`slowdown`),
  `+0x2c` (`minimumSpeedForSlowdown`) and `+0x30` (`speedForMaximumSlowdown`) per wheel and
  calls `FUN_14074f700(phys, dt, ...)` with one triplet per wheel.
- `FUN_14074f700`: for each wheel with strength > 0,
  `s = clamp((|v| - min) / (max - min), 0, 1) * slowdown`, force `F = -s * m * v_hat`
  (`m = *(phys+0x370)`), added at the wheel contact point by `FUN_140745db0` (force sum and
  torque = r x F at `phys+0x340` / `phys+0x350`). It also lowers a per-wheel state by
  `dt * s / ...` with `FUN_1407308f0`.
- `FUN_14074ec60` computes an extra strength for the two cobblestone material codes from
  `wheel+0x15c` / `wheel+0x25c` and passes it through the same force path.

### 13.5 Item 4: fields `+0x18..+0x20`

The MECHANICS parser `FUN_140da3430` reads only: `bumpsmagnitude`, `bumpswavelength`,
`bumpsmagnitude_degraded_scale`, `bumpswavelength_degraded_scale`, `depth`,
`depth_degraded_scale`, `tyre_code`, and (in `SURFACE_SLOWDOWN`) `minimumSpeedForSlowdown`,
`speedForMaximumSlowdown`, `slowdown`. Fields `+0x18`, `+0x1c`, `+0x20` only get a copy from
the parent record on inheritance and default to 0. No key writes them and no reader exists.
They are dead in the shipped code.

### 13.6 Still unproven after pass 4

- Any reader (render/audio/effects) of the smoothed wheel fields `0x294..0x2a0` (pass 5:
  none found, section 15).
- The collision/body contact consumer of MATERIAL `friction` / `dynamicFrictionMax` /
  `dynamicFrictionSpeed` (not the wheel path; pass 5 status in section 15).
- The numeric content of `tyre_compounds.tmep` (decoded in pass 5, section 14).

No DriftCore code change: the new facts (slowdown force, `tyre_code` key, bump-to-FFB
mapping) do not add a proven rule to DriftCore's road model, and applying a slowdown force
would change drift numbers.

## 14. Pass 5: tyre_compounds.tmep decoded (proven, works on shipped data)

Static analysis only. Decoder (Python) and the full decoded dump (private, not in git) are in
`D:/dr2_tmep/tmep_dec.py` and `D:/dr2_tmep/tyre_compounds_decoded.txt`.

### 14.1 Container and cipher

- Source: `game.dat`, NEFS item `cars/tyres/tyre_compounds.tmep` (stored offset 2288,
  compressed 6144, unpacked 6520). Layer: AES-256-ECB, then raw DEFLATE (wbits = -15).
- File layout (6520 bytes):
  - bytes 0..8: `qword * K mod 2^64` with `K = 0xca7c2045ea9cbb99`; the product is
    `0x02fe017833464556` = `"VEF3"` + word 0x0178 (376) + word 0x02fe (766).
  - bytes 8..16: not read by the parser.
  - bytes 16..392: a 376-byte byte area (obfuscated strings, read by `FUN_14075b2c0`).
  - bytes 392..6520: 766 obfuscated qwords.
- Word decode (reader `FUN_14075b070` init, `FUN_14075b3b0` / `FUN_14075b120`): state starts
  at `K`. For each raw qword: if state is even, `state = ~state`; `w = state * raw`;
  `state = state + 15 + w`; decoded = `~w`. The decoded qword is a nibble varint, low nibble
  first: bits 0..2 = data, bit 3 = continue flag.
- Loader: `FUN_141087e20` (`AVTyreDatabase`, RTTI at 0x1415d6744), called from `FUN_1409306e0`
  <- `FUN_14092ece0`. Evaluator: `FUN_1410872b0` (vtable 0x141468648, ctor `FUN_1410864c0`,
  object 0xd0 bytes).

### 14.2 Schema (stream version 10)

Version, then `N = 8` codes, `m = 6` groups, `A = 13` condition rows, `B = 0`, `C = 2`
curve tables, `D = 12` compounds.

Codes (little-endian 4cc): `TRMD` (tarmac dry), `TRMW` (tarmac wet), `GRSD` (gravel dry),
`GRSW` (gravel wet), `GVLD` (gravel low-grip dry), `GVLW` (gravel low-grip wet), `ICET`
(ice), `SNWL` (snow).

Condition rows (A, 13): `CrossKart` (id 4, x 0.75, 981), `Rally Gravel` Low/Mid/MidHigh/High
(id 3, x 0 / 0.55 / 0.8 / 1.0, 2943), `Rally Tarmac` Low/Mid/MidHigh/High (id 10, x 0 / 0.55
/ 0.86 / 1.0, 2943), `Rallycross` Low/Mid/MidHigh/High (id 4, x 0 / 0.55 / 0.8 / 1.0, 2943).
Field x is the blend factor used by the evaluator (see 14.4).

Compounds (D, 12): name, int category, float fallback: Gravel Hard (2, 1.0), Medium (2, 0.5),
Soft (2, 0.0); Rallycross Dry / Intermediate / Wet (3, 0.35); Snow (2, 0.5); Tarmac Hard
(0, 1.0), Medium (0, 0.5), Soft (0, 0.0); Wet (1, 0.6); Winter (4, 1.0).

Curve tables (C, 2 tables x 15 floats):

| slot | table 0 | table 1 | role seen in evaluator |
|---|---|---|---|
| 0 | 1.0 | 0.667 | longitudinal slip gain (model[1]) |
| 1 | 0.667 | 0.999 | lateral slip gain (model[2]) |
| 2,3,4 | 20, 21, 22 | 20, 21, 22 | peak-slip curve x points (model[3]) |
| 5 | 0.63 | 0.63 | model[4] |
| 6..14 | 0, 0, 1.0, 10, 0.4, 0.1, 0.4, 0.1, 1.0 | same | model[5..13] |

Records: 6 groups x 8 codes, stride 0x118 bytes. Each record: code (4cc), group (0..5),
curve table index (1 or 2), 18 floats `p3..p0x14`, one float `p0x15`, then 8 blocks x 6
floats `p0x16..p0x45`. All floats are varint / 1000. Full 48 records are in the private dump.

Base group (group 0) scalar rows (first 18 floats `p3..p0x14`, then `p0x15`):

| code | curve | p3..p7 | p8 | p9..p0x14 | p0x15 |
|---|---|---|---|---|---|
| TRMD | 1 | 1.5, 0.8, 0.557, 0, 0 | 0 | 0.01, 18.5, 1.57, 0.26, 1.57, 0.4, 0.3, 0.3, 0, 0 | 1.5 |
| TRMW | 1 | 0.892, 0.8, 0.331, 0, 0.1 | 0 | 0.01, 16.28, 1.23, 0.228, 1.23, 0.6, 0.3, 0.3, 0, 0 | 1.2 |
| GRSD | 1 | 0.594, 0.84, 0.11, 0, 1.0 | 0 | 0.021, 24.2, 0.653, 0.44, 0.653, 0.7, 0.345, 0.3, 0.5, 0.63 | 1.2 |
| GRSW | 1 | 0.451, 0.84, 0, 0, 1.0 | 0 | 0.021, 24.2, 0.496, 0.44, 0.496, 0.7, 0.345, 0.3, 0.5, 0.403 | 1.2 |
| GVLD | 1 | 0.528, 0.84, 0.088, 0, 1.0 | 0 | 0.021, 17.6, 0.58, 0.32, 0.58, 0.7, 0.345, 0.3, 0.5, 0.315 | 1.2 |
| GVLW | 1 | 0.427, 0.84, 0.071, 0, 1.0 | 0 | 0.031, 17.6, 0.47, 0.32, 0.47, 0.7, 0.345, 0.3, 0.5, 0.362 | 0.7 |
| ICET | 2 | 0.45, 1.0, 0, 0, 0 | 1.0 | 0.01, 18.5, 0.45, 0.334, 0.45, 0.8, 0.2, 0.3, 0, 0 | 0.2 |
| SNWL | 2 | 0.347, 0.84, 0.057, 0, 1.0 | 0.5 | 0.031, 14.3, 0.382, 0.26, 0.382, 0.7, 0.345, 0.3, 0.5, 0.47 | 0.7 |

Group 1..5 hold the same 8 codes with higher first values (dry/worn-like; e.g. GRSD `p3`
goes 0.594 -> 0.7 -> 0.85 -> 0.935; TRMD/TRMW group 4 uses curve table 2 with `p3` 1.395).

### 14.3 Evaluator `FUN_1410872b0(db, sel, code, w, out)`

- `sel` = 3 bytes, 1-based: byte0 = group (1..6; out of range falls back to the compound
  category from D), byte1 = condition row A, byte2 = compound D.
- `code` is matched against the 8 ints (TRMD..SNWL); unknown code returns 0.
- Output is a 34-dword blob: header `h0..h18` (blob 0..19, with h0..h3 stored permuted:
  blob[0..3] = h3, h0, h1, h2) and model `m0..m13` (blob[20..33], order kept). The blob ints
  are float-bits scaled by constants (`FUN_1407401d0` decode, `FUN_1407408c0` encode), so the
  decoded number is `f32(blob_int * const)`.
- Blend: `k = clamp(max(A[byte1].x, D[byte2].float), 0, 1)`; `s` = smooth blend between the
  record's two 24-float sets using `A[byte1].x` and `rec[0x14]`; `P[i] = (1-s)*rec[0x16+i] +
  s*rec[0x2e+i]` (24 values); `Q[i] = (1-k)*P[i] + k*P[i+12]` (12 values); then `w` blends
  the two halves into the header and model terms (e.g. `m0 = (Q10*w + Q4*(1-w)) * rec[0x12]`).
- `m0` carries the peak friction scale, `m1`/`m2` are the two slip gains (curve table 0/1),
  `m3` is the peak-slip value (curve table 2..4), `m4..m13` are curve table 5..14.
- `rec[6]` and `rec[10]` enter through `sin(deg(x))` in header terms h6/h11, so they are
  angle terms. `rec[0x12]`, `rec[0x13]`, `rec[0x14]` scale the friction blend (p3-like
  peak value, 1/x style value, 0.4..0.75 exponent).

Not proven: the exact names of the remaining record fields (the 8 x 6-float blocks, `p8`,
which block is load sensitivity, and which angle is camber gain). The slot/field mapping
above is proven by the evaluator code; the labels stay as field numbers until the solver
consumer is matched to them.

### 14.4 What this means for DriftCore

The tmep maps DR2's own numbers (TRMD peak 1.5, GRSD 0.594, ICET 0.45, ...). Copying DR2
absolute values into DriftCore would change the drift numbers, so no DriftCore code change
comes from this item. The table is a reference for tuning only.

## 15. Pass 5: items 2 and 3 status

### 15.1 MATERIAL friction consumer (item 2): not found yet

Proven so far:
- `MATERIAL` parser `FUN_140df8240` reads `friction` (+0xc, default 0.4), restitution (+8),
  `dynamicFrictionMax` (+0x30), `1/dynamicFrictionSpeed` (+0x34), flag bytes +0x3c/+0x3d,
  colour +0x38.
- The MATERIAL block is registered in the same surface database as MECHANICS
  (`FUN_140db02d0` / `FUN_140db0a80`, dispatch via `FUN_1409bd0e0`).
- Searched and did not find a reader of the MATERIAL block in the physics contact code:
  the wheel path (`FUN_14073be80`, `FUN_140744c10`, `FUN_1407500b0`, slowdown chain) never
  reads +0xc/+0x30/+0x34; the two callers of the `surface -> MECHANICS block` helper
  (`FUN_140dae560`, `FUN_140da3720`) only read MECHANICS fields.
- Offset scans `min 3 0xc+0x30+0x34+0x8` (6534 functions) and `min 2 0x3c+0x3d+0x34+0x38`
  (2674 functions) match too many unrelated objects to isolate the consumer by offset.

Open: the body/collision contact handler that turns `friction`, `dynamicFrictionMax` and
`dynamicFrictionSpeed` into a contact force (function, force point, units, speed ramp).
The proven slowdown force path is unchanged and still the only proven force rule
(section 13.3): `F = -clamp((|v|-min)/(max-min),0,1) * slowdown * mass * v_hat` applied at
the contact point (torque `r x F` at `phys+0x340/0x350`).

### 15.2 Smoothed wheel fields `wheel+0x294..+0x2a0` (item 3): no reader found

- Address scan: `FindByOffsets min 2 0x294+0x298+0x29c+0x2a0` -> 236 functions.
- Wheel writers: `FUN_140730d30` (raw -> smoothed copies), `FUN_14073a070` (raw 0x2a4.. and
  depth 0x28c/0x290).
- Wheel readers among the 236: only `FUN_1404bee10` (takes a wheel via `FUN_1407317e0`, uses
  `0x294` as an int depth/comparison in the contact visual path, not a float copy field).
- Callers of the wheel getter `FUN_1407317e0` inside the 236: `FUN_1404bee10`, `FUN_140ad36f0`,
  `FUN_140b0a660`, `FUN_140da94c0`; the last three use thos
## 16. Pass 6: narrow pass on the three open items

Static analysis only. Private data stays off git: decoded records table in
`D:/dr2_tmep/tyre_records.tsv` (48 rows, 72 columns), helper scripts in `C:/Dev/ac_re/scratch/dr2/`.

### 16.1 Item 1 - MATERIAL friction consumer: still no force consumer; reader list is closed

Walk backward from the surface database (not by offset scan):

- The wrapper singleton `0x1420209e0` (vtable `0x141400a98`) holds the surface database and
  the default surface name `"TARM"` at `+0xf4`. Its resolver object `0x1415bb178` (vtable
  `0x141400a68`) has only lookup helpers: `FUN_140d9fcc0` (hash by name), `FUN_140d9fcf0`
  (handle -> entry), `FUN_140d9fd20` (reads dword `[entry+0x24]`; this is what the wheel path
  reads: `tyre_code`), `FUN_140f11700`, `FUN_140d9fd60`, `FUN_140d9fda0`.
- The surface record (same record for MECHANICS and MATERIAL) is read by only these callers:
  - `FUN_140df8240` - MATERIAL parser (fills `+8` restitution, `+0xc` friction, `+0x30`
    `dynamicFrictionMax`, `+0x34` `1/dynamicFrictionSpeed`, `+0x38` colour, `+0x3c/+0x3d` flags).
  - `FUN_1409bd0e0` / `FUN_140db6cc0` - inheritance copy (copy parent fields, no arithmetic).
  - `FUN_140db02d0` / `FUN_140db0a80` / `FUN_140db6e50` - registration/loaders.
  - `FUN_140b14e00` - name list / debug print.
  - `FUN_1404bd5f0` and `FUN_1404bd420` - surface-node bookkeeping (stores a node pointer
    at record `+0x38`, copies dwords from lookup `FUN_140baed40` at `+100`); no force.
  - `FUN_140df5f90` (by index), `FUN_140df5f40` (by hash), `FUN_140df6620` (count) - lookup
    helpers only.
- No function in this set turns `+0xc`, `+0x30` or `+0x34` into a force or a velocity. The
  only proven force rule on the wheel path is still the slowdown force (section 13.3).
- Verdict: in the shipped binary the three MATERIAL friction numbers are read only by the
  parser, the inheritance copy and name/debug code. Treat them as dead for vehicle motion.

### 16.2 Item 2 - tmep slot meanings

Table `D:/dr2_tmep/tyre_records.tsv`: `code, group, profile` (curve table index), `p3..p0x14`,
`p0x15`, 48 block floats `b0_0..b7_5`, and the two 24-float sets `setA24` (= blocks 0..3)
and `setB24` (= blocks 4..7).

Evaluator `FUN_1410872b0(db, sel, code, w, out)` output -> model slots at `wheel+0x324`
(decoded by `FUN_1407401d0`; constants from `FUN_140737930`). The solver is
`FUN_140760bd0` (NOT `140760240`); it reads the model slots as:

```
use  = min(use + m10 * dt * rate, 1)                  m10 = +0x34c
m    = |v| / (Fz * dt)   (state +0x30 = Fz)           Fz  = wheel load
Fc   = min(m^2 * m0 / (peak/2.2369)^2, m0)            m0  = +0x324, peak = m3
ramp = clamp((v_mph - m4)/(m5 - m4), 0, 1) * (m8-1) + 1   (m4..m7 = ramp mph, m8 = +0x348)
use  = min(use, ramp)
F    = Fc * pow(m, m9) * Fz * dt / dt_scale           m9  = +0x334
Fy   = lat_m / m * F * m2                             m2  = +0x32c
Fx   = lon_m / m * F * m1                             m1  = +0x328
```

| wheel slot | model | source in evaluator | proven meaning |
|---|---|---|---|
| `+0x324` | m0 | `(Q11*w + Q6*(1-w)) * rec[0x12]` | friction cap in solver (`*param_1`) |
| `+0x328` | m1 | C[0] (curve table 0 = 1.0 / 1 = 0.667) | longitudinal slip gain |
| `+0x32c` | m2 | C[1] (0.667 / 0.999) | lateral slip gain |
| `+0x330` | m3 | bezier(C[2],C[3],C[4]) = 20..22 | peak slip speed, mph |
| `+0x334` | m4 | C[5] = 0.63 | slip exponent (`pow(m, m9)`) |
| `+0x338..+0x344` | m5..m8 | C[6..9] = 0, 0, 1.0, 10 | fwd/rev ramp mph (start,mul) |
| `+0x348` | m9 | C[10] = 0.4 | ramp multiplier |
| `+0x34c` | m10 | C[11] = 0.1 | grip-use rate (`+0x350/0x354`: damage terms) |
| `+0x350` | m11 | C[12] = 0.4 | damage-2 split speed |
| `+0x354` | m12 | C[13] = 0.1 | damage-2 term |
| `+0x358` | m13 | C[14] = 1.0 | grip-use base |

So the 2x15 "curve tables" are the fixed model profile learned per car class (table index =
`rec[2]`, 1 or 2): gains, peak slip 20-22 mph, exponent 0.63, ramps, damage and grip-use.

Header outputs `wheel+0x2d8` (h0..h18) are simple products of `rec[k]` with the blended
factors `f18 = Q7*w + Q1*(1-w)`, `f27 = Q4*w + Q0*(1-w)`, `f26 = Q8*w + Q2*(1-w)`,
`f13 = Q5*(1-w)`, `f12 = Q6*(1-w)`, `f28 = Q3*(1-w)`, `f19 = Q9*w`, `f20 = Q11*w`,
`f25 = Q10*w`:
`h0 = rec[3]*f18`, `h5 = rec[5]*f18`, `h6 = sin(deg(rec[6]))*f26`,
`h9 = (f25+f28)*rec[0x13]`, `h10 = rec[0x15]`, `h11 = sin(deg(rec[10]))*f26`,
`h12 = rec[0xb]*f27`, `h15 = (f19+f13)*rec[0xc]`, `h16 = rec[0xd]*f27`; the rest are raw
`rec[4]`, `rec[7]`, `rec[8]`, `rec[0xe]`, `rec[0xf]`, `rec[0x10]`, `rec[0x11]`.
Example (TRMD, Tarmac High row, Tarmac Hard compound, w=0.5): h0 = 1.171, h10 = 1.5,
h12 = 1.44, h5 = 0.435. These sit next to the MATERIAL friction range (`h0` 1.17 tarmac,
0.41 gravel, 0.31 gravel wet), so h0 is the peak-friction figure, not m0.

8x6-float blocks - proven layout:
- identical for TRMD/TRMW (tarmac variant), identical for GRSD/GRSW/GVLD/GVLW/SNWL (gravel
  variant), identical `1.0` for ICET; so blocks encode surface-class shape, not tyre code;
- `s` (from `A[sel].x` and `rec[0x14]`) blends block `b` with `b+4` (condition low/high);
- `k = clamp(max(A[sel].x, D[sel].float),0,1)` blends `b` with `b+2` (grip-level/compound);
- `w` (0..1 per-wheel condition value) then mixes the resulting `Q[0..5]` / `Q[6..11]`
  into `f18/f26/f27/f13/f12/f28/f19/f20/f25`.
- No one of the 8 blocks is a "load sensitivity" block. Load enters only in the solver
  (`state+0x30` = Fz, `m = |v|/(Fz*dt)`) and in the condition row z value
  (`wheel+0x2d0` = `A[row]+0x14` read by `FUN_141086fc0`, vtable+0x60: 2943 = 300 kg*9.81 for
  rally rows, 981 = 100 kg*9.81 for CrossKart). Treat the blocks as friction-shape modifiers.
- `rec[6]` and `rec[10]` are angles in degrees used only as `sin(deg)`: h6 and h11. Their
  names are not proven (candidates: steering/camber-like correction); in group 0 `rec[10]`
  is 18.5 for TRMD/ICET and 14.3..24.2 for the rest, `rec[6]` is 0 for TRMD and 0.1..1.0
  elsewhere.
- Unresolved: `rec[0x12]` is 0.0 for TRMD/TRMW/ICET. With the solver above that makes m0 = 0
  and the force zero for dry tarmac. Either those tyres take another group/record path or one
  of the two offsets is off by one field; do not copy m0 as a peak-mu value until this is closed.

### 16.3 Item 3 - where the 3 selection bytes come from

- `FUN_140742180(wheel+0x2c0, &entry)` is the writer: it stores the 8-byte entry from
  `*FUN_1407345f0(phys+0x4d0, wheelIndex)` into `wheel+0x2c8` (bytes 0,1,2 = group, condition
  row, compound) and stores `FUN_141086fc0(db, entry)` (vtable+0x60: reads byte 1 = condition
  row, returns `A[row]+0x14`, 2943 or 981) at `wheel+0x2d0`.
- `FUN_140748920(car)` (called from `FUN_140731170` update) loops 4 wheels: sets the selection
  from the per-wheel setup entry, then calls `FUN_1407307f0(wheel, &0)` (a zero handle ->
  default tyre params) until the surface raycast fills the real handle.
- `FUN_1407307f0(wheel, handle_ptr)` reads the surface record through the resolver
  (`FUN_140d9fd20` -> dword at `[entry+0x24]` = `tyre_code`), then calls
  `FUN_140741f10(wheel+0x2c0, &tyre_code)`; that calls the evaluator through the controller
  vtable slot `+0x68` (`FUN_1410872b0`) with `sel = *(wheel+0x2c8)`, `code = tyre_code`,
  `w = FUN_140732420(car, 9, wheelIndex)` (per-wheel normalised condition, 0..1).
- `FUN_141087150(db, sel, &code, &cond)` (vtable+0x40) fills the condition byte and compound
  byte from codes: it matches the compound code against the D table (byte += index+1) and the
  condition code plus compound category against the A-row table; byte 0 stays from the input.
- Defaults: `sel==0` or condition byte 0 -> evaluator returns 0; group byte out of 1..6 ->
  fallback to the compound category; zero tyre code -> `FUN_140741df0` defaults; wrapper
  default surface name `"TARM"`; MATERIAL default friction 0.4. In the shipped data the
  compound table maps Tarmac Hard/Medium/Soft to category 0 and Gravel to category 2, which is
  how a car lands on TRMD vs GRSD: `tyre_code` comes from the surface record the raycast hit,
  the compound/condition bytes come from the per-wheel setup entry (`phys+0x4d0`).
- Not traced: the writer of the per-wheel entries at `phys+0x4d0` (the player's tyre setup),
  so "what the player sets" is still open.

### 16.4 What this means for Oct

- Safe as a ratio reference (relative shape, scaled to DriftCore's own grip):
  - base peak friction ratios `p3` (group 0): TRMD 1.5, TRMW 0.892, GRSD 0.594, GRSW 0.451,
    GVLD 0.528, GVLW 0.427, ICET 0.45, SNWL 0.347; wet/dry is ~0.6-0.8 inside one surface;
  - the slip-curve shape: peak slip 20-22 mph, exponent 0.63, long/lat gain pair
    (1.0/0.667 dry profile, 0.667/0.999 wet profile), ramp 0..10 mph x1.0 moving to x0.4;
  - the condition rows' `x` values (Low 0, Mid 0.55, MidHigh 0.8/0.86, High 1.0) as a
    relative "surface grip level" scale.
- Do NOT copy: absolute DR2 friction / mu / h0 values (1.17 tarmac, 0.41 gravel), the solver
  forces, `Fz` (2943/981), `m0` (and `rec[0x12]`, unresolved), damage/grip-use slots
  `m10..m13`, or the 8x6-float block values - they are DR2's own balance and would move
  DriftCore's drift numbers if applied.
- No DriftCore code change this pass: nothing proven here adds a rule that leaves the drift
  numbers unchanged.
## 17. Pass 7: the m0 / rec[0x12] question, and the per-wheel selection writer

Static analysis only. Private helpers: `C:/Dev/ac_re/scratch/dr2/tmep_m0.py`, decompiles in
`C:/Dev/ac_re/decomp_dr2/{phys4,tmep4}`.

### 17.1 m0: no mapping skew; the zero is in the data

Checks done on the shipped `dirtrally2.exe` and `tyre_compounds.tmep`:

1. Blob write (`FUN_1410872b0`): 34 dwords. `d0` = record id (skipped by the decoder), the header
   is `d1..d19` and the model is `d20..d33`:
   `d20 = (Q10*w + Q4*(1-w)) * rec[0x12]`, `d21/d22` = curve C[0]/C[1] (slip gains),
   `d23` = bezier(C[2..4]) (peak slip), `d24..d33` = C[5..14].
2. Decoder `FUN_1407401d0`: header `out[0..18]` = `d3, d1, d2, d4..d19`; calls
   `FUN_14073ff50(out + 19, blob + 0x50)` -> model starts at `out[19]` = `d20`.
   `FUN_140741f10` writes `out[0..32]` to `wheel+0x2d8..wheel+0x358`, so `wheel+0x324` = `out[19]`
   = `d20`. The multiply constants match as inverses: A(-0x2212eaa3) <-> -0x6902190b,
   B(0x32e48e6f) <-> -0x63d56f71, C(-0x3891f24f) <-> 0x797c1b51, D(0x13ab44f3) <-> -0x272c8bc5.
3. Solver `FUN_140760bd0` (called from `FUN_140737930` line 413 with `&local_188`):
   `fVar5 = *param_1`; `if (*param_1 <= 0.0) return` (forces stay 0); otherwise the peak force is
   capped at `*param_1`: `Fc = min(m^2 * m0 / (peak/2.2369)^2, m0)`.
4. Loader `FUN_141087e20` writes `rec[0x12]` from the 16th float of the record, unconditionally for
   version 10. In the shipped file that float is `0.0` for every group of TRMD, TRMW and ICET, and
   `0.63 / 0.403 / 0.315 / 0.362 / 0.47` for GRSD / GRSW / GVLD / GVLW / SNWL (group 0).
5. These codes do reach the evaluator: `surface_materials.json` shows `TRM_` = "TARMAC PHYSICS BASE"
   with `tyre_code` TRMD, `TRW_` = TRMW, `ICE_` = ICET, `GRAVEL ...` = GRSD/GVLD, and the solver call
   is not branched by surface in `FUN_140737930` (only by `wheel+0xb0` = surface handle != 0).

So neither skew nor a different call path: `m0 = rec[0x12] * blended block weight` and the weight is
1.0 at w = 0.5, k = 1. Corrected numbers (group 0, matching condition row and compound, w = 0.5):

| code | rec[0x12] = m0 | h0 (header friction term) |
|---|---|---|
| TRMD | 0.000 | 1.208 |
| TRMW | 0.000 | 0.743 |
| GRSD | 0.630 | 0.431 |
| GRSW | 0.403 | 0.327 |
| GVLD | 0.315 | 0.383 |
| ICET | 0.000 | 0.450 |
| SNWL | 0.470 | 0.267 |

Consequence: with the shipped data the tmep solver gives zero force for TRMD, TRMW and ICET wheels
(`m0 = 0` hits the early return), while it is non-zero for the loose surfaces. The dry/wet tarmac and
ice force therefore cannot come from `m0`. Header `h0 = f18 * rec[3]` is the friction-like number
there (1.21 tarmac, 0.45 ice) but `FUN_140737930` does not read `wheel+0x2d8..0x320` (only the model
at `+0x324..+0x358`). Open: the code that uses the header (or another tmep field) for tarmac/ice
force. `m0` must not be used as peak mu.

### 17.2 The per-wheel entries at `phys+0x4d0`: writer and inputs

- State block base = `phys+0x4d0`. Its 4 wheel entries are 8-byte qwords at base+`0xc20` (wheel 2),
  `+0xc28` (wheel 3), `+0xc30` (wheel 0), `+0xc38` (wheel 1); `FUN_1407345f0(base, wheel)` maps
  wheel -> pointer. The AVTyreDatabase pointer sits at base+`0xc08`.
- Filled by `FUN_140733e90(dest=base, src=setup+0x18, setup, ...)`, called from
  `FUN_140734e60` <- `FUN_140734840` <- `FUN_140749c80`. `FUN_140749c80` runs only when the setup
  object `*(phys+0x1120)` changes (`+0xe8` version field differs from cached `phys+0x4c0`), so the
  entries are rebuilt on car/tyre setup change, not per frame.
- How each entry is built:
  - byte 1 (condition row) = `FUN_141087d20(db, qword_ptr, out)`: compares the per-wheel surface
    qword at base+`0x4e8/0x4f0/0x520/0x528` against the 13 A-row name hashes; match -> byte1 =
    row + 1 (A rows = "Rally Tarmac High", "Rally Gravel High", ...).
  - `FUN_141087080` (vtable+0x48) reads the row back.
  - `FUN_141087150(db, entry, code, &setup_qword)` (vtable+0x40) fills byte 0 (group) and byte 2
    (compound): compound = D table match, group = byte from the (surface code, compound category)
    table at db+`0x90`; byte 1 stays.
  - `FUN_140742180` then stores the qword in `wheel+0x2c8` and `wheel+0x2d0` = A[row].z (2943 or
    981 N).
- Setup input: the car setup object `*(phys+0x1120)`: its fields at `+0x18` (qwords `+0..+0x10`,
  bytes `+0x18..+0x25`) are copied to base+`0xc10..0xc1c`; `+0xe8` is the change counter. This is
  the car/tyre setup data, not the surface.
- It cannot override the surface `tyre_code`: `tyre_code` is read only from the hit surface record
  (`FUN_1407307f0`: `FUN_140d9fd20` = dword at surface + 0x24, then `FUN_140741f10`). The setup only
  sets condition row, compound and group bytes. When a wheel has no surface handle yet, `7307f0`
  passes code 0 -> `FUN_140741df0` defaults.

### 17.3 DriftCore use sheet

Only relative numbers, used as ratios against DriftCore's own base (never as absolute values):

| DR2 proven number | value | where in DriftCore (`include/drift/Tire.h`) |
|---|---|---|
| tarmac grip `h0` (header `wheel+0x2d8`, section 18) | TRMD 1.208, TRMW 0.743, GRSD 0.431, GRSW 0.327, GVLD 0.383, ICET 0.450, SNWL 0.267; tarmac / gravel = 2.80 | scale `mu_lat` / `mu_long` per surface, keeping the car's dry-tarmac value |
| surface grip ratio `p3` (group 0) | TRMD 1.5, TRMW 0.892, GRSD 0.594, GRSW 0.451, GVLD 0.528, GVLW 0.427, ICET 0.45, SNWL 0.347; tarmac / gravel = 2.53 | same ratio as a cross-check (`mu` per surface) |
| slip-curve shape | peak slip 20-22 mph, exponent 0.63 | `peak_slip_angle`, `peak_slip_ratio` (peak position) and `tail` (falloff past peak) |
| long / lat gain pair | dry 1.0 / 0.667; wet 0.667 / 0.999 | ratio `mu_long : mu_lat` (tyre anisotropy) |
| speed ramp | 0..10 mph, x1.0 moving to x0.4 | shape of the low-speed grip fade (rubber friction `fric_v_peak` / width) |
| condition row `x` | Low 0, Mid 0.55, MidHigh 0.8 / 0.86, High 1.0 | relative surface grip level scale for track surface tags |

Do not copy: the absolute DR2 force law and units (the `FUN_1407412e0` brush formulas, `Fz`
2943 / 981 N, solver forces), `m0` (zero for tarmac and ice: it is the loose-surface extra term,
not peak mu), damage/grip-use slots `m10..m13`, and the 8x6 block floats. Use the numbers above
only as ratios against DriftCore's own base; the absolute DR2 values belong to DR2's balance and
would move DriftCore's drift numbers.

No DriftCore code change this pass.

## 18. Pass 8: the header reader - the term that grips tarmac

### 18.1 Readers of `wheel+0x2d8..+0x320` (header h0..h18)

The header is the tyre sub-object at `wheel+0x2c0`: `h_i` is at `wheel+0x2d8 + 4*i` (h0 = friction,
h2 = rolling term, h3/h7/h8 = curve factors). Functions that read it:

- `FUN_1407410f0(wheel+0x2c0, out, ...)` copies the whole header h0..h18 and model m0..m13 into a
  local struct and calls `FUN_1407412e0`; it stores 4 floats at `wheel+0x3f8..0x404`. Only caller:
  `FUN_140737930`. `FUN_1407412e0` is a slip-force model: it reads `h0` as its friction limit
  (`if (h0 <= 0.01) -> zero force`), the slip `param_2[0x24] / (Fz * load)`, the slip angle
  (`atan(param_2[0x27])`), Fz `param_2[0x26]`, and the curve values h5/h6/h10/h14..h18. Result:
  lateral and longitudinal tyre force.
- `FUN_140737930` itself reads `+0x2e4` (h3), `+0x2f4` (h7), `+0x2f8` (h8) at lines 289-296:
  `factor = 1 + h8*h3 / pow(max(1, slip^2), h7)`, used to scale the two forces returned by
  `FUN_1407410f0`. For tarmac h8 = 0, so the factor is 1. For gravel h8 = 0.5, h3 = 1.0, h7 = 0.3
  (factor up to 1.5). Result: tyre force.
- `FUN_1407410f0` is also the only caller path for `FUN_1407412e0`; both are called only from
  `FUN_140737930`. `FUN_140741dd0(wheel+0x2c0)` reads `+0x20` (h2, 0.008 tarmac, 0.015 gravel,
  0.024 snow) = rolling-resistance term in the longitudinal force (line 508 of `FUN_140737930`).
- No other reader of the header was found: the other hits on `0x2d8..0x320` in the tree
  (`FUN_14073a070`, `FUN_140748a40`, `FUN_140739700`, `FUN_140750770`, `FUN_1407658c0`,
  `FUN_14073be80`, `FUN_14073e0c0`, `FUN_14074d190`, `FUN_140749190`, `FUN_140741ae0`) use the
  same offsets on other objects (phys, bodies, contact spheres), not on `wheel+0x2c0`.

### 18.2 How the solver path uses the header

- `FUN_140760bd0` (solver) reads grip only from `+0x324` (m0). It does not read any header field.
- The header reaches the force path through `FUN_140737930`: line 285 calls `FUN_1407410f0`
  (header model, h0), the result is scaled by h7/h8/h3 and used as wheel force; then line 413
  calls the solver `FUN_140760bd0` as an extra term (`fVar16 = slip * solver_force`). On loose
  surfaces both terms are non-zero; on tarmac/ice the solver term is zero (m0 = 0) and the header
  model alone carries the force.

### 18.3 What this means for tarmac grip

- Tarmac and ice grip come from the header slot `h0 = out[0] = f18 * rec[3]` at `wheel+0x2d8`
  (slot 0 of the tmep header), computed by `FUN_1410872b0` and read by `FUN_1407410f0` ->
  `FUN_1407412e0`.
- Pinned values (group 0, matching condition row and compound, w = 0.5):

| code | h0 (grip) | h0 / TRMD |
|---|---|---|
| TRMD (tarmac dry) | 1.208 | 1.00 |
| TRMW (tarmac wet) | 0.743 | 0.62 |
| GRSD (gravel dry) | 0.431 | 0.36 |
| GRSW (gravel wet) | 0.327 | 0.27 |
| GVLD (low grip dry) | 0.383 | 0.32 |
| ICET (ice) | 0.450 | 0.37 |
| SNWL (snow) | 0.267 | 0.22 |

- Tarmac / gravel ratio: 1.208 / 0.431 = 2.80 (the `p3` ratio 1.5 / 0.594 = 2.53 agrees).
- h0 range with the per-wheel blend w: `f18` moves between 0.75 and 0.86 (tarmac), so TRMD h0 is
  1.125..1.290; at w = 0.5 it is 1.208.
- The m0 warning from section 17 is resolved: m0 is the loose-surface solver cap, not peak mu.
  The grip number for tarmac is h0 = 1.208 and for ice is h0 = 0.450.

See also: `docs/driftcore-vs-dr2-tyre-gap.md` (gap list against DriftCore's tyre model, read-only).
