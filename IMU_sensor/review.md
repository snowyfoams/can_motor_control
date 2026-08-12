# IMU Frame Calibration — Review (Phase 0)

Date: 2026-07-22 · Sensor: FDI DETA10 AHRS @ `/dev/fdilink_imu` · Adapter: `imu_dog.py`

This note explains **why the dog frame and the IMU frame disagree even though
the PCB is mounted straight**, how the calibration works, and where we stand.

---

## 1. The two frames

Both frames share the same X axis (nose direction). They differ **only in the
convention chosen for Y and Z** — not in how the PCB is physically mounted.

```
        IMU sensor frame (NED)              DOG / trunk frame (FLU)
        aerospace convention                dog5.xml / MuJoCo convention

              X (nose)                            Z (up)   X (nose)
             /                                       |     /
            /                                        |    /
           +----------- Y (right)      Y (left) -----+---/
           |
           |
           Z (down)

        "North-East-Down"                  "Forward-Left-Up"
```

- **IMU industry standard is NED**: X forward, Y right, Z *down*. At rest the
  accelerometer reads (0, 0, −9.81) because +Z points into the ground.
- **Robotics / MuJoCo / ROS standard is FLU**: X forward, Y *left*, Z *up*.
  Proof from our own model, `dog5.xml`: `hip_FL` is at `pos="0.2205 0.06 0"`
  — the front-**left** leg has **+Y**, and the trunk sits at z = +0.089
  *above* the floor. All foot targets and the leveling law live in this frame.

FLU is exactly NED rotated **180° about X** (Y right→left, Z down→up). That
was the "180° of x-axis" from the start — it is a *frame-convention*
difference, not a tilted or flipped PCB.

### Why the transform is NOT "add 180° to roll"

A physical flip of the board would add 180° to the roll *reading*. But here
nothing physical is flipped — instead, **both** the body axes **and** the
world axes are relabeled (NED world → z-up world). Relabeling both sides is a
*conjugation*, and for Euler angles it works out to:

| Quantity | NED sensor | → DOG (FLU) | Reason |
|---|---|---|---|
| roll  | φ | **φ**  | X axis is shared |
| pitch | θ | **−θ** | Y axis negated |
| yaw   | ψ | **−ψ** | Z axis negated |
| body rates | (wx, wy, wz) | (wx, **−wy**, **−wz**) | vector remap |

First attempt (`roll+180°`) treated it as a physical flip → flat dog read
−177°. Second attempt (identity) got flat right but would have had pitch/yaw
signs wrong against the model. The conjugation above is the correct one and
is what `sensor_to_dog()` in `imu_dog.py` now implements.

### Sign conventions in the DOG frame (right-hand rule in FLU)

```
roll  > 0  →  RIGHT side down      (rotation about +X carries Y_left toward Z_up)
pitch > 0  →  nose DOWN            (rotation about +Y_left carries Z_up toward X_nose)
yaw   > 0  →  nose swings LEFT     (CCW seen from above)
```

Note `+pitch = nose DOWN` — opposite of the aerospace habit. It looks odd
but it is what the model's axes dictate, and consistency with `dog5.xml` is
what matters for the leveling law `dz_leg = k·(x_leg·θ − y_leg·φ)`.

### Why yaw is not 0 when the dog "faces forward" (but MuJoCo's is)

Roll/pitch and yaw do **not** share the same zero reference:

- **Roll/pitch zero = gravity.** The accelerometer feels which way *down*
  is, so 0 has absolute physical meaning: level. Every IMU agrees on it.
- **Yaw has no gravity reference** — gravity is parallel to the yaw axis, so
  rotating about Z is invisible to the accelerometer. The DETA10 falls back
  on its magnetometer: **yaw = 0 means the nose points at magnetic north.**
  Our reading of ≈ −172° is a compass bearing (facing ~south), not
  "rotation since startup".
- **MuJoCo's yaw = 0** is relative to the world frame *we* defined when
  placing the trunk in `dog5.xml`. There is no north in simulation; the two
  zeros only agree if deliberately aligned.

To get a hardware yaw that starts at 0 like MuJoCo, it must be **relative**:
subtract the heading at a reference moment. Two candidates:

| Method | Zero | Weakness |
|---|---|---|
| mag heading − initial heading | startup pose | inherits magnetometer corruption — motors make it swing |
| integrate gyro `wz` from startup | startup pose | clean & motor-immune, but drifts a few °/min |

Only the gyro-integration version is worth building here, and only when
heading is actually needed (crawl steering, Phase 3). For leveling, yaw is
irrelevant — the adapter shows raw compass bearing tagged `(mag!)` and no
control code consumes it.

---

## 2. How the calibration works — two independent layers

**Layer 1 — frame transform (fixed math, no numbers to tune).**
The NED→FLU conjugation in the table above. Verified behaviorally with
`imu_frame_test.py`: tilt the dog in body-defined directions and check the
right number moves with the right sign. *You never need to know the PCB
orientation — the hand-rotation test fingerprints it.*

**Layer 2 — mounting offsets (measured numbers).**
The PCB is not mounted *perfectly* flat, so with the dog level the transform
still outputs a small residual (~+1.6…+2.5° roll). Procedure:

1. Dog flat on a level floor, still.
2. `z` in `imu_frame_test.py` → averages 1 s of dog-frame roll/pitch
   (circular mean, safe at the ±180° wrap) → stores as offsets.
3. `s` → persists to `imu_calib.json`; every future `ImuDog()` auto-loads it.

Offsets are subtracted *after* the frame transform, so they are small numbers
in the dog frame. Yaw gets **no** offset (magnetometer heading has no
meaningful zero here).

---

## 3. Current results

| Check | Result |
|---|---|
| udev rule / stable port | ✅ `/dev/fdilink_imu` |
| Stream rate | ✅ ~200 Hz sustained |
| CRC errors | ✅ 0 |
| Staleness | ✅ ~0.2 ms typical packet age |
| Frame transform | ✅ **sign test passed** (all 4 hand-rotation moves) |
| Flat residual (raw) | roll ≈ **+1.6…+2.5°**, pitch ≈ **−1.1…+0.1°** — mounting error, absorbed by Layer 2 |
| Mounting offsets | ✅ captured & saved to `imu_calib.json`: roll **+0.62°**, pitch **+0.18°**; flat dog now reads +0.02/+0.01 |
| Yaw | shown as `(mag!)` — magnetometer, **untrusted** near 12 motors + steel frame; yaw *rate* (gyro) is inertial and OK |
| Noise under power | ✅ measured for free during the Phase 1 stand (§4): ~0.01–0.03° jitter at HOLD, all motors loaded — 10 Hz LPF is ample |

Live sample at time of writing (dog roughly flat, motors off):

```
dog: roll +1.59  pitch −1.07  yaw −172.2(mag)
raw: roll +1.59  pitch +1.07  head +172.2      196 Hz  crc 0
```

(The flat residual drifted between sessions — +2.5° earlier, +1.6° now —
worth watching: if it moves with temperature or repositioning, re-zero with
`z` before each session rather than trusting a stale calib file.)

---

## 4. Phase 1 results — first observed stand (2026-07-22)

Full CROUCH → STAND → HOLD → PARK cycle with the `[imu]` status row in
`stand_dog5_inplace_hw.py` (display only). Offsets were still zero.

| Stage | roll (dog FLU) | pitch | Notes |
|---|---|---|---|
| CROUCH on floor | +0.36° | +0.10° | baseline ≈ mounting error (floor is level; the +2.5° bench value was likely an unlevel bench) |
| STAND ramp | +0.35 → **−4.45°** | ~−0.3° | body rolls left-side-down while rising |
| HOLD first ~15 s | −4.45 → −0.84° | −0.2° | support trim slowly recovers |
| HOLD settled | **−0.66°** | −0.19° | "level" stand is really ~1.0° left-side-down vs baseline |

Key findings:

1. **Independent sign validation**: during STAND, `sag_mm` showed the left
   legs (FL/RL) sagging 12–18 mm vs 2–11 mm on the right → left side
   physically drops → IMU reads negative roll. Frame convention confirmed
   by the leg-height path, not just hand-tilting.
2. **Why the residual tilt survives**: the existing z-trim recovered the
   roll from −4.45° to −0.66° (trim_N +5.1 N on FL/RL, near its 6 N clamp)
   and then stalled — 0.66° of roll is only ~1.3 mm of per-leg height error
   at half-track 0.1125 m, *below the trim's 2 mm deadband*. The
   height-based trim is geometrically blind under ~1° of roll. This is
   exactly the gap the Phase 2 IMU trim (0.5° deadband) closes, and it can
   also act during the ramp instead of 15 s after it.
3. **Noise under power is negligible** (as the user predicted): at HOLD
   with all 12 motors loaded, consecutive 0.5 s readings jitter
   ~0.01–0.03°. Yaw wandered only ~0.6° with motor currents. A mild LPF
   (~10 Hz) is more than sufficient.
4. **Stream health during control**: packet age 0–28 ms all run (stale
   threshold 50 ms), no dropouts, no interference with the 250 Hz loop.

---

## 5. Phase 2 — closed-loop leveling (implemented, offline-validated)

`--imu-level` on `stand_dog5_inplace_hw.py` (default OFF = display only):

- `update_posture_trim`: integrates the geometric leveling error
  `dz_leg = −x_leg·θ + y_leg·φ` (dog FLU, rad) at **Ki 0.25/s**,
  **zero-mean** across legs, **clamp ±12 mm**/foot, tilt LPF 10 Hz.
- Same lifecycle as the support trim: reset in CROUCH/STAND, integrate in
  WAIT_STAND/HOLD, freeze in HOLD_SAG/PARK; applied to foot targets on the
  shared progress ramp, so it fades to nothing through PARK.
- **Deadband 0.2°** (plan said 0.5° — but the integrator stops *at* the
  deadband edge, making it the guaranteed residual; measured noise 0.03°
  keeps 0.2° a 7× margin). Simulated: −1.0° roll → −0.2° in ~6 s with
  ±1.6 mm trims.
- **Stale watchdog**: IMU data older than 50 ms freezes the trim + warns.
- **Tip-over abort**: |roll| or |pitch| > 25° for 3 consecutive fresh
  samples → graceful abort. Armed whenever the IMU streams, even without
  `--imu-level`.
- Status: `lvl_mm=(FL,FR,RL,RR)` appears on the `[legs]` line.
- Offline self-test extended (signs, zero-mean, deadband, clamp, freeze,
  stale-freeze, progress-fade) — passes; `manual_swing_hw.py` self-test
  unaffected.

Hardware ladder:

1. ✅ Normal stand with `--imu-level` — **passed 2026-07-22** (first
   closed-loop leveling on hardware).
2. ⬜ Thin plank under two feet (known tilt, watch it level).
3. ⬜ Push a corner down gently (watch recovery).
4. ⬜ After the full ladder: consider making leveling default-on.

---

## 6. Phase 3 — crawl integration (implemented, offline-validated)

`crawl_dog5_hw.py` now opens the IMU automatically (`--no-imu` to skip):

- **Display**: `rp=(roll,pitch)` on the 2 Hz `[legs]` line, ` STALE` tag.
- **Tip-over abort** (run stop): |roll| or |pitch| > 25° for 3 consecutive
  fresh samples → `stop_reason` → soft stop, with the gait context
  prefixed. Same thresholds as the stand script.
- **Lean watch** (step abort, the "roll feedback" of the plan): during
  LIFT/SWING (3-leg support) the attitude at liftoff is baselined; a
  measured tilt *change* > **6°** for 3 consecutive fresh samples calls the
  planner's `_begin_abort` — the same graceful reload + recenter path as
  the drag watch, **not** a run stop. Rationale: the encoder-based support
  triangle assumes rigid geometry, but Phase 1 proved the body tilts well
  beyond it (~1° sag, ~4° transients); the IMU sees the real lean toward
  the airborne corner.
- **Unload verification deliberately left to the tau gate**: the plan's
  original "roll closes the weight-shift loop" idea predates the
  measured-load UNLOAD gate + force-feedback extra shift, which measure
  foot load *directly*. Roll would be a redundant, indirect proxy there.
- **Rate damping deferred**: no oscillation observed anywhere in Phase 1/2
  data — nothing to damp, nothing to tune against. Revisit if HOLD or
  crawl ever shows body oscillation.
- Crawl offline self-test passes unchanged.

---

## 7. Files

| File | Role |
|---|---|
| `imu_dog.py` | Adapter: DETA10 → dog-FLU roll/pitch(/yaw), offsets, staleness check |
| `imu_frame_test.py` | Interactive sign test + offset capture (`z`/`c`/`s`/`q`) |
| `imu_calib.json` | Persisted mounting offsets (roll +0.62°, pitch +0.18°, saved 2026-07-22) |
| `plan.md` | Phased project plan (this note closes most of Phase 0) |
