# IMU Posture Correction Plan (DOG5)

Use the FDI DETA10 AHRS (mounted in the trunk) to correct body posture, starting
with leveling during stand, later extending to the crawl gait.

## What we have

- **IMU**: FDI DETA10 AHRS over USB serial (`fdilink_imu` library at
  `~/Documents/IMU_sensor`). Background reader thread; `latest_ahrs()` returns
  roll/pitch/heading + angular rates, non-blocking — a good fit for the 250 Hz
  control loop.
  - Frame is **NED**: X fwd, Y right, Z down.
  - Roll/pitch (accel+gyro fusion) are trustworthy.
  - **Yaw is NOT usable**: magnetometer sits next to 12 motors + a steel frame.
    Plan around roll/pitch only.
- **Controller**: `dog_stand_compliance_control/dog5_description/stand_dog5_inplace_hw.py`
  commands per-leg foot targets in the **trunk frame** and already has the right
  hook: the slow per-leg `z_trim` integrator (`update_support_trim`) with
  reset/freeze/integrate lifecycle, deadband, and clamps.

## Core idea

Body tilt (roll φ, pitch θ) → per-leg vertical correction in the trunk frame:

```
dz_leg = k · ( x_leg·θ  −  y_leg·φ )      # signs verified in Phase 0
```

If the nose is down, push the front feet down (extend the front legs). Applied
**slowly, as a trim on foot targets** — not a fast torque loop — so it composes
with the existing Cartesian force controller and inherits its safety machinery.

---

## Phase 0 — Trust the sensor (motors off, ~1 session)

1. **Enumerate & stream**
   - Install the udev rule → stable `/dev/fdilink_imu` path.
   - Run `examples/print_stream.py`; confirm `rate_hz` is healthy and
     `crc_error_count` stays 0.
2. **Frame & sign calibration** (the step everyone skips and regrets)
   - Dog flat on a level floor → record resting roll/pitch = **mounting offsets**.
   - Tilt nose-down by hand → note pitch sign. Right-side-down → note roll sign.
   - Map IMU NED axes to the trunk/kinematics frame.
   - Write a small adapter `imu_dog.py`: wraps `DETA10`, subtracts mounting
     offsets, outputs roll/pitch **in the dog frame**, exposes a staleness check
     (`timestamp_us` age).
3. **Noise under power**
   - Arm the motors in a static hold; log roll/pitch for ~1 min.
   - Quantify vibration noise → pick a low-pass filter constant.

## Phase 1 — Observe only (zero risk)

4. **Standalone logger during a normal stand**
   - IMU is a separate USB device — no CAN conflict — so run a logger alongside
     the existing stand script, unmodified.
   - Answers a real open question: *how tilted is the dog when it "stands
     level"?* The suspected zero-offset issue (airborne foot at symmetric pose)
     should appear as a measurable static roll/pitch.
5. **Display-only integration**
   - `latest_ahrs()` in the 250 Hz loop of `stand_dog5_inplace_hw.py`;
     roll/pitch on the status line next to `fz_N`. No control action yet.

## Phase 2 — Closed-loop leveling in stand

6. **Posture trim integrator** alongside `update_support_trim`, same lifecycle
   (reset in CROUCH, integrate in WAIT_STAND/HOLD, freeze in HOLD_SAG/PARK):
   - deadband ~0.5°
   - clamp ~±10–15 mm per foot
   - zero-mean across legs (levels the body without changing average height)
   - **stale-IMU watchdog**: data older than ~50 ms → freeze trim + warn
   - **tip-over abort**: |roll| or |pitch| > ~25° → graceful abort
     (free fall-detection — worth having regardless)
7. **Offline self-test**
   - Extend `offline_self_test` with synthetic tilts → assert trim signs,
     clamps, zero-mean.
8. **Hardware ladder**
   - Low stand height first.
   - Thin plank under two feet (known tilt) → watch it level.
   - Push a corner down → watch recovery.

## Phase 3 — Later extensions

- **Rate damping**: `angular_rates` → kd on roll/pitch rate to damp body
  oscillation.
- **Crawl integration**: tip-over abort in `crawl_dog5_hw.py` first (cheap),
  then roll feedback to close the lateral weight-shift loop — complements the
  measured-load-driven shift already in the gait.
- **Yaw**: skip until the magnetometer is calibrated away from the frame (or
  heading is fused from another source).

---

## Design decisions (baked in)

| Decision | Rationale |
|---|---|
| Trim on foot targets, not torque feedback | Composes with existing Cartesian force controller; inherits clamps, ramps, abort paths |
| Slow integrator + deadband + clamp | Can never fold a leg or fight the force loop |
| Roll/pitch only, no yaw | Magnetometer unusable near motors/frame |
| Stand first, crawl later | Static leveling is testable on a plank; gait feedback builds on it |
