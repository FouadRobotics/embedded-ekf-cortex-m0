# Embedded EKF on a Cortex-M0+

A **5-state Extended Kalman Filter** with **Madgwick MARG orientation** and **Ackermann kinematics**, running on a single Arduino Nano RP2040 Connect. The architecture mirrors [`robot_localization`](http://wiki.ros.org/robot_localization) — Madgwick produces a fused yaw, the EKF consumes it as a measurement, and five `robot_localization`-style robustness features sit on top. Hand-derived sparse Jacobian, no matrix library, no OS.

## State

```
x = [px, py, θ, v, a]ᵀ
```

No gyro-bias state — Madgwick handles it internally. Acceleration is a *state* (with IMU forward accel as a measurement of it), not a control input.

## How it works

- **Core 1**: LSM6DSOX @ 416 Hz on DRDY interrupt, QMC5883P @ ~104 Hz. Publishes raw bursts through inter-core double buffers.
- **Core 0**, per IMU sample:
  1. `imu_decode` → vehicle frame (FLU)
  2. `madgwick_update_marg` (or `_imu` if no fresh mag) → quaternion → yaw
  3. Subtract Madgwick's gravity vector from raw `ax` → motion-only forward accel
  4. `EKF.predict(δ, dt)` — Ackermann, with steering δ from a global the motor controller writes
  5. `EKF.update_velocity(v_enc)` from sliding-window encoder
  6. `EKF.update_heading(yaw_madgwick)` with optional differential mode
  7. `EKF.update_acceleration(motion_ax)`
  8. Publish pose snapshot

The whole pipeline runs in ~50 µs per IMU sample — 98% headroom against the 2.4 ms IMU period.

## Five features lifted from `robot_localization`

| Feature | Where | Toggle |
|---|---|---|
| Dynamic process-noise scaling with `|v|` | `EKF::predict` | `DYNAMIC_Q_GAIN` (set 0 to disable) |
| Mahalanobis innovation gating | `scalar_update` | `MAHA_GATE_SQ` (set huge to disable) |
| Differential heading mode | top of `on_imu_sample` | `DIFFERENTIAL_YAW_MODE` |
| Per-sensor staleness flags | end of `on_imu_sample` | `SENSOR_TIMEOUT_S` |
| Acceleration as a measurement | state `a` + `update_acceleration` | `EKF_R_A` controls trust |

## Build & run

1. Install the [earlephilhower arduino-pico](https://github.com/earlephilhower/arduino-pico) core.
2. Open `embedded_ekf_full/embedded_ekf_full.ino`. Select Arduino Nano RP2040 Connect.
3. **Paste mag calibration constants** from [`mag-calibrate`](https://github.com/FouadRobotics/mag-calibrate) into `config.h`.
4. Flash. Open Serial Monitor at **921600**. CSV at 5 Hz:

```
t_us, px, py, theta, v, a, mw_yaw, delta, imu_n, enc_n, who, az, stale_e, stale_m, rej_v, rej_y, rej_a
```

`rej_*` are the Mahalanobis rejection counters per sensor — if they climb during driving, that sensor's `R` or your `MAHA_GATE_SQ` is mis-tuned.

## Tune (`config.h`)

| Group | Constant | What it does |
|---|---|---|
| Madgwick | `MADGWICK_BETA` | Gradient-descent gain. 0.04 smooth, 0.1 default, 0.2 snappy. |
| | `MADGWICK_USE_MAG` | `false` = IMU-only (yaw drifts), `true` = full MARG. |
| Geometry | `WHEELBASE_M` | Ackermann wheelbase. 0 for diff-drive (set `δ=0`). |
| | `ENC_METERS_PER_TICK` | π · wheel_dia / ticks_per_rev. |
| Process noise | `EKF_Q_THETA, _V, _A` | Trust in the dynamics model per state. Scaled by `DYNAMIC_Q_GAIN · |v|`. |
| Measurement noise | `EKF_R_V` | Encoder velocity noise (m/s)². |
| | `EKF_R_YAW` | Madgwick yaw noise (rad²). |
| | `EKF_R_A` | IMU accel noise (m/s²)². Raise if `rej_a` climbs. |
| Encoder | `ENC_VEL_UPDATE_US` | Velocity window. 50 ms; lower if your wheel spins fast. |
| | `ENC_VEL_MIN_TICKS` | Update early if this many ticks arrive in less than the window. |
| Gating | `MAHA_GATE_SQ` | 25 ≈ 5σ. Raise to disable. |

## Files

| File | Purpose |
|---|---|
| `embedded_ekf_full.ino` | Globals, per-sample handler, telemetry |
| `config.h` | Every compile-time constant |
| `globals.h` | Cross-core shared state, `PoseSnapshot` |
| `ekf.h` / `.cpp` | 5-state EKF with sparse Jacobian, three updates, gating |
| `madgwick.h` / `.cpp` | Madgwick AHRS — MARG and IMU-only paths |
| `imu.h` / `.cpp` | LSM6DSOX + QMC5883P driver, Core 1 entry points |
| `encoder.h` / `.cpp` | ADC ping-pong DMA, hysteresis quadrature decode |

## What you should see

| Test | Expected |
|---|---|
| Rest, level, warmed up | `az ≈ +9.81`, `v ≈ 0`, `a ≈ 0`, `theta` constant (within mag noise) |
| Drive 1 m forward | `px ≈ 1.0`, `py ≈ 0` (heading was 0); `v` peaks then returns to 0 |
| Turn 90° left in place | `theta` increases by π/2; `mw_yaw` matches modulo `s_yaw_offset` |
| `rej_*` over a 5-minute run | `rej_v ≤ a few dozen` (encoder spikes), `rej_a` plateaus after Madgwick warmup |

## Article

[`ARTICLE.md`](./ARTICLE.md) — *An Extended Kalman Filter, from scratch, on a Cortex-M0+*. Also published on Medium.

## Related repos

- [`imu-madgwick-plot`](https://github.com/FouadRobotics/imu-madgwick-plot) — IMU + Madgwick visualisation (step 1 of the journey)
- [`mag-calibrate`](https://github.com/FouadRobotics/mag-calibrate) — QMC5883P calibration (step 2)
- [`embedded-ekf-with-mag`](https://github.com/FouadRobotics/embedded-ekf-with-mag) — first EKF, unicycle + mag heading (step 3)
- [Wheel encoder posts on Medium](https://medium.com/@ahmedfouadrobotics/) — the encoder pipeline this EKF depends on

## License

MIT.
