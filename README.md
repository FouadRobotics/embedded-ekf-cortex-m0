# Embedded EKF on a Cortex-M0+

A complete sensor-fusion pipeline — Madgwick orientation filter, wheel encoder, and a 5-state Extended Kalman Filter with Ackermann kinematics — running on a single Arduino Nano RP2040 Connect. No ROS. No Linux. No matrix library. Hand-derived sparse Jacobians, deterministic timing, and three measurement updates.

## Hardware

| Part | Role |
|---|---|
| Arduino Nano RP2040 Connect | Host MCU (dual-core Cortex-M0+ @ 133 MHz) |
| LSM6DSOX (on-board) | 6-axis IMU, 416 Hz, I²C0 |
| QMC5883P | 3-axis magnetometer, I²C0 @ 0x2C |
| Single-wheel Hall encoder | ADC + DMA quadrature on GP26/GP27 |

## Architecture

```
            ┌──────────────────── Core 1 (NVIC) ─────────────────────┐
            │  LSM6DSOX  ─INT1─►  ISR  ─► 12-byte I²C burst @ 416 Hz │
            │  QMC5883P  ────►   6-byte I²C burst @ ~104 Hz          │
            └──────────────┬─────────────────────────────────────────┘
                           │  inter-core FIFO + double buffer
                           ▼
            ┌──────────────────── Core 0 ────────────────────────────┐
            │  imu_decode   →  vehicle frame (FLU)                   │
            │  Madgwick MARG/IMU  →  quaternion → yaw                │
            │  Encoder ADC/DMA   →  sliding-window v_meas            │
            │                                                         │
            │  ┌──────────── 5-state EKF ────────────────┐           │
            │  │  state x = [px, py, θ, v, a]            │           │
            │  │  predict(δ, dt)  — Ackermann            │           │
            │  │  update_velocity(v)   from encoder      │           │
            │  │  update_heading(yaw)  from Madgwick     │           │
            │  │  update_acceleration(a) from IMU        │           │
            │  └────────────────────────────────────────┘           │
            │                          │                              │
            │  Pose snapshot @ 5 Hz over USB-CDC                      │
            └─────────────────────────────────────────────────────────┘
```

## What's in the sketch

| File | Purpose |
|---|---|
| `embedded_ekf_full.ino` | Top-level: globals, per-IMU-sample handler, telemetry |
| `config.h` | All compile-time constants in one place (IMU regs, geometry, EKF noise, gates) |
| `globals.h` | Cross-core shared state and pose snapshot |
| `ekf.h` / `ekf.cpp` | 5-state EKF: predict + three scalar updates, sparse Jacobian, Mahalanobis gating |
| `madgwick.h` / `madgwick.cpp` | Madgwick AHRS — MARG and IMU-only paths |
| `imu.h` / `imu.cpp` | LSM6DSOX + QMC5883P driver, Core 1 entry points |
| `encoder.h` / `encoder.cpp` | ADC ping-pong DMA, hysteresis comparator, 4× quadrature decode |

## Five features lifted from [`robot_localization`](http://wiki.ros.org/robot_localization)

| Feature | Where it lives |
|---|---|
| Dynamic process-noise scaling with \|v\| | `EKF::predict` (config: `DYNAMIC_Q_GAIN`) |
| Mahalanobis innovation gating | `scalar_update` in `ekf.cpp` (config: `MAHA_GATE_SQ`) |
| Differential mag/heading mode | top of `on_imu_sample` (config: `DIFFERENTIAL_YAW_MODE`) |
| Per-sensor staleness flags | `g_enc_stale`, `g_mag_stale` (config: `SENSOR_TIMEOUT_S`) |
| Forward acceleration as a measurement | state has `a`; `EKF::update_acceleration` |

## Building

1. Install the [earlephilhower arduino-pico](https://github.com/earlephilhower/arduino-pico) board package.
2. Select **Arduino Nano RP2040 Connect** as the board.
3. Open `embedded_ekf_full/embedded_ekf_full.ino` in the Arduino IDE.
4. Flash. Open the Serial Monitor at **921600** baud.

## Telemetry

CSV at 5 Hz:

```
t_us, px, py, theta, v, a, mw_yaw, delta, imu_n, enc_n, who, az, stale_e, stale_m, rej_v, rej_y, rej_a
```

## Article

Long-form write-up of the project: **An Extended Kalman Filter, from scratch, on a Cortex-M0+** — see [`ARTICLE.md`](ARTICLE.md) (also published on Medium).

## Related posts

- [Building a DIY wheel encoder for RC car odometry — no encoder IC required](https://medium.com/@ahmedfouadrobotics/building-a-diy-wheel-encoder-for-rc-car-odometry-no-encoder-ic-required-ba96576a02ee)
- [Wheel encoder v3 — software comparator on RP2040, and why timing determinism is non-negotiable](https://medium.com/@ahmedfouadrobotics/wheel-encoder-v3-software-comparator-on-rp2040-and-why-timing-determinism-is-non-negotiable-8de7c927d015)

## License

MIT.
