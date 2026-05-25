// config.h – Compile-time constants for the Madgwick + Ackermann EKF.
//
// Whole pipeline runs on a single Arduino Nano RP2040 Connect:
//
//   IMU + Mag ──► Madgwick MARG filter ──► quaternion ──► yaw
//                                                          │
//   Encoder ──► Δticks/Δt ──► v_meas                       │
//                                │                          │
//                                ▼                          ▼
//   IMU ax  ──────────────► ┌────────────────────────────────────┐
//                           │  5-state Ackermann EKF              │
//   Steering δ ────────────►│  x = [px, py, θ, v, a]              │
//                           │  Mahalanobis gating, dynamic Q,     │
//                           │  per-sensor timeout                 │
//                           └────────────────────────────────────┘
//
// Differences from the unicycle sketches:
//   • Predict uses Ackermann kinematics:  θ̇ = v · tan(δ) / L
//   • The IMU gyro never enters the EKF directly — Madgwick consumes it
//     and produces an absolute heading measurement.
//   • Forward acceleration is a state, not a control input.  IMU ax is a
//     measurement of that state (with Mahalanobis gating).
//   • Process noise on θ, v, a is scaled by current speed.
//   • Steering δ comes from a global written by the motor controller
//     (or set to 0 if unknown — Madgwick still corrects θ).
#pragma once

#include <stdint.h>
#include <stddef.h>

// =====================================================================
// IMU – LSM6DSOX on hardware I2C0 (GP12 SDA, GP13 SCL).  Owned by Core 1.
// Magnetometer – QMC5883P on the same I2C0 bus (address 0x2C).
// =====================================================================

#define IMU_I2C_INST    i2c0
#define IMU_I2C_BAUD    400000U
#define IMU_SDA_PIN     12
#define IMU_SCL_PIN     13
#define IMU_I2C_ADDR    0x6AU
#define IMU_INT1_PIN    24

// LSM6DSOX register addresses
#define LSM6DSOX_WHO_AM_I          0x0FU
#define LSM6DSOX_COUNTER_BDR_REG1  0x0BU
#define LSM6DSOX_INT1_CTRL         0x0DU
#define LSM6DSOX_CTRL1_XL          0x10U
#define LSM6DSOX_CTRL2_G           0x11U
#define LSM6DSOX_CTRL3_C           0x12U
#define LSM6DSOX_CTRL4_C           0x13U
#define LSM6DSOX_CTRL9_XL          0x19U
#define LSM6DSOX_OUTX_L_G          0x22U

#define CTRL3_C_VAL     0x44U
#define CTRL4_C_VAL     0x08U
#define CTRL1_XL_VAL    0x60U
#define CTRL2_G_VAL     0x6CU
#define COUNTER_BDR_VAL 0x80U
#define INT1_CTRL_VAL   0x03U

static constexpr float IMU_ACC_SCALE  = 0.061e-3f * 9.80665f;
static constexpr float IMU_GYRO_SCALE = 70.0e-3f  * 0.0174532925199433f;

// IMU mounting:  +X=LEFT,     +Y=BACKWARD, +Z=UP  (handled in imu_decode).
// Mag mounting:  +X=BACKWARD, +Y=RIGHT,    +Z=UP  (handled in mag_to_vehicle).

// ── QMC5883P magnetometer ────────────────────────────────────────────────
#define MAG_I2C_ADDR     0x2CU
#define QMC_XOUT_L       0x00U
#define QMC_STATUS       0x06U
#define QMC_CTRL1        0x09U
#define QMC_CTRL2        0x0AU
#define QMC_SET_RST      0x0BU
#define QMC_CTRL1_VAL    0x05U      // RNG=01 (×4 range)
#define QMC_CTRL2_VAL    0x01U      // MODE=continuous

// Hard-iron / soft-iron calibration from mag_calibrate.ino (X and Y only).
// Z is read but not calibrated — Madgwick normalises the mag vector so a
// constant Z bias mostly tilts the magnetic horizontal plane.  For a 3-D
// calibration you'd want a tumbling-sphere routine, not the 2-D circle.
static constexpr float MAG_OFFSET_X =  0.0f;
static constexpr float MAG_OFFSET_Y = -124.5f;
static constexpr float MAG_OFFSET_Z =  0.0f;
static constexpr float MAG_SCALE_X  = 1.00002f;
static constexpr float MAG_SCALE_Y  = 0.99998f;
static constexpr float MAG_SCALE_Z  = 1.0f;

// Read the mag every N IMU samples.  416 / 4 ≈ 104 Hz.
static constexpr uint8_t MAG_DIVIDER = 4U;

// =====================================================================
// Madgwick MARG filter
// =====================================================================

// Beta — the proportional gain on the gradient-descent feedback step.
// Madgwick's original recommendation is ~0.1 for a 9-axis MARG configuration.
// Lower (0.04) → more reliance on gyro, smoother but slower correction.
// Higher (0.2) → faster correction but injects accel/mag noise into yaw.
static constexpr float MADGWICK_BETA = 0.1f;

// If true, feed the mag into Madgwick (full MARG).  If false, Madgwick is
// IMU-only (gyro + accel) and yaw drifts unbounded.  Set to true once
// 2-D mag calibration is in place — yaw becomes absolute.
static constexpr bool  MADGWICK_USE_MAG = false;

// =====================================================================
// Encoder – ADC ping-pong DMA on Core 0.
// =====================================================================

#define ENC_ADC_CH_A   0
#define ENC_ADC_CH_B   1
#define ENC_ADC_PIN_A  26
#define ENC_ADC_PIN_B  27

static constexpr int ENC_OFFSET_A = 2065;
static constexpr int ENC_OFFSET_B = 2035;
static constexpr int ENC_HIGH_TH  = 50;
static constexpr int ENC_LOW_TH   = -50;
static constexpr int ENC_DELAY_LEN = 3;
static constexpr unsigned ENC_ADC_CLKDIV     = 95;
static constexpr uint32_t ENC_SAMPLE_PAIR_US = 4;
static constexpr unsigned ENC_BUFFER_SAMPLES = 256;

// =====================================================================
// Robot geometry – Ackermann
// =====================================================================

// Distance per encoder tick (post 4× decode), m.
static constexpr float ENC_METERS_PER_TICK = 0.0084149f;

// Encoder velocity update window.
//
// Computing v_meas from per-IMU-sample Δticks is broken at low speeds:
// one tick at 416 Hz gives v_meas = 0.0084 / 0.0024 ≈ 3.5 m/s, and the
// zero readings between ticks drag v_state to 0.  The Mahalanobis gate
// then rejects the real spikes, leaving the EKF convinced the robot is
// stationary even when it's moving (px and py never accumulate).
//
// Fix: accumulate Δticks over a longer window before computing v_meas.
// Update fires on whichever happens first:
//   • ENC_VEL_UPDATE_US of wall time elapsed
//   • |Δticks| ≥ ENC_VEL_MIN_TICKS accumulated
// At 50 ms / 4 ticks the quantization noise is ~0.17 m/s 1-σ — well
// within the Mahalanobis gate.
static constexpr uint32_t ENC_VEL_UPDATE_US = 50000U;   // 50 ms → ≤20 Hz
static constexpr int32_t  ENC_VEL_MIN_TICKS = 4;

// Ackermann wheelbase (distance front axle ↔ rear axle), m.
// For a differential-drive platform set this to a placeholder and feed
// δ = 0 — the EKF will fall back to relying on Madgwick for heading.
static constexpr float WHEELBASE_M = 0.18f;

// Maximum steering angle (radians), used only for sanity-clamping the
// commanded δ in case the upstream controller sends a bad value.
static constexpr float MAX_STEERING_RAD = 0.50f;   // ~28.6°

// =====================================================================
// EKF process noise (continuous-time densities, multiplied by dt in predict)
// =====================================================================

static constexpr float EKF_Q_POS   = 1.0e-6f;   // numerical regularisation
static constexpr float EKF_Q_THETA = 5.0e-5f;   // (rad/√s)² – yaw integration noise
static constexpr float EKF_Q_V     = 5.0e-3f;   // (m/s²/√s)² – velocity drift
static constexpr float EKF_Q_A     = 1.0e-1f;   // (m/s³/√s)² – jerk noise on the
                                                //   constant-accel-model assumption

// =====================================================================
// EKF measurement noise
// =====================================================================

static constexpr float EKF_R_V    = 4.0e-4f;    // m²/s² – encoder velocity
static constexpr float EKF_R_YAW  = 7.6e-3f;    // rad² – Madgwick yaw (≈ 5° 1-σ)
static constexpr float EKF_R_A    = 4.0e-2f;    // m²/s⁴ – IMU ax (≈ 0.2 m/s² 1-σ)

// =====================================================================
// (A) Dynamic process-noise scaling
// =====================================================================
// Q_new = Q_base · (1 + DYNAMIC_Q_GAIN · |v|)
// Higher gain → more process noise at speed → less trust in prediction
// when the platform is fast (slip and dynamic effects dominate).
// Set to 0.0f to disable and recover the static-Q behaviour.
static constexpr float DYNAMIC_Q_GAIN = 2.0f;   // 1/(m/s)

// =====================================================================
// (B) Mahalanobis innovation gating
// =====================================================================
// Reject any scalar measurement whose normalised squared innovation
//   y² / S > MAHA_GATE_SQ
// exceeds this threshold.  25 ≈ 5-σ (chi-squared, 1 DOF).
// Set very high (e.g. 1e9) to disable.
static constexpr float MAHA_GATE_SQ = 25.0f;

// =====================================================================
// (C) Differential mag mode
// =====================================================================
// When true: the first valid Madgwick yaw reading is stored as an offset
// and subtracted from all subsequent measurements.  Headings then become
// relative to the startup orientation.  Useful when the mag has unknown
// hard-iron offset (the resulting heading bias never enters the filter).
// When false: yaw is absolute (Madgwick's heading is fed directly).
static constexpr bool DIFFERENTIAL_YAW_MODE = true;

// =====================================================================
// (D) Per-sensor timeout (seconds)
// =====================================================================
// If a sensor hasn't reported in this long, raise its "stale" flag in the
// CSV.  The EKF keeps predicting forward regardless — the flag is purely
// diagnostic.
static constexpr float SENSOR_TIMEOUT_S = 0.5f;

// =====================================================================
// (E) Acceleration as measurement
// =====================================================================
// The state already includes `a` (forward acceleration).  IMU body-frame
// ax is fed through update_acceleration() as a measurement of that state.
// The control here is just R_A above (lower = trust IMU more).

// =====================================================================
// Integration safety
// =====================================================================
static constexpr float EKF_MAX_DT = 0.050f;   // skip predict if dt > 50 ms

// =====================================================================
// Initial covariance diagonal
// =====================================================================
static constexpr float EKF_P0_POS   = 0.01f;   // 10 cm 1-σ
static constexpr float EKF_P0_THETA = 0.04f;   // ~11° 1-σ
static constexpr float EKF_P0_V     = 0.10f;   // 0.3 m/s 1-σ
static constexpr float EKF_P0_A     = 0.50f;   // 0.7 m/s² 1-σ
