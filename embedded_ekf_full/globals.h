// globals.h – Shared state across translation units (Madgwick + Ackermann EKF).
#pragma once

#include <stdint.h>
#include <pico/mutex.h>

// =====================================================================
// IMU double buffer (Core 1 writes, Core 0 reads).
// Same protocol as the other sketches.
// =====================================================================
extern uint8_t __attribute__((aligned(4))) g_imu_dbl[2][12];
extern volatile uint8_t g_imu_write_slot;

// =====================================================================
// Magnetometer double buffer – now carries all three axes (X, Y, Z).
// Z is read but uncalibrated; Madgwick normalises internally.
// =====================================================================
extern int16_t          g_mag_dbl[2][3];   // [slot][0=X, 1=Y, 2=Z]
extern volatile uint8_t g_mag_write_slot;
extern volatile bool    g_mag_ready;

// =====================================================================
// Steering command input – written by the motor controller / external
// task that knows the commanded servo angle.  Set to 0 (going straight)
// if no steering hardware is connected; the EKF will fall back on the
// Madgwick yaw measurement to track heading.
//
// Range: ±MAX_STEERING_RAD.  Values outside this are clamped in predict.
// =====================================================================
extern volatile float g_steering_angle;

// =====================================================================
// Latest EKF pose – written only by Core 0.
// =====================================================================
struct PoseSnapshot {
    float    px;          // m, world frame
    float    py;          // m, world frame
    float    theta;       // rad
    float    v;           // m/s, body forward
    float    a;           // m/s², body forward
    uint32_t imu_us;
};

extern volatile uint32_t g_pose_seq;
extern PoseSnapshot      g_pose_snap;

// =====================================================================
// Diagnostics
// =====================================================================
extern volatile uint8_t g_imu_who_am_i;

// Per-sensor staleness flags (feature D).  Set true when a sensor hasn't
// reported in SENSOR_TIMEOUT_S; cleared on each fresh measurement.
extern volatile bool g_enc_stale;
extern volatile bool g_mag_stale;
extern volatile bool g_imu_stale;

// Per-update rejection counters (feature B).  Incremented when Mahalanobis
// gating drops a measurement.  Visible in the CSV so you can spot a sensor
// that's gone bad.
extern volatile uint32_t g_rej_v;
extern volatile uint32_t g_rej_yaw;
extern volatile uint32_t g_rej_a;
