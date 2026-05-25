// madgwick.h – Madgwick MARG orientation filter for the LSM6DSOX + QMC5883P.
//
// Adapted from the reference C code by Sebastian Madgwick (2010 paper,
// "An efficient orientation filter for inertial and inertial/magnetic
// sensor arrays").  Re-arranged to take dt as a parameter instead of a
// fixed sample-rate constant — we have the exact DRDY timestamp anyway.
//
// Inputs are expected in the *vehicle* frame after the IMU remap done
// inside imu_decode(): +X forward, +Y left, +Z up.  Mag inputs should be
// calibrated and remapped to the same frame before being passed in.
//
// All internal state lives inside madgwick.cpp.  Yaw output is in the
// EKF heading convention (CCW positive, 0 = world +X).
#pragma once

#include <stdint.h>

// One-time init.  Resets quaternion to identity (q = [1,0,0,0]) and stores
// the gradient-descent gain.
void madgwick_init(float beta);

// MARG update – uses gyro, accel, and mag.  Pass each axis triplet in SI
// units (rad/s, m/s², any consistent mag unit — Madgwick normalises).
// dt is the time since the last update, in seconds.
void madgwick_update_marg(float gx, float gy, float gz,
                          float ax, float ay, float az,
                          float mx, float my, float mz,
                          float dt);

// IMU-only update – use when no fresh magnetometer reading is available.
// Yaw will drift unboundedly under this path; only run it for the cycles
// in between mag samples (or when MADGWICK_USE_MAG is false).
void madgwick_update_imu(float gx, float gy, float gz,
                         float ax, float ay, float az,
                         float dt);

// Euler angle accessors (radians).  Yaw is the heading the EKF consumes.
float madgwick_get_yaw();
float madgwick_get_pitch();
float madgwick_get_roll();

// Read the latest quaternion (q0=w, q1=x, q2=y, q3=z).  Useful if you
// want to compute the gravity vector in body frame for accel de-coupling.
void madgwick_get_quaternion(float& q0, float& q1, float& q2, float& q3);

// Gravity vector expressed in the current body frame (m/s²).  Subtract
// this from the raw IMU accel reading to obtain motion acceleration only.
// Returns approximately (0, 0, 9.81) when the chassis is level.
void madgwick_get_gravity_body(float& gx, float& gy, float& gz);
