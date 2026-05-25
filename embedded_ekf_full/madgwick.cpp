// madgwick.cpp – Madgwick AHRS (MARG / IMU) implementation.
//
// Quaternion convention: q = q0 + q1·i + q2·j + q3·k   where
//   q0 = w, q1 = x, q2 = y, q3 = z
// q represents the rotation from the world frame to the sensor (body) frame:
//   v_sensor = q* · v_world · q       (Madgwick's convention)
//
// All hot functions are placed in RAM (__not_in_flash_func) so the per-
// sample cost is deterministic.

#include <math.h>
#include "pico.h"          // __not_in_flash_func
#include "madgwick.h"

// ── Module state ──────────────────────────────────────────────────────────
static float s_beta = 0.1f;
static float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;

// ── Fast inverse square root ──────────────────────────────────────────────
// Standard Quake-style trick.  Single Newton iteration is plenty for
// orientation work — the residual error is well below the gyro noise floor.
static inline float __not_in_flash_func(inv_sqrt)(float x) {
    union { float f; uint32_t i; } u = { .f = x };
    u.i = 0x5F3759DFu - (u.i >> 1);
    float y = u.f;
    y = y * (1.5f - (0.5f * x * y * y));
    return y;
}

// ── Public API ────────────────────────────────────────────────────────────

void madgwick_init(float beta) {
    s_beta = beta;
    q0 = 1.0f; q1 = 0.0f; q2 = 0.0f; q3 = 0.0f;
}

// ── IMU-only update (gyro + accel) ────────────────────────────────────────
// Used when no fresh mag is available (or as a fallback to avoid NaN when
// |m| ≈ 0).  Bounds pitch/roll drift via gravity but lets yaw integrate
// freely from the gyro.
void __not_in_flash_func(madgwick_update_imu)(float gx, float gy, float gz,
                                              float ax, float ay, float az,
                                              float dt) {
    float recipNorm;
    float s0, s1, s2, s3;
    float qDot1, qDot2, qDot3, qDot4;

    // Rate of change of quaternion from gyroscope.
    qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
    qDot2 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy);
    qDot3 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx);
    qDot4 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx);

    // Apply the accelerometer correction unless the reading is degenerate.
    if (!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) {
        recipNorm = inv_sqrt(ax * ax + ay * ay + az * az);
        ax *= recipNorm; ay *= recipNorm; az *= recipNorm;

        const float _2q0 = 2.0f * q0;
        const float _2q1 = 2.0f * q1;
        const float _2q2 = 2.0f * q2;
        const float _2q3 = 2.0f * q3;
        const float _4q0 = 4.0f * q0;
        const float _4q1 = 4.0f * q1;
        const float _4q2 = 4.0f * q2;
        const float _8q1 = 8.0f * q1;
        const float _8q2 = 8.0f * q2;
        const float q0q0 = q0 * q0;
        const float q1q1 = q1 * q1;
        const float q2q2 = q2 * q2;
        const float q3q3 = q3 * q3;

        s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
        s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * q1 - _2q0 * ay - _4q1
             + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
        s2 = 4.0f * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2
             + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
        s3 = 4.0f * q1q1 * q3 - _2q1 * ax + 4.0f * q2q2 * q3 - _2q2 * ay;

        recipNorm = inv_sqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
        s0 *= recipNorm; s1 *= recipNorm; s2 *= recipNorm; s3 *= recipNorm;

        qDot1 -= s_beta * s0;
        qDot2 -= s_beta * s1;
        qDot3 -= s_beta * s2;
        qDot4 -= s_beta * s3;
    }

    // Integrate to yield the updated quaternion.
    q0 += qDot1 * dt;
    q1 += qDot2 * dt;
    q2 += qDot3 * dt;
    q3 += qDot4 * dt;

    // Renormalise.
    recipNorm = inv_sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    q0 *= recipNorm; q1 *= recipNorm; q2 *= recipNorm; q3 *= recipNorm;
}

// ── MARG update (gyro + accel + mag) ──────────────────────────────────────
void __not_in_flash_func(madgwick_update_marg)(float gx, float gy, float gz,
                                               float ax, float ay, float az,
                                               float mx, float my, float mz,
                                               float dt) {
    // Fall back to IMU-only if mag is invalid — avoids NaN in normalisation.
    if ((mx == 0.0f) && (my == 0.0f) && (mz == 0.0f)) {
        madgwick_update_imu(gx, gy, gz, ax, ay, az, dt);
        return;
    }

    float recipNorm;
    float s0, s1, s2, s3;
    float qDot1, qDot2, qDot3, qDot4;
    float hx, hy;

    // Gyro rate-of-change.
    qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
    qDot2 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy);
    qDot3 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx);
    qDot4 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx);

    if (!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) {
        // Normalise accel.
        recipNorm = inv_sqrt(ax * ax + ay * ay + az * az);
        ax *= recipNorm; ay *= recipNorm; az *= recipNorm;

        // Normalise mag.
        recipNorm = inv_sqrt(mx * mx + my * my + mz * mz);
        mx *= recipNorm; my *= recipNorm; mz *= recipNorm;

        // Auxiliary precomputes.
        const float _2q0mx = 2.0f * q0 * mx;
        const float _2q0my = 2.0f * q0 * my;
        const float _2q0mz = 2.0f * q0 * mz;
        const float _2q1mx = 2.0f * q1 * mx;
        const float _2q0 = 2.0f * q0;
        const float _2q1 = 2.0f * q1;
        const float _2q2 = 2.0f * q2;
        const float _2q3 = 2.0f * q3;
        const float _2q0q2 = 2.0f * q0 * q2;
        const float _2q2q3 = 2.0f * q2 * q3;
        const float q0q0 = q0 * q0;
        const float q0q1 = q0 * q1;
        const float q0q2 = q0 * q2;
        const float q0q3 = q0 * q3;
        const float q1q1 = q1 * q1;
        const float q1q2 = q1 * q2;
        const float q1q3 = q1 * q3;
        const float q2q2 = q2 * q2;
        const float q2q3 = q2 * q3;
        const float q3q3 = q3 * q3;

        // Reference direction of Earth's magnetic field.
        hx = mx * q0q0 - _2q0my * q3 + _2q0mz * q2 + mx * q1q1
             + _2q1 * my * q2 + _2q1 * mz * q3 - mx * q2q2 - mx * q3q3;
        hy = _2q0mx * q3 + my * q0q0 - _2q0mz * q1 + _2q1mx * q2
             - my * q1q1 + my * q2q2 + _2q2 * mz * q3 - my * q3q3;
        const float _2bx = sqrtf(hx * hx + hy * hy);
        const float _2bz = -_2q0mx * q2 + _2q0my * q1 + mz * q0q0
             + _2q1mx * q3 - mz * q1q1 + _2q2 * my * q3 - mz * q2q2 + mz * q3q3;
        const float _4bx = 2.0f * _2bx;
        const float _4bz = 2.0f * _2bz;

        // Gradient-descent corrective step.
        s0 = -_2q2 * (2.0f * q1q3 - _2q0q2 - ax)
             + _2q1 * (2.0f * q0q1 + _2q2q3 - ay)
             - _2bz * q2 * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx)
             + (-_2bx * q3 + _2bz * q1) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my)
             + _2bx * q2 * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);

        s1 = _2q3 * (2.0f * q1q3 - _2q0q2 - ax)
             + _2q0 * (2.0f * q0q1 + _2q2q3 - ay)
             - 4.0f * q1 * (1.0f - 2.0f * q1q1 - 2.0f * q2q2 - az)
             + _2bz * q3 * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx)
             + (_2bx * q2 + _2bz * q0) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my)
             + (_2bx * q3 - _4bz * q1) * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);

        s2 = -_2q0 * (2.0f * q1q3 - _2q0q2 - ax)
             + _2q3 * (2.0f * q0q1 + _2q2q3 - ay)
             - 4.0f * q2 * (1.0f - 2.0f * q1q1 - 2.0f * q2q2 - az)
             + (-_4bx * q2 - _2bz * q0) * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx)
             + (_2bx * q1 + _2bz * q3) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my)
             + (_2bx * q0 - _4bz * q2) * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);

        s3 = _2q1 * (2.0f * q1q3 - _2q0q2 - ax)
             + _2q2 * (2.0f * q0q1 + _2q2q3 - ay)
             + (-_4bx * q3 + _2bz * q1) * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx)
             + (_2bx * q0 + _2bz * q2) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my)
             + (-_2bx * q1) * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);

        recipNorm = inv_sqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
        s0 *= recipNorm; s1 *= recipNorm; s2 *= recipNorm; s3 *= recipNorm;

        qDot1 -= s_beta * s0;
        qDot2 -= s_beta * s1;
        qDot3 -= s_beta * s2;
        qDot4 -= s_beta * s3;
    }

    q0 += qDot1 * dt;
    q1 += qDot2 * dt;
    q2 += qDot3 * dt;
    q3 += qDot4 * dt;

    recipNorm = inv_sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    q0 *= recipNorm; q1 *= recipNorm; q2 *= recipNorm; q3 *= recipNorm;
}

// ── Euler accessors ──────────────────────────────────────────────────────
// Standard ZYX (yaw-pitch-roll) extraction from quaternion.

float madgwick_get_yaw() {
    // atan2(2(q0·q3 + q1·q2), 1 − 2(q2² + q3²))
    return atan2f(2.0f * (q0 * q3 + q1 * q2),
                  1.0f - 2.0f * (q2 * q2 + q3 * q3));
}

float madgwick_get_pitch() {
    // asin(2(q0·q2 − q3·q1))  — clamp argument to [-1, 1] to stay in domain.
    float arg = 2.0f * (q0 * q2 - q3 * q1);
    if (arg >  1.0f) arg =  1.0f;
    if (arg < -1.0f) arg = -1.0f;
    return asinf(arg);
}

float madgwick_get_roll() {
    // atan2(2(q0·q1 + q2·q3), 1 − 2(q1² + q2²))
    return atan2f(2.0f * (q0 * q1 + q2 * q3),
                  1.0f - 2.0f * (q1 * q1 + q2 * q2));
}

void madgwick_get_quaternion(float& w, float& x, float& y, float& z) {
    w = q0; x = q1; y = q2; z = q3;
}

// Gravity vector in body frame.  Derivation: rotate (0, 0, g) from world
// into sensor frame by the *conjugate* of q.  Coefficients fall out of
// the rotation matrix's third column.
void madgwick_get_gravity_body(float& gx, float& gy, float& gz) {
    constexpr float G = 9.80665f;
    gx = 2.0f * (q1 * q3 - q0 * q2)         * G;
    gy = 2.0f * (q0 * q1 + q2 * q3)         * G;
    gz = (q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3) * G;
}
