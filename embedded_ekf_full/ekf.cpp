// ekf.cpp – 5-state Ackermann EKF with dynamic Q scaling and Mahalanobis
// gating.  Sparse Jacobian exploited by hand.
//
// Predict-step Jacobian for Ackermann kinematics:
//
//       ∂px/∂θ = −v·sin(θ)        ∂px/∂v = cos(θ)
//       ∂py/∂θ =  v·cos(θ)        ∂py/∂v = sin(θ)
//       ∂θ/∂v  = tan(δ)/L         (no ∂θ/∂δ — δ is a control input)
//       ∂v/∂a  = 1
//       ∂a/∂a  = 1
//
// All other partials are 0.  After multiplying by dt the matrix is:
//
//   F = [[1, 0, a, b, 0],
//        [0, 1, c, d, 0],
//        [0, 0, 1, e, 0],
//        [0, 0, 0, 1, f],
//        [0, 0, 0, 0, 1]]
//
// with a = −v·s·dt, b = c·dt, c = v·c·dt, d = s·dt, e = tan(δ)·dt/L,
// f = dt.  Two more non-zero entries than the unicycle predict.

#include <math.h>
#include "pico.h"
#include "config.h"
#include "ekf.h"

namespace ekf_steve {

void EKF::init(float theta0) {
    for (int i = 0; i < N; ++i) {
        x[i] = 0.0f;
        for (int j = 0; j < N; ++j) P[i][j] = 0.0f;
    }
    x[2] = theta0;

    P[0][0] = EKF_P0_POS   * EKF_P0_POS;
    P[1][1] = EKF_P0_POS   * EKF_P0_POS;
    P[2][2] = EKF_P0_THETA * EKF_P0_THETA;
    P[3][3] = EKF_P0_V     * EKF_P0_V;
    P[4][4] = EKF_P0_A     * EKF_P0_A;
}

void __not_in_flash_func(EKF::symmetrize)() {
    for (int i = 0; i < N; ++i) {
        for (int j = i + 1; j < N; ++j) {
            float m = 0.5f * (P[i][j] + P[j][i]);
            P[i][j] = m;
            P[j][i] = m;
        }
    }
}

// ── Predict ──────────────────────────────────────────────────────────────
void __not_in_flash_func(EKF::predict)(float delta, float dt) {
    // Clamp steering to a sane envelope before computing tan(δ).
    if (delta >  MAX_STEERING_RAD) delta =  MAX_STEERING_RAD;
    if (delta < -MAX_STEERING_RAD) delta = -MAX_STEERING_RAD;

    const float theta = x[2];
    const float v     = x[3];
    const float a     = x[4];

    const float s = sinf(theta);
    const float c = cosf(theta);
    const float tan_delta = tanf(delta);

    // Sparse Jacobian coefficients.
    const float Ja = -v * s * dt;            // ∂px/∂θ · dt
    const float Jb =  c * dt;                // ∂px/∂v · dt
    const float Jc =  v * c * dt;            // ∂py/∂θ · dt
    const float Jd =  s * dt;                // ∂py/∂v · dt
    const float Je =  tan_delta * dt / WHEELBASE_M;   // ∂θ/∂v · dt
    const float Jf =  dt;                    // ∂v/∂a · dt

    // --- 1. State propagation (forward Euler) ----------------------------
    const float omega = v * tan_delta / WHEELBASE_M;
    x[0] += v * c * dt;
    x[1] += v * s * dt;
    x[2] += omega * dt;
    x[3] += a * dt;
    // x[4] unchanged (constant-accel model — jerk goes into Q_A)

    // --- 2. Covariance propagation P' = F · P · F^T ----------------------
    // Step (i): T = F · P, exploiting F's sparsity.
    float T[N][N];
    for (int j = 0; j < N; ++j) {
        T[0][j] = P[0][j] + Ja * P[2][j] + Jb * P[3][j];
        T[1][j] = P[1][j] + Jc * P[2][j] + Jd * P[3][j];
        T[2][j] = P[2][j] + Je * P[3][j];
        T[3][j] = P[3][j] + Jf * P[4][j];
        T[4][j] = P[4][j];
    }
    // Step (ii): P' = T · F^T.  For each row i and column k:
    //   k=0: T[i][0] + Ja·T[i][2] + Jb·T[i][3]
    //   k=1: T[i][1] + Jc·T[i][2] + Jd·T[i][3]
    //   k=2: T[i][2] + Je·T[i][3]
    //   k=3: T[i][3] + Jf·T[i][4]
    //   k=4: T[i][4]
    for (int i = 0; i < N; ++i) {
        const float t0 = T[i][0], t1 = T[i][1], t2 = T[i][2];
        const float t3 = T[i][3], t4 = T[i][4];
        P[i][0] = t0 + Ja * t2 + Jb * t3;
        P[i][1] = t1 + Jc * t2 + Jd * t3;
        P[i][2] = t2 + Je * t3;
        P[i][3] = t3 + Jf * t4;
        P[i][4] = t4;
    }

    // --- 3. Add dynamic-scaled process noise to the diagonal -------------
    // Feature (A): noise grows with |v| to reflect slip/dynamics worsening
    // at speed.  DYNAMIC_Q_GAIN = 0 recovers the static behaviour.
    const float dyn = 1.0f + DYNAMIC_Q_GAIN * fabsf(v);
    P[0][0] += EKF_Q_POS                * dt;
    P[1][1] += EKF_Q_POS                * dt;
    P[2][2] += EKF_Q_THETA  * dyn       * dt;
    P[3][3] += EKF_Q_V      * dyn       * dt;
    P[4][4] += EKF_Q_A      * dyn       * dt;

    symmetrize();
}

// ── Scalar update template (inline, since it's called from three places) ──
//
// For H = e_k^T (k-th standard basis row):
//   S      = P[k][k] + R
//   K[i]   = P[i][k] / S            (column k of P, normalised)
//   x[i] += K[i] · y
//   P    -= K · (row k of P)        — Joseph-free form, fine because we
//                                     symmetrise afterwards
//
// Mahalanobis gate: drop measurement if y² > MAHA_GATE_SQ · S.  Feature (B).

static inline bool __not_in_flash_func(scalar_update)(
    float (&P)[ekf_steve::N][ekf_steve::N],
    float* x,
    int k,
    float y,
    float R,
    float* y_out)
{
    using namespace ekf_steve;
    const float S = P[k][k] + R;
    if (S <= 0.0f) {
        if (y_out) *y_out = y;
        return false;
    }

    // (B) Mahalanobis gate.
    if (y * y > MAHA_GATE_SQ * S) {
        if (y_out) *y_out = y;
        return false;
    }

    const float inv_S = 1.0f / S;
    float K[N];
    for (int i = 0; i < N; ++i) K[i] = P[i][k] * inv_S;

    for (int i = 0; i < N; ++i) x[i] += K[i] * y;

    // Snapshot row k since we overwrite it below.
    float row_k[N];
    for (int j = 0; j < N; ++j) row_k[j] = P[k][j];

    for (int i = 0; i < N; ++i) {
        const float ki = K[i];
        for (int j = 0; j < N; ++j) P[i][j] -= ki * row_k[j];
    }

    if (y_out) *y_out = y;
    return true;
}

// ── Updates ──────────────────────────────────────────────────────────────

bool __not_in_flash_func(EKF::update_velocity)(float v_meas, float* y_out) {
    const float y = v_meas - x[3];
    const bool ok = scalar_update(P, x, /*k=*/3, y, EKF_R_V, y_out);
    if (ok) symmetrize();
    return ok;
}

bool __not_in_flash_func(EKF::update_heading)(float yaw_meas, float* y_out) {
    // Wrap innovation to (−π, π] before feeding into the Kalman gain.
    float y = yaw_meas - x[2];
    static constexpr float kPi    = 3.14159265f;
    static constexpr float kTwoPi = 6.28318530f;
    while (y >  kPi) y -= kTwoPi;
    while (y < -kPi) y += kTwoPi;

    const bool ok = scalar_update(P, x, /*k=*/2, y, EKF_R_YAW, y_out);

    if (ok) {
        // Re-wrap x[2] to (−π, π] after the state update.
        while (x[2] >  kPi) x[2] -= kTwoPi;
        while (x[2] < -kPi) x[2] += kTwoPi;
        symmetrize();
    }
    return ok;
}

bool __not_in_flash_func(EKF::update_acceleration)(float a_meas, float* y_out) {
    const float y = a_meas - x[4];
    const bool ok = scalar_update(P, x, /*k=*/4, y, EKF_R_A, y_out);
    if (ok) symmetrize();
    return ok;
}

}  // namespace ekf_steve
