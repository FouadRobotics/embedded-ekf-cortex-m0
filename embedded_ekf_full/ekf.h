// ekf.h – 5-state Ackermann EKF.
//
// State:   x = [px, py, θ, v, a]^T
//   px, py : position    (m, world frame)
//   θ      : heading     (rad, CCW from world-x)
//   v      : body speed  (m/s, forward)
//   a      : body accel  (m/s², forward)
//
// Control input (per predict):
//   δ : commanded steering angle (rad).  In the kinematic Ackermann model
//       the yaw rate equals v · tan(δ) / L.  If δ is unknown set it to 0;
//       the Madgwick heading update will pull θ back into truth.
//
// Measurements:
//   z_v   : encoder forward velocity   (m/s) — direct on x[3]
//   z_yaw : Madgwick heading           (rad) — direct on x[2], wrap-aware
//   z_a   : IMU body-x acceleration    (m/s²) — direct on x[4]
//
// Per-update Mahalanobis gating, dynamic process-noise scaling with |v|,
// and differential-yaw mode are all controlled from config.h.
//
// All hot methods are placed in RAM (__not_in_flash_func) by ekf.cpp.
#pragma once

#include <stdint.h>

namespace ekf_steve {

constexpr int N = 5;

class EKF {
public:
    float x[N];
    float P[N][N];

    // Reset state.  Sets all components to 0, P to the config-h diagonal.
    void init(float theta0 = 0.0f);

    // Forward-Euler integration with closed-form sparse Jacobian.
    //   delta : steering angle (rad), clamped to ±MAX_STEERING_RAD inside.
    //   dt    : seconds, caller must ensure 0 < dt < EKF_MAX_DT.
    // Q is scaled by (1 + DYNAMIC_Q_GAIN · |v|) — feature (A).
    void predict(float delta, float dt);

    // Scalar measurement updates.  Each:
    //   • computes innovation y and innovation covariance S,
    //   • Mahalanobis-gates on y²/S > MAHA_GATE_SQ → returns false if dropped,
    //   • on accept, applies the standard scalar Kalman update.
    // Return value is the innovation when accepted; 0.0f when rejected.
    // *accepted_out (if non-null) reports gate outcome to the caller.

    bool update_velocity   (float v_meas,   float* y_out = nullptr);
    bool update_heading    (float yaw_meas, float* y_out = nullptr);
    bool update_acceleration(float a_meas,  float* y_out = nullptr);

private:
    void symmetrize();
};

}  // namespace ekf_steve
