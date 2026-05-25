// embedded_ekf_full.ino — Madgwick + 5-state Ackermann EKF on a single RP2040.
//
// ── Pipeline ──────────────────────────────────────────────────────────────
//
//   ┌─────────── Core 1 ───────────┐        ┌─────────── Core 0 ───────────┐
//   │  LSM6DSOX  ─INT1─►  ISR      │        │  ADC0/1 ─DMA─► s_buf[2][]   │
//   │  416 Hz, mag at ~104 Hz      │        │                              │
//   │                              │        │  on_imu_sample():            │
//   │  loop1():                    │        │   imu_decode  (vehicle frame)│
//   │   __wfi()                    │        │   ↓                          │
//   │   I²C burst 12 B             │        │   Madgwick MARG  (q, yaw)    │
//   │   write g_imu_dbl[slot]      │ ─FIFO─►│   ↓                          │
//   │   maybe mag burst 6 B        │        │   EKF.predict(δ, dt)         │
//   │   __dmb(); flip slot         │        │   ↓                          │
//   │   fifo.push(sample_us)       │        │   EKF.update_velocity(v_enc) │
//   └──────────────────────────────┘        │   EKF.update_heading(yaw_mw) │
//                                            │   EKF.update_acceleration(ax)│
//                                            │   ↓                          │
//                                            │   publish g_pose_snap        │
//                                            └──────────────────────────────┘
//
// Five "robot_localization" features:
//   (A) Dynamic process noise scaling with |v|             — in EKF::predict
//   (B) Mahalanobis innovation gating per update           — in EKF::update_*
//   (C) Differential mag mode (yaw offset captured at t=0) — here, below
//   (D) Per-sensor timeout flags exposed in CSV            — here, below
//   (E) Acceleration as a measurement (state has `a`)      — EKF::update_accel
//
// Steering δ is read each predict step from g_steering_angle.  Wire your
// motor controller to write to it; leave it at 0 for diff-drive testing.

#include <Arduino.h>
#include "hardware/sync.h"
#include "pico/time.h"
#include <math.h>

#include "config.h"
#include "globals.h"
#include "encoder.h"
#include "imu.h"
#include "ekf.h"
#include "madgwick.h"

// =====================================================================
// Storage for extern declarations in globals.h
// =====================================================================
uint8_t __attribute__((aligned(4))) g_imu_dbl[2][12] = {};
volatile uint8_t g_imu_write_slot = 0;

int16_t          g_mag_dbl[2][3]  = {};
volatile uint8_t g_mag_write_slot = 0;
volatile bool    g_mag_ready      = false;

volatile float   g_steering_angle = 0.0f;

volatile uint32_t g_pose_seq  = 0;
PoseSnapshot      g_pose_snap = {};

volatile uint8_t  g_imu_who_am_i = 0xEEU;

volatile bool g_enc_stale = false;
volatile bool g_mag_stale = false;
volatile bool g_imu_stale = false;

volatile uint32_t g_rej_v   = 0;
volatile uint32_t g_rej_yaw = 0;
volatile uint32_t g_rej_a   = 0;

// =====================================================================
// Filter instances and per-sample bookkeeping
// =====================================================================
static ekf_steve::EKF s_ekf;

static uint32_t s_imu_sample_count = 0;

// Last-update timestamps for each sensor (Core 0 only — no locking needed).
static uint32_t s_last_imu_us       = 0;
static uint32_t s_last_mag_us       = 0;
static bool     s_have_last_imu     = false;

// Encoder velocity sliding-window bookkeeping (replaces per-cycle Δticks).
static int32_t  s_enc_win_start_count = 0;
static uint32_t s_enc_win_start_us    = 0;
static uint32_t s_enc_last_update_us  = 0;
static bool     s_enc_win_init        = false;

// (C) Differential-yaw bookkeeping.  Captured once on the first valid mag
// reading after Madgwick has had a moment to converge.
static float    s_yaw_offset        = 0.0f;
static bool     s_yaw_offset_set    = false;
static uint16_t s_yaw_warmup_left   = 200;   // ~480 ms of Madgwick spin-up

// Diagnostic snapshot for the CSV.
static float s_latest_az            = 0.0f;
static float s_latest_madgwick_yaw  = 0.0f;

// =====================================================================
// Pose publisher — seqlock writer (Core 0 is sole writer)
// =====================================================================
static inline void publish_pose(uint32_t imu_us) {
    const uint32_t s = g_pose_seq + 1u;
    g_pose_seq = s;
    __dmb();
    g_pose_snap.px     = s_ekf.x[0];
    g_pose_snap.py     = s_ekf.x[1];
    g_pose_snap.theta  = s_ekf.x[2];
    g_pose_snap.v      = s_ekf.x[3];
    g_pose_snap.a      = s_ekf.x[4];
    g_pose_snap.imu_us = imu_us;
    __dmb();
    g_pose_seq = s + 1u;
}

// =====================================================================
// Helpers
// =====================================================================
static inline float wrap_pi(float a) {
    constexpr float kPi = 3.14159265f;
    constexpr float k2  = 6.28318530f;
    while (a >  kPi) a -= k2;
    while (a < -kPi) a += k2;
    return a;
}

// Apply mag calibration (X, Y, Z) and remap chip-frame → vehicle-frame.
// QMC5883P mounting on this board:
//   chip +X = robot BACKWARD     chip +Y = robot RIGHT     chip +Z = robot UP
// Vehicle frame is FLU (+X forward, +Y left, +Z up).  The chip is rotated
// 180° about Z relative to the vehicle, so both X and Y signs flip.
static inline void mag_to_vehicle(int16_t mx_raw, int16_t my_raw, int16_t mz_raw,
                                  float& mvx, float& mvy, float& mvz) {
    const float cal_chip_x = ((float)mx_raw - MAG_OFFSET_X) * MAG_SCALE_X;
    const float cal_chip_y = ((float)my_raw - MAG_OFFSET_Y) * MAG_SCALE_Y;
    const float cal_chip_z = ((float)mz_raw - MAG_OFFSET_Z) * MAG_SCALE_Z;
    mvx = -cal_chip_x;   // forward = −backward
    mvy = -cal_chip_y;   // left    = −right
    mvz =  cal_chip_z;   // up      =  up
}

// =====================================================================
// Per-IMU-sample processing.  Runs entirely on Core 0.
// =====================================================================
static void __not_in_flash_func(on_imu_sample)(uint32_t sample_us) {
    ++s_imu_sample_count;

    // ── Decode the just-finished IMU slot ─────────────────────────────────
    const uint8_t slot = g_imu_write_slot ^ 1u;
    float ax, ay, az, wx, wy, wz;
    imu_decode(g_imu_dbl[slot], ax, ay, az, wx, wy, wz);
    s_latest_az = az;
    (void)ay; (void)wx; (void)wy;   // unused in planar EKF

    // dt for this sample (used by both Madgwick and EKF::predict).
    float dt = 0.0f;
    if (s_have_last_imu) {
        const uint32_t dt_us = sample_us - s_last_imu_us;
        dt = (float)dt_us * 1.0e-6f;
        if (dt <= 0.0f || dt > EKF_MAX_DT) dt = 0.0f;   // suppress this cycle
    }
    s_last_imu_us   = sample_us;
    s_have_last_imu = true;

    // ── Madgwick orientation update ───────────────────────────────────────
    // Feed gyro+accel always; mag only when a fresh reading is available
    // AND MADGWICK_USE_MAG is true.  When mag is stale, the IMU-only path
    // keeps pitch/roll bounded but lets yaw drift (gyro integration only).
    if (dt > 0.0f) {
        bool mag_used = false;
        if (MADGWICK_USE_MAG && g_mag_ready) {
            g_mag_ready = false;
            const uint8_t mslot = g_mag_write_slot ^ 1u;
            float mvx, mvy, mvz;
            mag_to_vehicle(g_mag_dbl[mslot][0], g_mag_dbl[mslot][1],
                           g_mag_dbl[mslot][2], mvx, mvy, mvz);
            madgwick_update_marg(wx, wy, wz, ax, ay, az, mvx, mvy, mvz, dt);
            s_last_mag_us = sample_us;
            mag_used = true;
        }
        if (!mag_used) {
            madgwick_update_imu(wx, wy, wz, ax, ay, az, dt);
        }
    }
    s_latest_madgwick_yaw = madgwick_get_yaw();

    // ── (E) Subtract gravity from raw accel to obtain motion-only ax ──────
    // Using Madgwick's quaternion, rotate world gravity into body frame
    // and subtract.  At rest, level → motion_ax ≈ 0 m/s².
    float g_body_x, g_body_y, g_body_z;
    madgwick_get_gravity_body(g_body_x, g_body_y, g_body_z);
    const float motion_ax = ax - g_body_x;

    // ── EKF predict using commanded steering δ ────────────────────────────
    if (dt > 0.0f) {
        const float delta = g_steering_angle;   // read once; volatile
        s_ekf.predict(delta, dt);
    }

    // ── EKF update 1: encoder forward velocity (sliding-window) ───────────
    // Accumulate Δticks across many IMU cycles before computing v_meas;
    // see ENC_VEL_UPDATE_US / ENC_VEL_MIN_TICKS in config.h for rationale.
    EncoderState enc;
    encoder_snapshot(enc);

    if (!s_enc_win_init) {
        s_enc_win_start_count = enc.count;
        s_enc_win_start_us    = sample_us;
        s_enc_last_update_us  = sample_us;
        s_enc_win_init        = true;
    } else {
        const int32_t  dticks_w = enc.count - s_enc_win_start_count;
        const uint32_t dt_w_us  = sample_us - s_enc_win_start_us;

        const bool by_time  = dt_w_us >= ENC_VEL_UPDATE_US;
        const bool by_ticks = (dticks_w >=  ENC_VEL_MIN_TICKS) ||
                              (dticks_w <= -ENC_VEL_MIN_TICKS);

        if (by_time || by_ticks) {
            const float dt_w = (float)dt_w_us * 1.0e-6f;
            if (dt_w > 0.0f) {
                const float v_meas =
                    (float)dticks_w * ENC_METERS_PER_TICK / dt_w;
                float innov;
                if (!s_ekf.update_velocity(v_meas, &innov)) {
                    ++g_rej_v;
                }
            }
            s_enc_win_start_count = enc.count;
            s_enc_win_start_us    = sample_us;
            s_enc_last_update_us  = sample_us;
        }
    }

    // ── EKF update 2: Madgwick heading (with optional differential mode) ──
    // (C) On the first sample after the Madgwick warmup, capture yaw_offset
    // so the EKF heading is relative to startup orientation.
    if (s_yaw_warmup_left > 0) {
        --s_yaw_warmup_left;
    } else {
        if (DIFFERENTIAL_YAW_MODE && !s_yaw_offset_set) {
            s_yaw_offset     = s_latest_madgwick_yaw;
            s_yaw_offset_set = true;
        }
        const float yaw_meas = DIFFERENTIAL_YAW_MODE
            ? wrap_pi(s_latest_madgwick_yaw - s_yaw_offset)
            : s_latest_madgwick_yaw;
        float innov;
        if (!s_ekf.update_heading(yaw_meas, &innov)) {
            ++g_rej_yaw;
        }
    }

    // ── EKF update 3: forward acceleration ────────────────────────────────
    {
        float innov;
        if (!s_ekf.update_acceleration(motion_ax, &innov)) {
            ++g_rej_a;
        }
    }

    // ── (D) Sensor staleness flags ────────────────────────────────────────
    // Update each cycle so the CSV reflects the most recent state.
    const float now_s = (float)sample_us * 1.0e-6f;
    g_enc_stale = (now_s - (float)s_enc_last_update_us * 1.0e-6f) > SENSOR_TIMEOUT_S;
    g_mag_stale = MADGWICK_USE_MAG
        ? ((now_s - (float)s_last_mag_us * 1.0e-6f) > SENSOR_TIMEOUT_S)
        : false;
    g_imu_stale = false;   // by construction — we only run here when IMU fires

    publish_pose(sample_us);
}

// =====================================================================
// Core 0 entry points
// =====================================================================
void setup() {
    Serial.begin(921600);
    uint32_t t0 = millis();
    while (!Serial && (millis() - t0) < 5000) {}
    Serial.println(F("# embedded_ekf_full ready"));
    Serial.println(F("# t_us,px,py,theta,v,a,mw_yaw,delta,imu_n,enc_n,who,az,"
                     "stale_e,stale_m,rej_v,rej_y,rej_a"));

    s_ekf.init(0.0f);
    madgwick_init(MADGWICK_BETA);

    // Bring up the IMU first, in isolation.
    rp2040.fifo.push(1u);
    const uint32_t imu_ok = rp2040.fifo.pop();

    Serial.print(F("# IMU init "));
    Serial.print(imu_ok ? F("OK") : F("FAILED"));
    Serial.print(F("  WHO_AM_I=0x"));
    if (g_imu_who_am_i < 0x10U) Serial.print('0');
    Serial.println(g_imu_who_am_i, HEX);

    encoder_init();
}

void loop() {
    encoder_drain();

    while (rp2040.fifo.available()) {
        const uint32_t sample_us = rp2040.fifo.pop();
        on_imu_sample(sample_us);
    }

    // 5 Hz telemetry.
    static uint32_t s_last_print_us = 0;
    const uint32_t  now_us = time_us_32();
    if ((uint32_t)(now_us - s_last_print_us) >= 200000u) {
        s_last_print_us = now_us;

        EncoderState enc;
        encoder_snapshot(enc);

        Serial.print(g_pose_snap.imu_us);     Serial.print(',');
        Serial.print(g_pose_snap.px,        3); Serial.print(',');
        Serial.print(g_pose_snap.py,        3); Serial.print(',');
        Serial.print(g_pose_snap.theta,     4); Serial.print(',');
        Serial.print(g_pose_snap.v,         3); Serial.print(',');
        Serial.print(g_pose_snap.a,         3); Serial.print(',');
        Serial.print(s_latest_madgwick_yaw, 4); Serial.print(',');
        Serial.print(g_steering_angle,      4); Serial.print(',');
        Serial.print(s_imu_sample_count);       Serial.print(',');
        Serial.print(enc.count);                Serial.print(',');
        Serial.print(F("0x"));
        if (g_imu_who_am_i < 0x10U) Serial.print('0');
        Serial.print(g_imu_who_am_i, HEX);      Serial.print(',');
        Serial.print(s_latest_az,           3); Serial.print(',');
        Serial.print(g_enc_stale ? 1 : 0);      Serial.print(',');
        Serial.print(g_mag_stale ? 1 : 0);      Serial.print(',');
        Serial.print(g_rej_v);                  Serial.print(',');
        Serial.print(g_rej_yaw);                Serial.print(',');
        Serial.println(g_rej_a);
    }
}
