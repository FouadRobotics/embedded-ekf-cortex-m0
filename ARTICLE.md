# An Extended Kalman Filter, from scratch, on a Cortex-M0+

*Building a 5-state sensor-fusion EKF in C++ on a $25 microcontroller — no matrix library, no OS, no host, full determinism — and learning how Kalman filters actually work along the way.*

---

## Why bother writing my own?

There are dozens of mature Kalman filter implementations out there. `robot_localization` in ROS, `ekfNavINS` for INS, Eigen-based teaching codebases, MATLAB toolboxes. If I just wanted "an EKF running on my robot", I could pick one and configure it.

I did this differently because **the Kalman filter is one of those algorithms whose intuition only really sticks once you've built it yourself.** It's the same reason people teach themselves to write a compiler, or a TCP stack, or a hash table — the abstractions get in the way of the understanding. And the Kalman filter is one of those algorithms that genuinely matters:

- It's running on every mobile robot doing dead reckoning.
- It's inside the GPS/INS on aircraft and ships.
- It's the math underneath the IMU fusion in your phone.
- It's running on the embedded DSP coordinating the gyros and accelerometers on a missile.
- It's on satellites doing orbit determination.

The Kalman filter is one of the few pieces of mathematics that quietly underpins both modern robotics and modern warfare. **Understanding how it weights prediction against measurement — and what it does when sensors disagree, drift, fail, or noise out — isn't optional knowledge for anyone working with sensors.** It's the floor, not the ceiling.

So I built one from scratch. On a `$25` Arduino Nano RP2040 Connect (dual-core Cortex-M0+, 133 MHz, 264 KB SRAM). No `Eigen`. No matrix library at all. No Linux. No ROS. Hand-derived Jacobians, deterministic timing, the whole thing.

This is the write-up.

---

## Goals I held myself to

1. **Hand-derive the math.** Every Jacobian, every covariance propagation step. If I copy a formula, I have to be able to re-derive it on paper.
2. **No matrix library.** A 5-state filter is small enough that loops over `float A[5][5]` are fine. Forcing yourself to write the multiplications by hand teaches you exactly which terms are zero and which aren't.
3. **Run on the microcontroller.** Not a desktop simulation. The filter has to live inside the same `__not_in_flash_func` budget as everything else.
4. **Determinism.** No allocation in the hot path. No locks. No surprise stalls. The IMU fires at 416 Hz, and the EKF has to keep up forever.
5. **Three sensors, three update types.** Encoder velocity, magnetometer heading, IMU forward acceleration. Each one a scalar update, each one with its own measurement noise and its own innovation gate.

The code lives in [`embedded_ekf_full/`](./embedded_ekf_full) in this repo. Total: 11 files, around 1,500 lines of C++, all of it built around hand-written sparse matrix math.

---

## The journey — built in pieces, not all at once

The EKF in this post isn't the first thing I built. It's the last thing — the culmination of four sketches, each one focused on a single piece of the puzzle. Each sketch's *failures* motivated the next one. If you want to follow this from scratch, this is the order I'd recommend (and each step has its own public repo you can flash in 10 minutes):

### Step 1 — IMU + Madgwick, no fusion yet

**Repo:** [`imu-madgwick-plot`](https://github.com/FouadRobotics/imu-madgwick-plot)

Bring up the LSM6DSOX on the RP2040. Read raw accel and gyro. Run the Madgwick filter (IMU-only at this stage — gyro + accel, no mag). Watch the Serial Plotter and convince yourself the axis remap is right and the orientation tracking holds up.

**What this teaches:**
- The dual-core architecture: Core 1 owns the IMU bus and the DRDY ISR; Core 0 does everything else.
- The IMU's body frame is *not* the same as the vehicle frame. The six lines at the bottom of `imu_decode()` are the remap. Get this wrong and everything downstream is wrong.
- Madgwick uses the **gravity vector to bound pitch/roll drift** — but yaw still walks unboundedly because no sensor observes absolute heading yet.

**What it sets up:** the next step has to add an absolute heading reference. Enter the magnetometer.

### Step 2 — Magnetometer calibration

**Repo:** [`mag-calibrate`](https://github.com/FouadRobotics/mag-calibrate)

Add a QMC5883P over the same I²C bus. Rotate the robot through three full circles. The sketch captures hard-iron offsets and soft-iron scales for X and Y and prints them as `static constexpr float` lines you paste straight into the next EKF's `config.h`.

This step was supposed to be a five-minute job and ate three days because of a documentation bug nobody warns you about: **the QMC5883P shares the QMC5883L register map but uses different bit assignments inside CTRL1 and CTRL2.** The `0x1D` value every blog post recommends puts the QMC5883P in an invalid state where DRDY never fires. The MODE bit lives in CTRL2 bit 0, not CTRL1. After the soft reset you have to *re-write* CTRL2 = 0x01 or the chip stays in standby forever.

**What this teaches:**
- Datasheets lie. Variants of "the same chip" can have completely incompatible config bits.
- Diagnostic register dumps before calibration are mandatory — they catch standby-mode bugs in five seconds instead of after a 60-second rotation.
- The output of this sketch is data, not code. Four float constants flow into the next two repos.

### Step 3 — First EKF: unicycle, gyro direct, mag as a separate update

**Repo:** [`embedded-ekf-with-mag`](https://github.com/FouadRobotics/embedded-ekf-with-mag)

The first real EKF. State vector `[px, py, θ, v, b_gz]` — including an explicit **gyro bias state**. The motion model is unicycle: yaw rate from the gyro feeds the EKF directly as a control input. The magnetometer heading enters as a second scalar measurement update.

This is the textbook EKF you'd find in a robotics course. It works. It also taught me the single most important lesson of the whole project:

> **State observability isn't automatic. You can add a state to your filter and have it sit at its initial value forever because no measurement update touches it.**

The `b_gz` state has a `+dt` entry in column 4 of the predict-step Jacobian (it gets subtracted from gyro). But for the *Kalman gain* to update `b_gz`, there needs to be a measurement whose Jacobian has a non-zero entry in column 4. The encoder velocity update is `H = [0 0 0 1 0]` — no bias coupling. The magnetometer heading update is `H = [0 0 1 0 0]` — also no direct coupling, but the `P[θ, b_gz]` cross term grows during predict, and through that cross term the bias *eventually* converges.

**What this teaches:**
- Hand-derive every Jacobian and look at where the zeros are. The zeros tell you what's *not* observable.
- The textbook EKF is fragile: one wheel slip can spike the encoder velocity to several m/s and pull the state off truth for a full second. The next sketch fixes this.
- Putting the gyro directly into the EKF means the EKF has to absorb gyro noise *and* track bias *and* track heading, all at once. Decoupling these turned out to be the architectural unlock.

### Step 4 — This post: Madgwick before the EKF, Ackermann, robustness features

**Repo:** [`embedded-ekf-cortex-m0`](https://github.com/FouadRobotics/embedded-ekf-cortex-m0)

The final architecture, which is what the rest of this article describes in detail.

Three structural changes from step 3:

1. **Madgwick moves upstream of the EKF.** Instead of feeding the EKF raw gyro, I feed Madgwick the gyro + accel + mag, and feed the EKF a single absolute yaw measurement from Madgwick's quaternion. The EKF never sees the gyro at all. This means the EKF doesn't need a `b_gz` state — Madgwick absorbs the bias internally through its gradient-descent feedback. State drops from `[px, py, θ, v, b_gz]` to `[px, py, θ, v, a]`.
2. **Ackermann kinematics.** Yaw rate in the predict step is `v · tan(δ) / L`, where `δ` is the commanded steering and `L` is the wheelbase. The motor controller writes `δ` to a global; the EKF reads it as a control input.
3. **Five features from `robot_localization`** layered on top: dynamic process-noise scaling, Mahalanobis innovation gating, differential heading mode, per-sensor timeout flags, and acceleration as a measurement (not a control input). Each is small (a few lines each) but together they're what makes the filter actually robust to slip and sensor failures.

**What this teaches:**
- The architecture matters more than the math. Putting Madgwick *before* the EKF was a bigger accuracy improvement than any amount of `Q` and `R` tuning.
- Most of what makes `robot_localization` good in the field is not the EKF math — it's the 30 lines of gating, scaling, and staleness logic wrapped around the core update step.

---

The four repos are independent — each one builds and runs in isolation. But they share files: the same Madgwick code, the same IMU driver, the same encoder pipeline. If you fork them, you can move features between them and watch what changes.

---

## System architecture

The filter doesn't see the IMU directly. Three blocks sit in front of it:

```
       ┌──────────── Core 1 ────────────┐    ┌──────────── Core 0 ────────────┐
       │                                 │    │                                 │
       │  LSM6DSOX  ─INT1─►  ISR         │    │  ADC0/1 ─DMA─►  s_buf[2][]     │
       │  6-axis IMU @ 416 Hz            │    │  Encoder ADC ping-pong          │
       │                                 │    │                                 │
       │  QMC5883P  → mag, ~104 Hz       │    │  on_imu_sample():               │
       │                                 │    │   imu_decode  → body frame      │
       │  loop1():                       │    │   ↓                              │
       │   __wfi()  ── wait for DRDY     │    │   Madgwick MARG  → quaternion → │
       │   I²C burst → g_imu_dbl[slot]   │    │                       yaw       │
       │   __dmb(); flip slot            │ ──►│   ↓                              │
       │   fifo.push(sample_us)          │    │   gravity removal from ax       │
       └─────────────────────────────────┘    │   ↓                              │
                                              │   ┌─────── 5-state EKF ──────┐  │
                                              │   │  predict(δ, dt)            │ │
                                              │   │  update_velocity(v_enc)    │ │
                                              │   │  update_heading(yaw_mw)    │ │
                                              │   │  update_acceleration(ax)   │ │
                                              │   └────────────────────────────┘ │
                                              │           │                       │
                                              │           ▼                       │
                                              │     publish pose @ 5 Hz over USB  │
                                              └──────────────────────────────────┘
```

A few things to call out:

- **Core 1 only does I²C and timestamps.** Everything else lives on Core 0. Cross-core communication is a double-buffer plus a single-entry FIFO carrying the IMU sample timestamp. No locks.
- **Madgwick sits between the IMU and the EKF.** This is the architectural insight I lifted from [stevendaniluk/ghost](https://github.com/stevendaniluk/ghost), which itself follows the ROS convention: decouple orientation estimation (Madgwick) from kinematic state estimation (EKF). The EKF never sees the raw gyro. It sees Madgwick's filtered yaw as a measurement.
- **The encoder pipeline is a project on its own.** I wrote about the [hardware](https://medium.com/@ahmedfouadrobotics/building-a-diy-wheel-encoder-for-rc-car-odometry-no-encoder-ic-required-ba96576a02ee) and the [software comparator on the RP2040](https://medium.com/@ahmedfouadrobotics/wheel-encoder-v3-software-comparator-on-rp2040-and-why-timing-determinism-is-non-negotiable-8de7c927d015) separately. Short version: ADC ping-pong DMA at 250 kHz/channel, hysteresis comparator, 4× quadrature state machine, ~98 cm of wheel travel per 116 ticks on this robot.

---

## The state vector and what each element means

```
x = [px, py, θ, v, a]ᵀ
```

| element | meaning | unit |
|---|---|---|
| `px`, `py` | position in world frame | m |
| `θ` | heading, CCW from world +X | rad |
| `v` | body-forward velocity | m/s |
| `a` | body-forward acceleration | m/s² |

The choice of these five was deliberate. Three things to notice:

- **No gyro bias state.** Earlier iterations had one (`b_gz`). It turned out to be a trap: without an absolute heading reference, `b_gz` is unobservable and just sits at its initial value while θ drifts. With a heading reference (mag → Madgwick → yaw measurement), the bias is implicitly handled inside Madgwick. The EKF state stays leaner.
- **Acceleration is a state, not a control input.** This is the [`robot_localization`](http://wiki.ros.org/robot_localization) convention. Treating `a` as state instead of input means the IMU's forward acceleration becomes a *measurement* of `a` — which lets the filter detect inconsistencies between predicted and measured acceleration (slip, drift, vibration spikes).
- **The motion model is Ackermann, not unicycle.** Yaw rate is `v · tan(δ) / L`, where `δ` is the commanded steering angle and `L` is the wheelbase. Steering δ is read from a global written by whoever sends servo commands. If δ stays at 0 (differential drive or no steering hardware), the predict still works — the heading update from Madgwick picks up the slack.

---

## The predict step: where prediction lives

Continuous-time Ackermann dynamics:

```
ṗx = v · cos(θ)
ṗy = v · sin(θ)
θ̇  = v · tan(δ) / L
v̇  = a
ȧ  = 0    (constant-acceleration model — jerk goes into Q)
```

Forward-Euler discretisation:

```
px ← px + v · cos(θ) · dt
py ← py + v · sin(θ) · dt
θ  ← θ  + (v · tan(δ) / L) · dt
v  ← v  + a · dt
a  ← a
```

Now the part that took me longest to internalize: **the covariance also has to propagate**. The state estimate moves forward in time deterministically (according to the equations above), but the *uncertainty* about that estimate has to move too. That's `P` — the state covariance matrix.

For a linear system, `P_new = F · P · Fᵀ + Q`. For a non-linear system like ours, `F` is the Jacobian of the dynamics with respect to the state, evaluated at the current estimate. **This is the linearisation that makes it an *Extended* Kalman Filter** — we re-linearise at every step.

For our system, `F` is mostly zeros:

```
F  =  [[1, 0, -v·sin(θ)·dt, cos(θ)·dt,     0 ],
       [0, 1,  v·cos(θ)·dt, sin(θ)·dt,     0 ],
       [0, 0,            1, tan(δ)·dt / L, 0 ],
       [0, 0,            0,             1, dt ],
       [0, 0,            0,             0,  1 ]]
```

Only 10 non-trivial entries out of 25. The textbook way to compute `F · P · Fᵀ` is two nested loops over a 5×5×5 product — roughly 250 multiplies. The hand-written sparse version exploits the structure and does it in about 60. On a Cortex-M0+ with no FPU and softfloat, that's the difference between 30 µs and 120 µs per predict step. The whole filter runs in around 50 µs end-to-end:

```cpp
// Step (i): T = F · P,  exploiting F's sparsity row by row
for (int j = 0; j < N; ++j) {
    T[0][j] = P[0][j] + Ja * P[2][j] + Jb * P[3][j];
    T[1][j] = P[1][j] + Jc * P[2][j] + Jd * P[3][j];
    T[2][j] = P[2][j] + Je * P[3][j];
    T[3][j] = P[3][j] + Jf * P[4][j];
    T[4][j] = P[4][j];
}
// Step (ii): P' = T · Fᵀ,  same pattern transposed
```

Finally we add the process noise `Q · dt` to the diagonal:

```cpp
P[2][2] += EKF_Q_THETA * dt * dyn_scale;
P[3][3] += EKF_Q_V     * dt * dyn_scale;
P[4][4] += EKF_Q_A     * dt * dyn_scale;
```

`Q` is what the filter *believes* about the noise driving each state. Higher `Q` means "I don't trust my prediction much — pay attention to the measurements". Lower `Q` means "I trust the model — ignore measurement noise". **This is half of the prediction-vs-measurement weighting question.** The other half is `R`, which we'll see in a moment.

The `dyn_scale = 1 + DYNAMIC_Q_GAIN · |v|` is one of the five things I lifted from `robot_localization`. The idea: at high speeds the model breaks down (slip, lateral dynamics, unmodelled forces). So the filter should *believe its own predictions less* when going fast. Process noise grows linearly with speed.

---

## Measurement updates: where the sensors push back

Three sensors, three scalar updates. Each update follows the same pattern:

```
y = z - H · x        // innovation (measurement minus prediction)
S = H · P · Hᵀ + R   // innovation covariance
K = P · Hᵀ / S       // Kalman gain
x ← x + K · y        // update state
P ← (I - K · H) · P  // update covariance
```

For scalar updates with `H = e_kᵀ` (a single row of the identity), this simplifies enormously. The Kalman gain is just `K[i] = P[i][k] / S`. No matrix inverse — just one float division.

Here's the velocity update in full. Read it once and you'll see most Kalman implementations afterwards differently:

```cpp
float __not_in_flash_func(EKF::update_velocity)(float v_meas) {
    const float y = v_meas - x[3];          // innovation
    const float S = P[3][3] + EKF_R_V;       // 1×1 innovation covariance
    const float inv_S = 1.0f / S;

    float K[N];
    for (int i = 0; i < N; ++i) K[i] = P[i][3] * inv_S;

    for (int i = 0; i < N; ++i) x[i] += K[i] * y;

    // P ← P - K · row_3_of_P
    float row3[N];
    for (int j = 0; j < N; ++j) row3[j] = P[3][j];
    for (int i = 0; i < N; ++i) {
        for (int j = 0; j < N; ++j) P[i][j] -= K[i] * row3[j];
    }
    return y;
}
```

The three updates differ only in which row/column of `P` is used and which value of `R` (measurement noise):

| Update | `H` | `R` | What it does |
|---|---|---|---|
| `update_velocity(v)` | `[0 0 0 1 0]` | `EKF_R_V = 4e-4` (m/s)² | Pulls `v` toward encoder reading |
| `update_heading(ψ)` | `[0 0 1 0 0]` | `EKF_R_YAW = 7.6e-3` rad² | Pulls `θ` toward Madgwick yaw |
| `update_acceleration(a)` | `[0 0 0 0 1]` | `EKF_R_A = 4e-2` (m/s²)² | Pulls `a` toward IMU forward accel |

**This is the other half of the prediction-vs-measurement weighting.** `R` says how much I trust each sensor. Small `R` → "trust this sensor — move the state to match it". Large `R` → "ignore this sensor — keep the prediction". The Kalman gain `K` is the algebraic ratio of how much to listen to the prediction (`P`) versus the measurement (`R`):

```
K = P / (P + R)
```

When `P >> R` (prediction uncertain, sensor confident): `K → 1`, state snaps to measurement.
When `P << R` (prediction confident, sensor noisy): `K → 0`, measurement is ignored.

That single algebraic line is the whole intuition of the Kalman filter. Everything else is bookkeeping around that ratio.

---

## How different sensors play different roles

This is where the filter starts feeling less like math and more like an architecture decision.

**Encoder** — tells you velocity, *not* position. And only along the body-forward axis. Encoder readings come every 50 ms in this build (sliding window — see the [encoder write-up](https://medium.com/@ahmedfouadrobotics/wheel-encoder-v3-software-comparator-on-rp2040-and-why-timing-determinism-is-non-negotiable-8de7c927d015) for why per-cycle Δticks fails at 416 Hz). It's accurate when wheels don't slip, drifts long-term if they do.

**Madgwick yaw** — tells you absolute heading. Comes from fusing gyro (high-rate, drifty) with accel (bounded, slow) and mag (absolute reference but noisy). The EKF doesn't see the gyro at all — Madgwick has already integrated it and bounded its drift with the accelerometer and magnetometer.

**IMU forward acceleration** — tells you instantaneous acceleration. Useful between encoder updates (encoder is 20 Hz; IMU is 416 Hz). Lets the filter track velocity changes during the 50 ms gaps. Heavily corrupted by vibration and gravity coupling — the filter only believes it within a few sigma.

Each sensor has its own failure mode:

- **Encoder fails on wheel slip.** When that happens, Mahalanobis gating drops the bad measurement.
- **Magnetometer fails near metal or motors.** Differential mode (capture initial heading as offset) hides static distortion.
- **IMU accel fails on vibration spikes.** Same Mahalanobis gate, plus the gravity-removal step using Madgwick's orientation.

**Mahalanobis gating** — feature 2 lifted from `robot_localization`. Drop any scalar measurement whose squared innovation `y² > 25 · S`. That's roughly a 5-σ gate (chi-squared, 1 DOF). The filter counts every rejection and exposes it in the CSV (`rej_v`, `rej_yaw`, `rej_a`). If those numbers climb during normal driving, a sensor has gone bad — diagnostic, not just a guard.

---

## The five features I lifted from robot_localization

The whole point of `robot_localization` is robust sensor fusion. It does five specific things on top of the textbook EKF that turn out to matter a lot in practice:

1. **Dynamic process noise scaling.** `Q_new = Q_base · (1 + gain · |v|)`. The filter trusts its prediction less when moving fast.
2. **Mahalanobis innovation gating.** Drop any measurement more than 5-σ from prediction.
3. **Differential mode for absolute sensors.** Treat the first reading as offset; subsequent readings are deltas. Bypasses unknown DC bias in the mag.
4. **Per-sensor staleness flags.** If a sensor hasn't reported within `SENSOR_TIMEOUT_S`, flag it in telemetry. Lets you spot a dead sensor without polluting state.
5. **Acceleration as a measurement, not a control input.** Lets the filter cross-check IMU accel against velocity changes from the encoder.

All five fit in around 30 extra lines of code. The original textbook EKF is maybe 200 lines. The "robust" version is 230. That's the ratio between the two — most of what makes `robot_localization` robust is small.

---

## What it costs on the MCU

| Metric | Cost |
|---|---|
| Flash | ~85 KB |
| SRAM | ~6 KB (most of it the `Q`/`P` matrices and the double buffers) |
| Per-IMU-sample CPU | ~50 µs total: decode (5 µs) + Madgwick (15 µs) + predict (20 µs) + three updates (10 µs) |
| IMU period @ 416 Hz | 2.4 ms |
| Headroom | ~98% — the Cortex-M0+ at 133 MHz is barely warm |

Nothing here required heroic optimisation. Sparse Jacobians done by hand instead of `Eigen::MatrixXd`, RAM-resident hot path (`__not_in_flash_func`) to avoid XIP flash misses, no allocation, and that's it. The filter runs 100× faster than the IMU samples.

---

## What I actually learned

Writing the math out twice — once as derivation, once as C — is what made it stick. A few specific things:

- **The Kalman gain is just a ratio.** `K = P / (P + R)`. The whole filter is bookkeeping around that one expression. Everything else (Jacobians, covariance propagation, gating) is plumbing.
- **Q is not noise — it's *what you say* about the noise.** Tuning Q is telling the filter how much to distrust its own dynamics model. Set it too low and the filter ignores real disturbances. Set it too high and it noises out the prediction. Allan variance is the principled way to set it; trial and error is the pragmatic way.
- **State observability is the part nobody teaches you to check.** I had a `b_gz` state for two weeks before realising no measurement update touches it. The filter would happily report a "best estimate" of gyro bias that was always exactly the initial value. **Adding a state to your model doesn't make it observable** — you need a measurement whose Jacobian has a non-zero entry in that column.
- **Mahalanobis gating is mandatory, not optional.** Without it, one wheel slip can spike the encoder velocity to 3.5 m/s and pull the state off truth for a full second of recovery. With it, the bad sample is dropped, the rejection counter ticks up, and the state stays correct.
- **The architecture matters more than the math.** Putting Madgwick *before* the EKF (instead of feeding the EKF raw gyro) gave a bigger accuracy improvement than any amount of tuning. That's `robot_localization`'s structural advantage, and it ports to an MCU just fine.

---

## What's next

This is one stop in a longer series. The full progression goes:

1. *Hello, IMU* — raw LSM6DSOX bring-up, watching gyro drift
2. *The Madgwick filter* — IMU-only orientation
3. *Magnetometer calibration* — hard iron, soft iron, the QMC5883P register-layout bug that ate three days
4. *Madgwick MARG* — adding the mag, getting absolute heading
5. *Wheel encoders* — covered [here](https://medium.com/@ahmedfouadrobotics/building-a-diy-wheel-encoder-for-rc-car-odometry-no-encoder-ic-required-ba96576a02ee) and [here](https://medium.com/@ahmedfouadrobotics/wheel-encoder-v3-software-comparator-on-rp2040-and-why-timing-determinism-is-non-negotiable-8de7c927d015)
6. *Dead reckoning, no EKF* — closing the loop and showing the error
7. **This post** — the EKF itself, with mag fusion
8. (Bonus) *What does `robot_localization` do that I don't?* — comparing to the ROS package
9. (Bonus) *Ackermann + Mahalanobis on an MCU* — the architecture in this post

Future work I haven't done yet:
- Allan variance characterisation of *this* unit's IMU to refit `Q` properly
- Static bias calibration at startup (two-second stillness average) — a simple win
- 3-D tumbling-sphere mag calibration (current is 2-D circle, good enough but not great)

---

## Code

Everything is at [`embedded_ekf_full/`](./embedded_ekf_full) in this repo. Flash the sketch in the Arduino IDE with the [earlephilhower arduino-pico](https://github.com/earlephilhower/arduino-pico) core selected, open the Serial Monitor at 921600, drive the robot, and read the CSV.

The five `robot_localization` features are all toggleable through `config.h` — set `DYNAMIC_Q_GAIN = 0`, raise `MAHA_GATE_SQ` to a huge number, set `DIFFERENTIAL_YAW_MODE = false`, and you'll see the baseline EKF behaviour the textbooks describe. Then turn them back on one at a time and watch what changes. That comparison was the most instructive part of building this for me, and it's faster to do interactively than to read about.

---

*If you got value out of this, the wheel-encoder posts that feed into the same robot are the natural prequel:*

*— [Building a DIY wheel encoder for RC car odometry — no encoder IC required](https://medium.com/@ahmedfouadrobotics/building-a-diy-wheel-encoder-for-rc-car-odometry-no-encoder-ic-required-ba96576a02ee)*

*— [Wheel encoder v3: software comparator on RP2040, and why timing determinism is non-negotiable](https://medium.com/@ahmedfouadrobotics/wheel-encoder-v3-software-comparator-on-rp2040-and-why-timing-determinism-is-non-negotiable-8de7c927d015)*
