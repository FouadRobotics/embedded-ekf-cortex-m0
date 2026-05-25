// imu.cpp – LSM6DSOX + QMC5883P driver, Core 1 hot path (Steve variant).
//
// Same architecture as the other sketches.  Two differences:
//   • mag_read returns X, Y, Z (6 bytes) for Madgwick MARG.
//   • The mag double buffer is sized [2][3].

#include <Arduino.h>
#include "hardware/i2c.h"
#include "hardware/gpio.h"
#include "hardware/sync.h"
#include "pico/time.h"
#include "config.h"
#include "globals.h"
#include "imu.h"

// ── Module-private ISR state ──────────────────────────────────────────────
static volatile bool     s_imu_drdy_flag = false;
static volatile uint32_t s_imu_drdy_us   = 0;

// ── Low-level I2C helpers ─────────────────────────────────────────────────
static void i2c_write_reg(uint8_t addr, uint8_t reg, uint8_t val) {
    uint8_t buf[2] = {reg, val};
    i2c_write_blocking(IMU_I2C_INST, addr, buf, 2, false);
}

static void i2c_read_regs(uint8_t addr, uint8_t reg, uint8_t *dst, size_t len) {
    i2c_write_blocking(IMU_I2C_INST, addr, &reg, 1, true);
    i2c_read_blocking (IMU_I2C_INST, addr, dst, len, false);
}

static void imu_write_reg(uint8_t reg, uint8_t val) {
    i2c_write_reg(IMU_I2C_ADDR, reg, val);
}
static void imu_read_regs(uint8_t reg, uint8_t *dst, size_t len) {
    i2c_read_regs(IMU_I2C_ADDR, reg, dst, len);
}

// ── I2C bus recovery (same as previous sketches) ──────────────────────────
static void i2c_bus_recover() {
    gpio_init(IMU_SCL_PIN);
    gpio_init(IMU_SDA_PIN);
    gpio_set_dir(IMU_SCL_PIN, GPIO_OUT);
    gpio_put(IMU_SCL_PIN, 1);
    gpio_set_dir(IMU_SDA_PIN, GPIO_IN);
    gpio_pull_up(IMU_SDA_PIN);
    sleep_us(10);
    for (int i = 0; i < 9 && gpio_get(IMU_SDA_PIN) == 0; ++i) {
        gpio_put(IMU_SCL_PIN, 0); sleep_us(5);
        gpio_put(IMU_SCL_PIN, 1); sleep_us(5);
    }
    gpio_put(IMU_SCL_PIN, 0);  sleep_us(5);
    gpio_set_dir(IMU_SDA_PIN, GPIO_OUT);
    gpio_put(IMU_SDA_PIN, 0);  sleep_us(5);
    gpio_put(IMU_SCL_PIN, 1);  sleep_us(5);
    gpio_put(IMU_SDA_PIN, 1);  sleep_us(10);
}

void i2c_imu_init() {
    i2c_bus_recover();
    sleep_ms(5);
    i2c_init(IMU_I2C_INST, IMU_I2C_BAUD);
    gpio_set_function(IMU_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(IMU_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(IMU_SDA_PIN);
    gpio_pull_up(IMU_SCL_PIN);
}

bool imu_init() {
    imu_write_reg(LSM6DSOX_CTRL3_C, 0x01U);
    sleep_ms(50);

    uint8_t who = 0;
    for (int attempt = 0; attempt < 3; ++attempt) {
        imu_read_regs(LSM6DSOX_WHO_AM_I, &who, 1);
        if (who == 0x6CU) break;
        sleep_ms(10);
    }
    g_imu_who_am_i = who;
    if (who != 0x6CU) return false;

    imu_write_reg(LSM6DSOX_CTRL9_XL, 0x02U);
    imu_write_reg(LSM6DSOX_CTRL3_C, CTRL3_C_VAL);
    imu_write_reg(LSM6DSOX_CTRL4_C, CTRL4_C_VAL);
    imu_write_reg(LSM6DSOX_CTRL1_XL, CTRL1_XL_VAL);
    imu_write_reg(LSM6DSOX_CTRL2_G,  CTRL2_G_VAL);
    imu_write_reg(LSM6DSOX_COUNTER_BDR_REG1, COUNTER_BDR_VAL);
    imu_write_reg(LSM6DSOX_INT1_CTRL, INT1_CTRL_VAL);
    return true;
}

// ── DRDY ISR ─────────────────────────────────────────────────────────────
static void imu_drdy_callback(uint gpio, uint32_t events) {
    (void)gpio; (void)events;
    s_imu_drdy_us   = time_us_32();
    s_imu_drdy_flag = true;
}

void imu_interrupt_init() {
    pinMode(IMU_INT1_PIN, INPUT);
    gpio_set_irq_enabled_with_callback(
        IMU_INT1_PIN, GPIO_IRQ_EDGE_RISE, true, imu_drdy_callback);
}

// ── QMC5883P magnetometer ────────────────────────────────────────────────
bool mag_init() {
    {
        uint8_t probe = QMC_CTRL2;
        if (i2c_write_blocking(IMU_I2C_INST, MAG_I2C_ADDR, &probe, 1, false) < 0)
            return false;
    }

    i2c_write_reg(MAG_I2C_ADDR, QMC_CTRL2, 0x80U);   // soft reset
    sleep_ms(10);
    i2c_write_reg(MAG_I2C_ADDR, QMC_SET_RST, 0x01U);
    i2c_write_reg(MAG_I2C_ADDR, QMC_CTRL1,  QMC_CTRL1_VAL);
    i2c_write_reg(MAG_I2C_ADDR, QMC_CTRL2,  QMC_CTRL2_VAL); // MODE=continuous
    sleep_ms(5);
    return true;
}

// Read all six output bytes (X_L, X_H, Y_L, Y_H, Z_L, Z_H).  Returns true
// unconditionally — the QMC5883P DRDY behaviour with CTRL1=0x05 doesn't
// gate cleanly, so we accept the small risk of one stale sample re-read.
bool mag_read(int16_t& x, int16_t& y, int16_t& z) {
    uint8_t buf[6];
    i2c_read_regs(MAG_I2C_ADDR, QMC_XOUT_L, buf, 6);
    x = (int16_t)((uint16_t)buf[0] | ((uint16_t)buf[1] << 8));
    y = (int16_t)((uint16_t)buf[2] | ((uint16_t)buf[3] << 8));
    z = (int16_t)((uint16_t)buf[4] | ((uint16_t)buf[5] << 8));
    return true;
}

// ── IMU decode: 12-byte burst → SI units → vehicle frame ─────────────────
// Mounting: IMU +X=LEFT, +Y=BACKWARD, +Z=UP.
// Vehicle frame: +X forward, +Y left, +Z up.
void imu_decode(const uint8_t raw[12],
                float& ax, float& ay, float& az,
                float& wx, float& wy, float& wz) {
    const int16_t gx_raw = (int16_t)((uint16_t)raw[0]  | ((uint16_t)raw[1]  << 8));
    const int16_t gy_raw = (int16_t)((uint16_t)raw[2]  | ((uint16_t)raw[3]  << 8));
    const int16_t gz_raw = (int16_t)((uint16_t)raw[4]  | ((uint16_t)raw[5]  << 8));
    const int16_t ax_raw = (int16_t)((uint16_t)raw[6]  | ((uint16_t)raw[7]  << 8));
    const int16_t ay_raw = (int16_t)((uint16_t)raw[8]  | ((uint16_t)raw[9]  << 8));
    const int16_t az_raw = (int16_t)((uint16_t)raw[10] | ((uint16_t)raw[11] << 8));

    const float imu_wx = (float)gx_raw * IMU_GYRO_SCALE;
    const float imu_wy = (float)gy_raw * IMU_GYRO_SCALE;
    const float imu_wz = (float)gz_raw * IMU_GYRO_SCALE;
    const float imu_ax = (float)ax_raw * IMU_ACC_SCALE;
    const float imu_ay = (float)ay_raw * IMU_ACC_SCALE;
    const float imu_az = (float)az_raw * IMU_ACC_SCALE;

    ax = -imu_ay;   ay = imu_ax;   az =  imu_az;
    wx = -imu_wy;   wy = imu_wx;   wz =  imu_wz;
}

// ── Core 1 entry points ───────────────────────────────────────────────────
void setup1() {
    rp2040.fifo.pop();

    i2c_imu_init();
    bool ok = imu_init();
    if (!ok) {
        i2c_deinit(IMU_I2C_INST);
        sleep_ms(20);
        i2c_imu_init();
        ok = imu_init();
    }
    __dmb();
    rp2040.fifo.push(ok ? 1u : 0u);

    if (!ok) {
        pinMode(LED_BUILTIN, OUTPUT);
        while (true) {
            digitalWrite(LED_BUILTIN, HIGH); delay(100);
            digitalWrite(LED_BUILTIN, LOW);  delay(100);
        }
    }

    imu_interrupt_init();
    mag_init();   // non-fatal
}

void loop1() {
    __wfi();
    if (!s_imu_drdy_flag) return;
    s_imu_drdy_flag = false;

    uint32_t sample_us = s_imu_drdy_us;

    // IMU burst read (12 B, ~293 µs at 400 kHz).
    uint8_t slot = g_imu_write_slot;
    imu_read_regs(LSM6DSOX_OUTX_L_G, g_imu_dbl[slot], 12);
    __dmb();
    g_imu_write_slot = slot ^ 1u;

    // Magnetometer read every MAG_DIVIDER IMU samples.
    static uint8_t s_mag_div = 0;
    if (++s_mag_div >= MAG_DIVIDER) {
        s_mag_div = 0;
        int16_t mx, my, mz;
        if (mag_read(mx, my, mz)) {
            uint8_t mslot = g_mag_write_slot;
            g_mag_dbl[mslot][0] = mx;
            g_mag_dbl[mslot][1] = my;
            g_mag_dbl[mslot][2] = mz;
            __dmb();
            g_mag_write_slot = mslot ^ 1u;
            g_mag_ready = true;
        }
    }

    rp2040.fifo.push_nb(sample_us);
}
