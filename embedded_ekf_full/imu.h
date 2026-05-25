// imu.h – LSM6DSOX + QMC5883P driver / Core 1 entry points (Steve variant).
//
// Same Core 1 design as the other sketches; the only API difference is
// that mag_read now returns all three axes for Madgwick MARG.
#pragma once

#include <stdint.h>

void i2c_imu_init();
bool imu_init();
void imu_interrupt_init();

// QMC5883P magnetometer
bool mag_init();
// Returns false if the chip didn't respond; otherwise fills x, y, z with
// the latest raw counts.  No DRDY gating on the QMC5883P — see imu.cpp.
bool mag_read(int16_t& x, int16_t& y, int16_t& z);

void setup1();
void loop1();

void imu_decode(const uint8_t raw[12],
                float& ax, float& ay, float& az,
                float& wx, float& wy, float& wz);
