#include "mpu6500.h"
#include <Wire.h>
#include <math.h>
#include "../config.h"

// ── Register map ──────────────────────────────────────────────────────────────
static constexpr uint8_t REG_SMPLRT_DIV  = 0x19;
static constexpr uint8_t REG_CONFIG      = 0x1A;
static constexpr uint8_t REG_ACCEL_CFG   = 0x1C; // full-scale range
static constexpr uint8_t REG_PWR_MGMT_1  = 0x6B;
static constexpr uint8_t REG_PWR_MGMT_2  = 0x6C;
static constexpr uint8_t REG_WHO_AM_I    = 0x75;
static constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;

static constexpr uint8_t WHO_AM_I_MPU6500 = 0x70;

// ── Full-scale: ±2 g → sensitivity = 16384 LSB/g ─────────────────────────────
static constexpr float LSB_PER_G = 16384.0f;

bool MPU6500::begin() {
    uint8_t id = readReg(REG_WHO_AM_I);
    // Accept 0x70 (MPU-6500) or 0x68/0x71 (MPU-6050/6000/9250 variants)
    if (id != 0x70 && id != 0x68 && id != 0x71 && id != 0x73) return false;

    // Wake from sleep, use internal 8 MHz oscillator
    writeReg(REG_PWR_MGMT_1, 0x00);
    delay(10);

    // Sample rate divider: at 1 kHz gyro/accel output, SMPLRT_DIV=9 → 100 Hz
    // (we only read on demand, so this just sets the on-chip rate)
    writeReg(REG_SMPLRT_DIV, 9);

    // DLPF bandwidth = 42 Hz (low-pass to reduce noise)
    writeReg(REG_CONFIG, 0x03);

    // Accel full-scale ±2 g (AFS_SEL = 0b00)
    writeReg(REG_ACCEL_CFG, 0x00);

    // Enable only accelerometer, disable gyroscope to save power
    // STBY_XG | STBY_YG | STBY_ZG = bits 2-0 of PWR_MGMT_2
    writeReg(REG_PWR_MGMT_2, 0x07);

    initialised_ = true;
    return true;
}

AccelReading MPU6500::read() {
    AccelReading out{0.0f, false};
    if (!initialised_) return out;

    uint8_t raw[6];
    readBytes(REG_ACCEL_XOUT_H, raw, 6);

    int16_t ax = (int16_t)((raw[0] << 8) | raw[1]);
    int16_t ay = (int16_t)((raw[2] << 8) | raw[3]);
    int16_t az = (int16_t)((raw[4] << 8) | raw[5]);

    float gx = ax / LSB_PER_G;
    float gy = ay / LSB_PER_G;
    float gz = az / LSB_PER_G;

    // Subtract 1 g of gravity on whichever axis is dominant (wrist-worn, Z-down)
    // Rather than computing orientation, report deviation from static 1g baseline:
    // magnitude of total acceleration; subtract gravity component via:
    // movement = |a_total - 1g|  (distance from "still" magnitude)
    float total = sqrtf(gx * gx + gy * gy + gz * gz);
    out.magnitude = fabsf(total - 1.0f); // deviation from resting gravity vector
    out.valid = true;
    return out;
}

// ── Private helpers ───────────────────────────────────────────────────────────

void MPU6500::writeReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(MPU6500_ADDR);
    Wire.write(reg);
    Wire.write(val);
    Wire.endTransmission();
}

uint8_t MPU6500::readReg(uint8_t reg) {
    Wire.beginTransmission(MPU6500_ADDR);
    Wire.write(reg);
    Wire.endTransmission(false);
    Wire.requestFrom((uint8_t)MPU6500_ADDR, (uint8_t)1);
    return Wire.available() ? Wire.read() : 0;
}

void MPU6500::readBytes(uint8_t reg, uint8_t* buf, uint8_t len) {
    Wire.beginTransmission(MPU6500_ADDR);
    Wire.write(reg);
    Wire.endTransmission(false);
    Wire.requestFrom((uint8_t)MPU6500_ADDR, len);
    for (uint8_t i = 0; i < len && Wire.available(); i++) buf[i] = Wire.read();
}
