#include "max30102.h"
#include <Wire.h>
#include <math.h>
#include "../config.h"

// ── Register map ──────────────────────────────────────────────────────────────
static constexpr uint8_t REG_INT_STATUS1   = 0x00;
static constexpr uint8_t REG_INT_ENABLE1   = 0x02;
static constexpr uint8_t REG_FIFO_WR_PTR  = 0x04;
static constexpr uint8_t REG_OVF_COUNTER  = 0x05;
static constexpr uint8_t REG_FIFO_RD_PTR  = 0x06;
static constexpr uint8_t REG_FIFO_DATA    = 0x07;
static constexpr uint8_t REG_FIFO_CONFIG  = 0x08;
static constexpr uint8_t REG_MODE_CONFIG  = 0x09;
static constexpr uint8_t REG_SPO2_CONFIG  = 0x0A;
static constexpr uint8_t REG_LED1_PA      = 0x0C; // Red
static constexpr uint8_t REG_LED2_PA      = 0x0D; // IR
static constexpr uint8_t REG_PART_ID      = 0xFF;
static constexpr uint8_t PART_ID_EXPECTED = 0x15;

// ── Public ────────────────────────────────────────────────────────────────────

bool MAX30102::begin() {
    if (readReg(REG_PART_ID) != PART_ID_EXPECTED) return false;
    if (!reset()) return false;
    delay(100);

    // FIFO: 8-sample averaging, rollover enabled, A_FULL threshold = 0
    // SMP_AVE[2:0]=011 → 8x, FIFO_ROLLOVER_EN=1, FIFO_A_FULL=0
    writeReg(REG_FIFO_CONFIG, 0b01110000);

    // SpO2 mode (mode = 0x03)
    writeReg(REG_MODE_CONFIG, 0x03);

    // SpO2 config: ADC range=16384 nA (11), SR=50 sps (000), PW=18-bit/411µs (11)
    // bits: 0_11_000_11 = 0x63
    writeReg(REG_SPO2_CONFIG, 0x63);

    // LED amplitude: 0x24 = 36 × 0.2 mA = 7.2 mA (mid-range for sleep)
    writeReg(REG_LED1_PA, 0x24);
    writeReg(REG_LED2_PA, 0x24);

    // Clear FIFO pointers
    writeReg(REG_FIFO_WR_PTR, 0x00);
    writeReg(REG_OVF_COUNTER, 0x00);
    writeReg(REG_FIFO_RD_PTR, 0x00);

    buf_len_      = 0;
    initialised_  = true;
    return true;
}

MaxReading MAX30102::read() {
    MaxReading out{0.0f, 0.0f, false};
    if (!initialised_) return out;

    // Append new FIFO samples onto the rolling buffer
    uint32_t tmp_red[64], tmp_ir[64];
    int n = drainFifo(tmp_red, tmp_ir, 64);
    if (n == 0) return out;

    // Shift buffer left to make room, then append
    int keep = (buf_len_ + n <= BUF_CAP) ? buf_len_ : (BUF_CAP - n);
    if (keep < buf_len_) {
        int shift = buf_len_ - keep;
        memmove(red_buf_, red_buf_ + shift, keep * sizeof(uint32_t));
        memmove(ir_buf_,  ir_buf_  + shift, keep * sizeof(uint32_t));
    }
    memcpy(red_buf_ + keep, tmp_red, n * sizeof(uint32_t));
    memcpy(ir_buf_  + keep, tmp_ir,  n * sizeof(uint32_t));
    buf_len_ = keep + n;

    // Need at least 2 s of samples for HR (2 s × 6.25 sps ≈ 12 samples)
    if (buf_len_ < 12) return out;

    // Finger-presence check: IR DC level should be > ~10 % of full-scale (18-bit)
    uint32_t ir_sum = 0;
    for (int i = 0; i < buf_len_; i++) ir_sum += ir_buf_[i];
    float ir_mean = (float)ir_sum / buf_len_;
    if (ir_mean < 25000) return out; // no finger

    out.heart_rate = computeHR(ir_buf_, buf_len_);
    out.spo2       = computeSpO2(red_buf_, ir_buf_, buf_len_);
    out.valid      = (out.heart_rate > 0.0f && out.spo2 > 0.0f);
    return out;
}

// ── Private helpers ───────────────────────────────────────────────────────────

void MAX30102::writeReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(MAX30102_ADDR);
    Wire.write(reg);
    Wire.write(val);
    Wire.endTransmission();
}

uint8_t MAX30102::readReg(uint8_t reg) {
    Wire.beginTransmission(MAX30102_ADDR);
    Wire.write(reg);
    Wire.endTransmission(false);
    Wire.requestFrom((uint8_t)MAX30102_ADDR, (uint8_t)1);
    return Wire.available() ? Wire.read() : 0;
}

void MAX30102::readBytes(uint8_t reg, uint8_t* buf, uint8_t len) {
    Wire.beginTransmission(MAX30102_ADDR);
    Wire.write(reg);
    Wire.endTransmission(false);
    Wire.requestFrom((uint8_t)MAX30102_ADDR, len);
    for (uint8_t i = 0; i < len && Wire.available(); i++) buf[i] = Wire.read();
}

bool MAX30102::reset() {
    writeReg(REG_MODE_CONFIG, 0x40); // RESET bit
    for (int i = 0; i < 100; i++) {
        delay(1);
        if (!(readReg(REG_MODE_CONFIG) & 0x40)) return true;
    }
    return false; // timeout
}

int MAX30102::drainFifo(uint32_t* red_out, uint32_t* ir_out, int max_samples) {
    uint8_t wr = readReg(REG_FIFO_WR_PTR) & 0x1F;
    uint8_t rd = readReg(REG_FIFO_RD_PTR) & 0x1F;
    int available = ((int)wr - (int)rd + 32) % 32;
    if (available == 0) return 0;
    int n = (available < max_samples) ? available : max_samples;

    for (int i = 0; i < n; i++) {
        uint8_t raw[6];
        readBytes(REG_FIFO_DATA, raw, 6);
        red_out[i] = ((uint32_t)(raw[0] & 0x03) << 16) | ((uint32_t)raw[1] << 8) | raw[2];
        ir_out[i]  = ((uint32_t)(raw[3] & 0x03) << 16) | ((uint32_t)raw[4] << 8) | raw[5];
    }
    return n;
}

// ── Heart-rate computation ────────────────────────────────────────────────────
// Effective sample rate after 8× averaging at 50 sps = 6.25 sps
static constexpr float SAMPLE_RATE = 6.25f;

float MAX30102::computeHR(const uint32_t* ir, int n) {
    if (n < 4) return 0.0f;

    // DC component (mean)
    double mean = 0;
    for (int i = 0; i < n; i++) mean += ir[i];
    mean /= n;

    // RMS of AC component → adaptive threshold
    double sum_sq = 0;
    for (int i = 0; i < n; i++) {
        double d = (double)ir[i] - mean;
        sum_sq += d * d;
    }
    double rms = sqrt(sum_sq / n);
    float threshold = (float)(mean + rms * 0.6); // 60 % of RMS above mean

    // Peak detection: local maximum above threshold, separated by ≥ MIN_PEAK_DIST
    // Min heart rate = 30 BPM → max peak interval = 2.0 s = 12.5 samples
    // Max heart rate = 200 BPM → min peak interval = 0.3 s = 1.9 samples → 2
    static constexpr int MIN_PEAK_DIST = 2;
    static constexpr int MAX_PEAKS = 64;
    int   peaks[MAX_PEAKS];
    int   peak_count = 0;
    int   last_peak  = -MIN_PEAK_DIST * 2;

    for (int i = 2; i < n - 2; i++) {
        if ((float)ir[i] > threshold &&
            ir[i] >= ir[i - 1] && ir[i] >= ir[i - 2] &&
            ir[i] >= ir[i + 1] && ir[i] >= ir[i + 2] &&
            (i - last_peak) >= MIN_PEAK_DIST) {
            if (peak_count < MAX_PEAKS) {
                peaks[peak_count++] = i;
            }
            last_peak = i;
        }
    }

    if (peak_count < 2) return 0.0f;

    // Average BPM from consecutive intervals, rejecting physiologically impossible ones
    float bpm_sum  = 0;
    int   bpm_valid = 0;
    for (int i = 1; i < peak_count; i++) {
        float interval = (float)(peaks[i] - peaks[i - 1]);
        float bpm = 60.0f * SAMPLE_RATE / interval;
        if (bpm >= 30.0f && bpm <= 200.0f) {
            bpm_sum += bpm;
            bpm_valid++;
        }
    }
    return (bpm_valid > 0) ? (bpm_sum / bpm_valid) : 0.0f;
}

// ── SpO2 computation ─────────────────────────────────────────────────────────
// Empirical formula from Maxim app note: SpO2 = -45.06·R² + 30.35·R + 94.85
float MAX30102::computeSpO2(const uint32_t* red, const uint32_t* ir, int n) {
    if (n < 4) return 0.0f;

    double dc_red = 0, dc_ir = 0;
    for (int i = 0; i < n; i++) { dc_red += red[i]; dc_ir += ir[i]; }
    dc_red /= n;
    dc_ir  /= n;

    if (dc_red < 1.0 || dc_ir < 1.0) return 0.0f;

    double ac_red_sq = 0, ac_ir_sq = 0;
    for (int i = 0; i < n; i++) {
        double dr = (double)red[i] - dc_red;
        double di = (double)ir[i]  - dc_ir;
        ac_red_sq += dr * dr;
        ac_ir_sq  += di * di;
    }
    double ac_red = sqrt(ac_red_sq / n);
    double ac_ir  = sqrt(ac_ir_sq  / n);
    if (ac_ir < 1.0) return 0.0f;

    double R    = (ac_red / dc_red) / (ac_ir / dc_ir);
    float  spo2 = (float)(-45.060 * R * R + 30.354 * R + 94.845);

    if (spo2 < 70.0f)  spo2 = 70.0f;
    if (spo2 > 100.0f) spo2 = 100.0f;
    return spo2;
}
