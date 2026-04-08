#pragma once
#include <cstdint>

struct MaxReading {
    float   heart_rate; // BPM, 0 = not enough data
    float   spo2;       // %, 0 = not enough data
    bool    valid;      // false if sensor not responding or finger absent
};

class MAX30102 {
public:
    bool       begin();
    MaxReading read();

private:
    // ── Register helpers ─────────────────────────────────────────────────────
    void     writeReg(uint8_t reg, uint8_t val);
    uint8_t  readReg(uint8_t reg);
    void     readBytes(uint8_t reg, uint8_t* buf, uint8_t len);
    bool     reset();

    // ── FIFO management ──────────────────────────────────────────────────────
    int  drainFifo(uint32_t* red_out, uint32_t* ir_out, int max_samples);

    // ── Signal processing ────────────────────────────────────────────────────
    float computeHR(const uint32_t* ir, int n);
    float computeSpO2(const uint32_t* red, const uint32_t* ir, int n);

    // ── Rolling accumulation buffer ──────────────────────────────────────────
    // Effective sample rate: 50 sps / 8 avg = ~6.25 sps.
    // Store up to 16 cycles × ~31 samples/cycle = ~500 samples ≈ 80 s.
    static constexpr int BUF_CAP = 512;
    uint32_t red_buf_[BUF_CAP]{};
    uint32_t ir_buf_[BUF_CAP]{};
    int      buf_len_ = 0;
    bool     initialised_ = false;
};
