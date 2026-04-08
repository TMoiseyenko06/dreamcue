#include "drv2605l.h"
#include <Wire.h>
#include "../config.h"

// ── Register map ──────────────────────────────────────────────────────────────
static constexpr uint8_t REG_STATUS          = 0x00;
static constexpr uint8_t REG_MODE            = 0x01;
static constexpr uint8_t REG_LIBRARY_SEL     = 0x03;
static constexpr uint8_t REG_WAVEFORM_SEQ0   = 0x04; // slots 0-7 at 0x04-0x0B
static constexpr uint8_t REG_GO              = 0x0C;
static constexpr uint8_t REG_RATED_VOLTAGE   = 0x16;
static constexpr uint8_t REG_OD_CLAMP        = 0x17;
static constexpr uint8_t REG_FEEDBACK_CTRL   = 0x1A;
static constexpr uint8_t REG_CTRL3           = 0x1C;

// ── LRA waveform pause encoding ───────────────────────────────────────────────
// 0x80 | (ms / 10) → max single pause 1270 ms
static constexpr uint8_t PAUSE_1000 = 0x80 | 100;
static constexpr uint8_t SEQ_END    = 0x00;

// ── Public ────────────────────────────────────────────────────────────────────

bool DRV2605L::begin() {
    // Exit standby
    writeReg(REG_MODE, 0x00);
    delay(5);

    // Library 6 = LRA; library 1-5 = ERM.  Change to 1 if using ERM motor.
    writeReg(REG_LIBRARY_SEL, 0x06);

    // FEEDBACK_CONTROL: LRA mode (bit 7=1), BEMF gain, brake factor
    // 0xB6 = 1_011_0_110 → LRA=1, FB_BRAKE_FACTOR=011, LOOP_GAIN=10, BEMF_GAIN=10
    writeReg(REG_FEEDBACK_CTRL, 0xB6);

    // CONTROL3: LRA open-loop (AUTO_CAL), data format ERM/LRA
    // 0xA0 = 1010_0000 → NG_THRESH=10, ERM_OPEN_LOOP=0, SUPPLY_COMP_DIS=0, ...
    writeReg(REG_CTRL3, 0xA0);

    // Rated voltage for a typical 2.0 V LRA: 0x3E
    // Formula: RATED_VOLTAGE = Vrms × 255 / 3.6V ≈ 2.0 × 255 / 3.6 ≈ 142 = 0x8E
    // Adjust for your LRA rated voltage.
    writeReg(REG_RATED_VOLTAGE, 0x3E);

    // OD clamp: max instantaneous voltage ≈ 2.2 V → 0x8C
    writeReg(REG_OD_CLAMP, 0x8C);

    initialised_ = true;
    return true;
}

// ── Stage 1: 3 gentle pulses, ~2 s apart, total ≈ 6 s ───────────────────────
// Sequencer slots (max 8):
//   [pulse] [1 s pause] [1 s pause] [pulse] [1 s pause] [1 s pause] [pulse] [END]
void DRV2605L::playSoftCue() {
    if (!initialised_) return;
    const uint8_t seq[] = {
        WAVE_SOFT_PULSE, PAUSE_1000, PAUSE_1000,
        WAVE_SOFT_PULSE, PAUSE_1000, PAUSE_1000,
        WAVE_SOFT_PULSE, SEQ_END
    };
    playSequence(seq, 8);
}

// ── Stage 2: 3 sharp clicks, 0.5 s apart ─────────────────────────────────────
void DRV2605L::playMediumCue() {
    if (!initialised_) return;
    const uint8_t pause_500 = 0x80 | 50; // 500 ms
    const uint8_t seq[] = {
        WAVE_MEDIUM_CLICK, pause_500,
        WAVE_MEDIUM_CLICK, pause_500,
        WAVE_MEDIUM_CLICK, SEQ_END,
        SEQ_END, SEQ_END
    };
    playSequence(seq, 8);
}

// ── Stage 3: sustained buzz ───────────────────────────────────────────────────
void DRV2605L::playWakeCue() {
    if (!initialised_) return;
    const uint8_t seq[] = {
        WAVE_WAKE_BUZZ, SEQ_END,
        SEQ_END, SEQ_END,
        SEQ_END, SEQ_END,
        SEQ_END, SEQ_END
    };
    playSequence(seq, 8);
}

// ── Private helpers ───────────────────────────────────────────────────────────

void DRV2605L::writeReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(DRV2605L_ADDR);
    Wire.write(reg);
    Wire.write(val);
    Wire.endTransmission();
}

uint8_t DRV2605L::readReg(uint8_t reg) {
    Wire.beginTransmission(DRV2605L_ADDR);
    Wire.write(reg);
    Wire.endTransmission(false);
    Wire.requestFrom((uint8_t)DRV2605L_ADDR, (uint8_t)1);
    return Wire.available() ? Wire.read() : 0;
}

void DRV2605L::playSequence(const uint8_t* slots, uint8_t count) {
    // Mode: internal trigger (0x00, already set in begin)
    writeReg(REG_MODE, 0x00);

    // Write 8 waveform slots starting at REG_WAVEFORM_SEQ0
    Wire.beginTransmission(DRV2605L_ADDR);
    Wire.write(REG_WAVEFORM_SEQ0);
    for (uint8_t i = 0; i < 8; i++) {
        Wire.write(i < count ? slots[i] : SEQ_END);
    }
    Wire.endTransmission();

    // Trigger playback
    writeReg(REG_GO, 0x01);
}
