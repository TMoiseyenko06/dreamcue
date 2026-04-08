#pragma once
#include <cstdint>

// ── I2C ──────────────────────────────────────────────────────────────────────
static constexpr int     SDA_PIN          = 4;   // D4
static constexpr int     SCL_PIN          = 5;   // D5
static constexpr int     MAX30102_INT_PIN = 3;   // D3 — active-low, data-ready
static constexpr uint32_t I2C_FREQ        = 400000;

// ── Device addresses ─────────────────────────────────────────────────────────
static constexpr uint8_t MAX30102_ADDR = 0x57;
static constexpr uint8_t MPU6500_ADDR  = 0x68;
static constexpr uint8_t DRV2605L_ADDR = 0x5A;

// ── Main cycle ────────────────────────────────────────────────────────────────
static constexpr uint32_t CYCLE_MS = 5000; // ESP32 wakes every 5 s

// ── Classifier ────────────────────────────────────────────────────────────────
// Rolling window covers WINDOW_SIZE * CYCLE_MS = 60 s
static constexpr int CLASSIFIER_WINDOW = 12;

// Minimum time in sleep before REM is considered credible (90 min)
static constexpr uint32_t REM_ONSET_MIN_MS = 90UL * 60UL * 1000UL;

// ── Cue escalation ────────────────────────────────────────────────────────────
static constexpr uint32_t OBSERVATION_MS = 60000;  // watch window after each cue
static constexpr uint32_t COOLDOWN_MS    = 120000; // 2 min before next cue attempt

// ── Movement thresholds (g) ──────────────────────────────────────────────────
static constexpr float ACCEL_MOVE_THRESHOLD = 0.05f; // any wrist movement
static constexpr float ACCEL_REM_MAX        = 0.02f; // muscle atonia ceiling

// ── Heart-rate thresholds (BPM) ──────────────────────────────────────────────
static constexpr float HR_DEEP_MAX = 55.0f;  // deep sleep: very slow
static constexpr float HR_REM_MIN  = 50.0f;
static constexpr float HR_REM_MAX  = 80.0f;
static constexpr float HR_VAR_REM_MIN = 2.0f; // BPM std-dev: REM > deep

// ── DRV2605L waveform IDs (TI ROM library) ───────────────────────────────────
// Library 6 (LRA): effect IDs are the same numbering as ERM but tuned for LRA.
// Tune these for your specific LRA motor.
static constexpr uint8_t WAVE_SOFT_PULSE  = 7;  // Soft Bump – 100 %
static constexpr uint8_t WAVE_MEDIUM_CLICK = 4;  // Sharp Click – 100 %
static constexpr uint8_t WAVE_WAKE_BUZZ   = 47; // Long buzz (programmatic stop)

// Pause encoding: 0x80 | (ms/10).  Max single pause = 1270 ms.
static constexpr uint8_t WAVE_PAUSE_1000MS = 0x80 | 100; // 1000 ms
