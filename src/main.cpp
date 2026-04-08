#include <Arduino.h>
#include <Wire.h>
#include "config.h"
#include "sensors/max30102.h"
#include "sensors/mpu6500.h"
#include "actuator/drv2605l.h"
#include "classifier/sleep_classifier.h"
#include "cue/cue_controller.h"

// ── Peripheral instances ──────────────────────────────────────────────────────
static MAX30102      max30102;
static MPU6500       mpu6500;
static DRV2605L      drv2605l;
static SleepClassifier classifier;
static CueController   cueCtrl(drv2605l);

// ── Helpers ───────────────────────────────────────────────────────────────────

static const char* stageLabel(SleepStage s) {
    switch (s) {
    case SleepStage::AWAKE: return "AWAKE";
    case SleepStage::LIGHT: return "LIGHT";
    case SleepStage::DEEP:  return "DEEP";
    case SleepStage::REM:   return "REM";
    }
    return "?";
}

// ── Setup ─────────────────────────────────────────────────────────────────────

void setup() {
    Serial.begin(115200);
    Serial.println("[dreamcue] booting");

    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(I2C_FREQ);

    if (!max30102.begin()) {
        Serial.println("[ERROR] MAX30102 not found — check wiring (addr 0x57)");
    } else {
        Serial.println("[OK] MAX30102");
    }

    if (!mpu6500.begin()) {
        Serial.println("[ERROR] MPU6500 not found — check wiring (addr 0x68)");
    } else {
        Serial.println("[OK] MPU6500");
    }

    if (!drv2605l.begin()) {
        Serial.println("[ERROR] DRV2605L not found — check wiring (addr 0x5A)");
    } else {
        Serial.println("[OK] DRV2605L");
    }

    // MAX30102 INT is active-low; pull up so the line idles high
    pinMode(MAX30102_INT_PIN, INPUT_PULLUP);

    classifier.reset();
    Serial.println("[dreamcue] ready — 5 s cycle");
}

// ── Main loop ─────────────────────────────────────────────────────────────────
//
// Every cycle (5 s):
//   READ   → query MAX30102 (HR + SpO2) and MPU6500 (movement)
//   THINK  → feed classifier, decide sleep stage over last 60 s
//   ACT    → advance cue state machine (may fire DRV2605L)
//
void loop() {
    uint32_t now_ms = millis();

    // ── READ ──────────────────────────────────────────────────────────────────
    MaxReading  bio   = max30102.read();
    AccelReading accel = mpu6500.read();

    // ── THINK ─────────────────────────────────────────────────────────────────
    ClassifierSample sample{};
    sample.heart_rate  = bio.valid   ? bio.heart_rate : 0.0f;
    sample.accel_mag   = accel.valid ? accel.magnitude : 0.0f;
    sample.elapsed_ms  = now_ms;

    classifier.addSample(sample);
    SleepStage stage = classifier.classify();

    // ── ACT ───────────────────────────────────────────────────────────────────
    cueCtrl.update(stage, sample.accel_mag, now_ms);

    // ── Debug output ──────────────────────────────────────────────────────────
    Serial.printf("[%7lu ms]  HR=%.1f bpm  SpO2=%.1f%%  accel=%.3f g  stage=%s\n",
                  now_ms,
                  bio.valid   ? bio.heart_rate  : 0.0f,
                  bio.valid   ? bio.spo2        : 0.0f,
                  accel.valid ? accel.magnitude  : 0.0f,
                  stageLabel(stage));

    // ── Light sleep until next cycle ──────────────────────────────────────────
    // Primary wakeup: 5-second timer.
    // Secondary wakeup: MAX30102 INT pin (GPIO3) pulled low when FIFO is
    // near-full.  Whichever fires first resumes the loop — at 6.25 sps the
    // FIFO fills in ~5 s, so the two sources stay roughly in sync.
    esp_sleep_enable_timer_wakeup((uint64_t)CYCLE_MS * 1000ULL);
    esp_sleep_enable_ext0_wakeup((gpio_num_t)MAX30102_INT_PIN, 0 /*active-low*/);
    esp_light_sleep_start();
}
