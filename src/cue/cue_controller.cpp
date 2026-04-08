#include "cue_controller.h"
#include "../config.h"

void CueController::update(SleepStage stage, float accel_mag, uint32_t now_ms) {
    // Track whether any movement occurred this cycle
    bool moved = (accel_mag > ACCEL_MOVE_THRESHOLD);

    switch (state_) {

    // ── IDLE: waiting for a REM window to open ────────────────────────────────
    case State::IDLE:
        if (stage == SleepStage::REM && now_ms >= cooldown_until_ms_) {
            drv_.playSoftCue();
            state_              = State::STAGE1_WATCH;
            stage_start_ms_     = now_ms;
            movement_in_window_ = moved; // movement THIS cycle counts
        }
        break;

    // ── STAGE1_WATCH: soft cue fired, observing for 60 s ─────────────────────
    case State::STAGE1_WATCH:
        if (moved) movement_in_window_ = true;

        if (movement_in_window_) {
            // Dreaming brain registered the cue → back off, start cooldown
            state_            = State::IDLE;
            cooldown_until_ms_ = now_ms + COOLDOWN_MS;
        } else if (now_ms - stage_start_ms_ >= OBSERVATION_MS) {
            // No response: escalate to medium cue
            drv_.playMediumCue();
            state_              = State::STAGE2_WATCH;
            stage_start_ms_     = now_ms;
            movement_in_window_ = false;
        }
        break;

    // ── STAGE2_WATCH: medium cue fired, observing for another 60 s ───────────
    case State::STAGE2_WATCH:
        if (moved) movement_in_window_ = true;

        if (movement_in_window_) {
            state_            = State::IDLE;
            cooldown_until_ms_ = now_ms + COOLDOWN_MS;
        } else if (now_ms - stage_start_ms_ >= OBSERVATION_MS) {
            // Still no response: fire wake cue, reset
            drv_.playWakeCue();
            state_            = State::IDLE;
            cooldown_until_ms_ = now_ms + COOLDOWN_MS;
        }
        break;
    }
}
