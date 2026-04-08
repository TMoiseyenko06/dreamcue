#include "sleep_classifier.h"
#include <math.h>
#include <string.h>

// ── Public ────────────────────────────────────────────────────────────────────

void SleepClassifier::reset() {
    memset(window_, 0, sizeof(window_));
    head_              = 0;
    count_             = 0;
    sleeping_          = false;
    non_awake_streak_  = 0;
    sleep_onset_ms_    = 0;
}

void SleepClassifier::addSample(const ClassifierSample& s) {
    window_[head_] = s;
    head_          = (head_ + 1) % CLASSIFIER_WINDOW;
    if (count_ < CLASSIFIER_WINDOW) count_++;
}

SleepStage SleepClassifier::classify() const {
    if (count_ < 2) return SleepStage::AWAKE;

    float hr_mean, hr_var, accel_mean;
    computeStats(hr_mean, hr_var, accel_mean);

    // ── Awake: significant movement or HR out of sleep range ─────────────────
    if (accel_mean > ACCEL_MOVE_THRESHOLD) return SleepStage::AWAKE;
    if (hr_mean < 35.0f || hr_mean > 100.0f) return SleepStage::AWAKE;

    // Elapsed time from the most recent sample
    int     last_idx = (head_ - 1 + CLASSIFIER_WINDOW) % CLASSIFIER_WINDOW;
    uint32_t elapsed = window_[last_idx].elapsed_ms;

    // ── REM: low movement, moderate + variable HR, credible time into sleep ──
    float rem_conf = remConfidence(hr_mean, hr_var, accel_mean, elapsed);
    if (rem_conf >= 0.6f) return SleepStage::REM;

    // ── Deep: low movement, slow steady HR, plausible within first 4 h ───────
    if (accel_mean <= ACCEL_REM_MAX && hr_mean < HR_DEEP_MAX && hr_var < 2.0f) {
        return SleepStage::DEEP;
    }

    return SleepStage::LIGHT;
}

uint32_t SleepClassifier::sleepOnsetElapsedMs() const {
    if (!sleeping_) return 0;
    int     last_idx = (head_ - 1 + CLASSIFIER_WINDOW) % CLASSIFIER_WINDOW;
    uint32_t now     = window_[last_idx].elapsed_ms;
    return (now > sleep_onset_ms_) ? (now - sleep_onset_ms_) : 0;
}

// ── Private helpers ───────────────────────────────────────────────────────────

void SleepClassifier::computeStats(float& hr_mean, float& hr_var,
                                   float& accel_mean) const {
    double hr_sum = 0, accel_sum = 0;
    int valid_hr = 0;
    for (int i = 0; i < count_; i++) {
        int idx = (head_ - count_ + i + CLASSIFIER_WINDOW) % CLASSIFIER_WINDOW;
        if (window_[idx].heart_rate > 0.0f) {
            hr_sum += window_[idx].heart_rate;
            valid_hr++;
        }
        accel_sum += window_[idx].accel_mag;
    }

    hr_mean    = valid_hr > 0 ? (float)(hr_sum / valid_hr) : 60.0f;
    accel_mean = (float)(accel_sum / count_);

    double sq_sum = 0;
    for (int i = 0; i < count_; i++) {
        int idx = (head_ - count_ + i + CLASSIFIER_WINDOW) % CLASSIFIER_WINDOW;
        if (window_[idx].heart_rate > 0.0f) {
            double d = window_[idx].heart_rate - hr_mean;
            sq_sum += d * d;
        }
    }
    hr_var = valid_hr > 1 ? (float)sqrt(sq_sum / valid_hr) : 0.0f;
}

// ── REM confidence score (0–1) ────────────────────────────────────────────────
//
// Three signals contribute equally (capped at 1/3 each):
//
//   movement_score:  1.0 when accel_mean ≤ ACCEL_REM_MAX, scales down to 0
//   hr_score:        1.0 when hr_mean is in [HR_REM_MIN, HR_REM_MAX] and
//                        variability (hr_var) ≥ HR_VAR_REM_MIN
//   time_score:      0.0 before REM_ONSET_MIN_MS, ramps to 1.0 over next 30 min
//
float SleepClassifier::remConfidence(float hr_mean, float hr_var,
                                     float accel_mean, uint32_t elapsed_ms) {
    // Movement score
    float move_score;
    if (accel_mean <= ACCEL_REM_MAX) {
        move_score = 1.0f;
    } else if (accel_mean >= ACCEL_MOVE_THRESHOLD) {
        move_score = 0.0f;
    } else {
        move_score = 1.0f - (accel_mean - ACCEL_REM_MAX) /
                            (ACCEL_MOVE_THRESHOLD - ACCEL_REM_MAX);
    }

    // HR score: penalise if outside REM range or too steady (deep sleep)
    float hr_score = 0.0f;
    if (hr_mean >= HR_REM_MIN && hr_mean <= HR_REM_MAX) {
        float range_score = 1.0f;
        // Reduce score if HR is below the deep/REM boundary (looks like deep)
        if (hr_mean < HR_DEEP_MAX) {
            range_score = (hr_mean - HR_REM_MIN) / (HR_DEEP_MAX - HR_REM_MIN);
        }
        // Variability component: REM HR is less steady than deep-sleep HR
        float var_score = (hr_var >= HR_VAR_REM_MIN) ? 1.0f :
                          (hr_var / HR_VAR_REM_MIN);
        hr_score = range_score * var_score;
    }

    // Time score: REM is implausible in first 90 min, ramps in over next 30 min
    float time_score;
    if (elapsed_ms < REM_ONSET_MIN_MS) {
        time_score = 0.0f;
    } else {
        constexpr uint32_t ramp_ms = 30UL * 60UL * 1000UL;
        float ramp = (float)(elapsed_ms - REM_ONSET_MIN_MS) / (float)ramp_ms;
        time_score = (ramp > 1.0f) ? 1.0f : ramp;
    }

    return (move_score + hr_score + time_score) / 3.0f;
}
