#pragma once
#include <cstdint>
#include "../config.h"

enum class SleepStage { AWAKE, LIGHT, DEEP, REM };

struct ClassifierSample {
    float    heart_rate;   // BPM
    float    accel_mag;    // g, deviation from 1 g static
    uint32_t elapsed_ms;   // time since device turned on / sleep tracking began
};

class SleepClassifier {
public:
    void        addSample(const ClassifierSample& s);
    SleepStage  classify() const;
    void        reset();

    // Returns milliseconds since sleep onset was first detected (0 if awake)
    uint32_t sleepOnsetElapsedMs() const;

private:
    ClassifierSample window_[CLASSIFIER_WINDOW]{};
    int      head_       = 0;   // next write position in circular buffer
    int      count_      = 0;   // number of valid entries (0-CLASSIFIER_WINDOW)

    // Sleep onset tracking
    bool     sleeping_          = false;
    int      non_awake_streak_  = 0;
    uint32_t sleep_onset_ms_    = 0;

    // Helpers
    void   computeStats(float& hr_mean, float& hr_var,
                        float& accel_mean) const;
    static float remConfidence(float hr_mean, float hr_var,
                               float accel_mean, uint32_t elapsed_ms);
};
