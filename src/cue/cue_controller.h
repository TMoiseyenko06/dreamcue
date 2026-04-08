#pragma once
#include <cstdint>
#include "../classifier/sleep_classifier.h"
#include "../actuator/drv2605l.h"

class CueController {
public:
    explicit CueController(DRV2605L& drv) : drv_(drv) {}

    // Call once per 5-second cycle.
    // Advances the state machine: may fire a haptic cue or enter cooldown.
    void update(SleepStage stage, float accel_mag, uint32_t now_ms);

private:
    enum class State { IDLE, STAGE1_WATCH, STAGE2_WATCH };

    DRV2605L& drv_;
    State     state_               = State::IDLE;
    uint32_t  stage_start_ms_      = 0;
    uint32_t  cooldown_until_ms_   = 0;
    bool      movement_in_window_  = false;
};
