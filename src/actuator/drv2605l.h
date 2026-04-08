#pragma once
#include <cstdint>

class DRV2605L {
public:
    bool begin();

    // Stage 1: 3 gentle pulses spread over ~6 s (fire-and-forget via sequencer)
    void playSoftCue();

    // Stage 2: three sharp clicks
    void playMediumCue();

    // Stage 3: long sustained buzz
    void playWakeCue();

private:
    void    writeReg(uint8_t reg, uint8_t val);
    uint8_t readReg(uint8_t reg);

    // Load up to 8 slots (0x00 = end-of-sequence) and trigger GO
    void playSequence(const uint8_t* slots, uint8_t count);

    bool initialised_ = false;
};
