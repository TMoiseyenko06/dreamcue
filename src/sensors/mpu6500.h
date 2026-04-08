#pragma once
#include <cstdint>

struct AccelReading {
    float magnitude; // g, combined 3-axis magnitude
    bool  valid;
};

class MPU6500 {
public:
    bool         begin();
    AccelReading read();

private:
    void    writeReg(uint8_t reg, uint8_t val);
    uint8_t readReg(uint8_t reg);
    void    readBytes(uint8_t reg, uint8_t* buf, uint8_t len);

    bool initialised_ = false;
};
