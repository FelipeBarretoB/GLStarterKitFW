#pragma once

namespace stm32f407 {

struct ImuSample {
    float ax_mg{0.0F};   // X-axis acceleration in milligravities (1000 mg = 1g)
    float ay_mg{0.0F};   // Y-axis acceleration in milligravities
    float az_mg{0.0F};   // Z-axis acceleration in milligravities
    float gx_mdps{0.0F}; // X-axis angular rate in millidegrees per second
    float gy_mdps{0.0F}; // Y-axis angular rate in millidegrees per second
    float gz_mdps{0.0F}; // Z-axis angular rate in millidegrees per second
};

// Initializes I2C1, verifies WHO_AM_I = 0x68, and configures accelerometer (±2g) and gyroscope (±245dps) at 119 Hz.
bool initialize_lsm9ds1();

// Reads a new sample of acceleration and angular rate. Returns true if new data is ready.
bool read_lsm9ds1(ImuSample& sample);

} // namespace stm32f407
