#pragma once

#include <array>
#include <atomic>
#include <cstddef>

#include "stm32f407/keyboard.hpp"

namespace stm32f407 {

struct ImuSample {
    float ax_mg{0.0F};     // Linear X acceleration (bias-corrected) in mg
    float ay_mg{0.0F};     // Linear Y acceleration (bias-corrected) in mg
    float az_mg{0.0F};     // Z acceleration in mg
    float pos_x{0.0F};     // Relative X displacement in XY plane
    float pos_y{0.0F};     // Relative Y displacement in XY plane
    float roll_deg{0.0F};  // Left/right tilt angle in degrees
    float pitch_deg{0.0F}; // Forward/backward tilt angle in degrees
};

class IImuListener {
public:
    virtual void on_imu_updated(const ImuSample& sample) = 0;

protected:
    ~IImuListener() = default;
};

// Reads the LSM9DS1 accelerometer on I2C1 (PB6/PB9) from its own FreeRTOS task,
// estimates planar XY displacement (with ZUPT) and tilt angles, and notifies listeners.
class Lsm9ds1 final : public IButtonListener {
public:
    Lsm9ds1() = default;

    Lsm9ds1(const Lsm9ds1&) = delete;
    Lsm9ds1& operator=(const Lsm9ds1&) = delete;
    Lsm9ds1(Lsm9ds1&&) = delete;
    Lsm9ds1& operator=(Lsm9ds1&&) = delete;

    void on_button_event(const ButtonEvent& event) override;

    bool add_listener(IImuListener& listener);
    bool start();

private:
    static constexpr std::size_t max_listeners = 2U;

    static void task_entry(void* context);
    void run();

    bool initialize_hardware();
    void calibrate_bias();
    bool read_sample(ImuSample& sample);

    std::atomic<bool> reset_requested_{false};
    std::array<IImuListener*, max_listeners> listeners_{};
    std::size_t listener_count_ = 0U;
    bool started_ = false;

    float bias_x_mg_ = 0.0F;
    float bias_y_mg_ = 0.0F;
    float vel_x_ = 0.0F;
    float vel_y_ = 0.0F;
    float pos_x_ = 0.0F;
    float pos_y_ = 0.0F;
    std::size_t still_count_ = 0U;
};

} // namespace stm32f407