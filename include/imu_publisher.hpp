#pragma once

#include <array>

#include "mqtt_client.hpp"
#include "stm32f407/device_id.hpp"
#include "stm32f407/lsm9ds1.hpp"

extern "C" {
#include "FreeRTOS.h"
#include "queue.h"
}

namespace network {

// Publishes planar XY displacement, acceleration, and tilt angles to "SBC/<device_id>/imu".
class ImuPublisher final : public stm32f407::IImuListener {
public:
    ImuPublisher(MqttClient& client, const stm32f407::DeviceId& device_id);

    ImuPublisher(const ImuPublisher&) = delete;
    ImuPublisher& operator=(const ImuPublisher&) = delete;
    ImuPublisher(ImuPublisher&&) = delete;
    ImuPublisher& operator=(ImuPublisher&&) = delete;

    bool start();
    void on_imu_updated(const stm32f407::ImuSample& sample) override;

private:
    static void task_entry(void* context);
    void run();

    MqttClient& client_;
    // "SBC/" + Device ID + "/imu" + NUL.
    std::array<char, 33> topic_{};
    QueueHandle_t samples_ = nullptr;
};

} // namespace network
