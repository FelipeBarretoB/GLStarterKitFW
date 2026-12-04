#include "imu_publisher.hpp"

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <initializer_list>
#include <printf/printf.h>

extern "C"
{
#include "task.h"
}

namespace
{

    constexpr configSTACK_DEPTH_TYPE publisher_stack_depth = 1024U;
    constexpr UBaseType_t publisher_task_priority = tskIDLE_PRIORITY + 1U;
    constexpr TickType_t retry_period = pdMS_TO_TICKS(500U);
    constexpr std::uint8_t publish_decimation = 5U;

    std::array<char, 128> make_payload(const stm32f407::ImuSample &sample)
    {
        std::array<char, 128> payload{};
        snprintf(payload.data(),
                 payload.size(),
                 "{\"x\":%.2f,\"y\":%.2f,\"ax\":%.1f,\"ay\":%.1f,\"roll\":%.1f,\"pitch\":%.1f,\"heading\":%.1f}",
                 static_cast<double>(sample.pos_x),
                 static_cast<double>(sample.pos_y),
                 static_cast<double>(sample.ax_mg),
                 static_cast<double>(sample.ay_mg),
                 static_cast<double>(sample.roll_deg),
                 static_cast<double>(sample.pitch_deg),
                 static_cast<double>(sample.heading_deg));
        return payload;
    }

} // namespace

namespace network
{

    ImuPublisher::ImuPublisher(MqttClient &client, const stm32f407::DeviceId &device_id)
        : client_(client)
    {
        std::size_t length = 0U;
        for (const char *part : {"SBC/", device_id.data(), "/imu"})
        {
            const std::size_t part_length = std::strlen(part);
            std::memcpy(topic_.data() + length, part, part_length);
            length += part_length;
        }
    }

    bool ImuPublisher::start()
    {
        samples_ = xQueueCreate(1U, sizeof(stm32f407::ImuSample));
        if (samples_ == nullptr)
        {
            return false;
        }

        return xTaskCreate(task_entry,
                           "imu_pub",
                           publisher_stack_depth,
                           this,
                           publisher_task_priority,
                           nullptr) == pdPASS;
    }

    void ImuPublisher::on_imu_updated(const stm32f407::ImuSample &sample)
    {
        static std::uint8_t divider = 0U;
        ++divider;
        if (divider < publish_decimation)
        {
            return;
        }
        divider = 0U;

        (void)xQueueOverwrite(samples_, &sample);
    }

    void ImuPublisher::task_entry(void *context)
    {
        static_cast<ImuPublisher *>(context)->run();
    }

    void ImuPublisher::run()
    {
        stm32f407::ImuSample sample{};
        bool pending = false;
        for (;;)
        {
            (void)xQueueReceive(samples_, &sample, pending ? retry_period : portMAX_DELAY);
            const auto payload = make_payload(sample);
            pending = !client_.publish(topic_.data(), payload.data());
        }
    }

} // namespace network
