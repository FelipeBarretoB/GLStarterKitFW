#include "stm32f407/lsm9ds1.hpp"

#include <cmath>
#include <cstdint>
#include <printf/printf.h>

extern "C"
{
#include "FreeRTOS.h"
#include "lsm9ds1_reg.h"
#include "task.h"
}

#include "stm32f4xx_hal.h"

namespace
{

    constexpr std::uint16_t lsm9ds1_ag_addr = (0x6BU << 1U);
    constexpr std::uint16_t lsm9ds1_mag_addr = (0x1EU << 1U);
    constexpr configSTACK_DEPTH_TYPE imu_stack_depth = 512U;
    constexpr UBaseType_t imu_task_priority = tskIDLE_PRIORITY + 1U;
    constexpr TickType_t sample_period = pdMS_TO_TICKS(50U); // 20 Hz
    constexpr float dt_sec = 0.05F;
    constexpr float rad_to_deg = 57.2957795F;
    constexpr float deg_to_rad = 0.0174532925F;
    constexpr float mg_to_cm_s2 = 0.980665F;
    constexpr float accel_deadzone_mg = 30.0F;
    constexpr std::size_t zupt_still_samples = 3U;

    I2C_HandleTypeDef hi2c1{};
    stmdev_ctx_t dev_ctx{};
    stmdev_ctx_t mag_ctx{};

    int32_t platform_write_ag(void *handle, uint8_t reg, const uint8_t *bufp, uint16_t len)
    {
        auto *i2c = static_cast<I2C_HandleTypeDef *>(handle);
        if (HAL_I2C_Mem_Write(i2c, lsm9ds1_ag_addr, reg, I2C_MEMADD_SIZE_8BIT,
                              const_cast<uint8_t *>(bufp), len, 100U) != HAL_OK)
        {
            return -1;
        }
        return 0;
    }

    int32_t platform_read_ag(void *handle, uint8_t reg, uint8_t *bufp, uint16_t len)
    {
        auto *i2c = static_cast<I2C_HandleTypeDef *>(handle);
        if (HAL_I2C_Mem_Read(i2c, lsm9ds1_ag_addr, reg, I2C_MEMADD_SIZE_8BIT,
                             bufp, len, 100U) != HAL_OK)
        {
            return -1;
        }
        return 0;
    }

    int32_t platform_write_mag(void *handle, uint8_t reg, const uint8_t *bufp, uint16_t len)
    {
        auto *i2c = static_cast<I2C_HandleTypeDef *>(handle);
        if (HAL_I2C_Mem_Write(i2c, lsm9ds1_mag_addr, reg, I2C_MEMADD_SIZE_8BIT,
                              const_cast<uint8_t *>(bufp), len, 100U) != HAL_OK)
        {
            return -1;
        }
        return 0;
    }

    int32_t platform_read_mag(void *handle, uint8_t reg, uint8_t *bufp, uint16_t len)
    {
        auto *i2c = static_cast<I2C_HandleTypeDef *>(handle);
        if (HAL_I2C_Mem_Read(i2c, lsm9ds1_mag_addr, reg, I2C_MEMADD_SIZE_8BIT,
                             bufp, len, 100U) != HAL_OK)
        {
            return -1;
        }
        return 0;
    }

    bool initialize_i2c1()
    {
        __HAL_RCC_GPIOB_CLK_ENABLE();
        __HAL_RCC_I2C1_CLK_ENABLE();

        GPIO_InitTypeDef gpio{};
        gpio.Pin = GPIO_PIN_6 | GPIO_PIN_9;
        gpio.Mode = GPIO_MODE_AF_OD;
        gpio.Pull = GPIO_PULLUP;
        gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
        gpio.Alternate = GPIO_AF4_I2C1;
        HAL_GPIO_Init(GPIOB, &gpio);

        hi2c1.Instance = I2C1;
        hi2c1.Init.ClockSpeed = 100000U;
        hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
        hi2c1.Init.OwnAddress1 = 0U;
        hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
        hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
        hi2c1.Init.OwnAddress2 = 0U;
        hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
        hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;

        return HAL_I2C_Init(&hi2c1) == HAL_OK;
    }

} // namespace

namespace stm32f407
{

    bool Lsm9ds1::add_listener(IImuListener &listener)
    {
        if (started_ || listener_count_ >= max_listeners)
        {
            return false;
        }
        listeners_[listener_count_++] = &listener;
        return true;
    }

    void Lsm9ds1::on_button_event(const ButtonEvent &event)
    {
        if (event.button == Button::SW3 && event.type == ButtonEventType::PRESSED)
        {
            reset_requested_.store(true);
        }
    }

    bool Lsm9ds1::start()
    {
        if (started_)
        {
            return false;
        }

        if (!initialize_hardware())
        {
            return false;
        }

        if (xTaskCreate(task_entry,
                        "lsm9ds1",
                        imu_stack_depth,
                        this,
                        imu_task_priority,
                        nullptr) != pdPASS)
        {
            return false;
        }

        started_ = true;
        return true;
    }

    bool Lsm9ds1::initialize_hardware()
    {
        if (!initialize_i2c1())
        {
            printf("Error: failed to initialize I2C1\n");
            return false;
        }

        dev_ctx.write_reg = platform_write_ag;
        dev_ctx.read_reg = platform_read_ag;
        dev_ctx.mdelay = [](uint32_t ms) { HAL_Delay(ms); };
        dev_ctx.handle = &hi2c1;

        mag_ctx.write_reg = platform_write_mag;
        mag_ctx.read_reg = platform_read_mag;
        mag_ctx.mdelay = [](uint32_t ms) { HAL_Delay(ms); };
        mag_ctx.handle = &hi2c1;

        lsm9ds1_id_t id{};
        (void)lsm9ds1_dev_id_get(&mag_ctx, &dev_ctx, &id);
        if (id.imu != LSM9DS1_IMU_ID)
        {
            printf("Error: LSM9DS1 IMU not detected on I2C1\n");
            return false;
        }

        lsm9ds1_block_data_update_set(&mag_ctx, &dev_ctx, PROPERTY_ENABLE);
        lsm9ds1_xl_full_scale_set(&dev_ctx, LSM9DS1_2g);
        lsm9ds1_imu_data_rate_set(&dev_ctx, LSM9DS1_IMU_119Hz);

        if (id.mag == LSM9DS1_MAG_ID)
        {
            lsm9ds1_mag_full_scale_set(&mag_ctx, LSM9DS1_4Ga);
            lsm9ds1_mag_data_rate_set(&mag_ctx, LSM9DS1_MAG_MP_40Hz);
            mag_available_ = true;
        }
        else
        {
            printf("Warning: LSM9DS1 magnetometer not detected (id=0x%02X)\n", id.mag);
            mag_available_ = false;
        }

        return true;
    }

    void Lsm9ds1::calibrate_bias()
    {
        vTaskDelay(pdMS_TO_TICKS(200U));
        float sum_x = 0.0F;
        float sum_y = 0.0F;
        std::uint32_t count = 0U;
        while (count < 40U)
        {
            uint8_t xl_ready = 0U;
            if (lsm9ds1_xl_flag_data_ready_get(&dev_ctx, &xl_ready) == 0 && xl_ready != 0U)
            {
                int16_t raw[3]{};
                if (lsm9ds1_acceleration_raw_get(&dev_ctx, raw) == 0)
                {
                    sum_x += lsm9ds1_from_fs2g_to_mg(raw[0]);
                    sum_y += lsm9ds1_from_fs2g_to_mg(raw[1]);
                    ++count;
                }
            }
            vTaskDelay(pdMS_TO_TICKS(5U));
        }
        bias_x_mg_ = sum_x / static_cast<float>(count);
        bias_y_mg_ = sum_y / static_cast<float>(count);
    }

    bool Lsm9ds1::read_sample(ImuSample &sample)
    {
        uint8_t xl_ready = 0U;
        if (lsm9ds1_xl_flag_data_ready_get(&dev_ctx, &xl_ready) != 0 || xl_ready == 0U)
        {
            return false;
        }

        int16_t raw_xl[3]{};
        if (lsm9ds1_acceleration_raw_get(&dev_ctx, raw_xl) != 0)
        {
            return false;
        }

        if (reset_requested_.exchange(false))
        {
            pos_x_ = 0.0F;
            pos_y_ = 0.0F;
            vel_x_ = 0.0F;
            vel_y_ = 0.0F;
            still_count_ = 0U;
        }

        const float raw_ax = lsm9ds1_from_fs2g_to_mg(raw_xl[0]);
        const float raw_ay = lsm9ds1_from_fs2g_to_mg(raw_xl[1]);
        const float raw_az = lsm9ds1_from_fs2g_to_mg(raw_xl[2]);

        float lin_ax = raw_ax - bias_x_mg_;
        float lin_ay = raw_ay - bias_y_mg_;

        if (std::fabs(lin_ax) < accel_deadzone_mg)
        {
            lin_ax = 0.0F;
        }
        if (std::fabs(lin_ay) < accel_deadzone_mg)
        {
            lin_ay = 0.0F;
        }

        if (lin_ax == 0.0F && lin_ay == 0.0F)
        {
            ++still_count_;
            if (still_count_ >= zupt_still_samples)
            {
                vel_x_ = 0.0F;
                vel_y_ = 0.0F;
            }
        }
        else
        {
            still_count_ = 0U;
            vel_x_ += (lin_ax * mg_to_cm_s2) * dt_sec;
            vel_y_ += (lin_ay * mg_to_cm_s2) * dt_sec;
            pos_x_ += vel_x_ * dt_sec;
            pos_y_ += vel_y_ * dt_sec;
        }

        sample.ax_mg = lin_ax;
        sample.ay_mg = lin_ay;
        sample.az_mg = raw_az;
        sample.pos_x = pos_x_;
        sample.pos_y = pos_y_;

        sample.roll_deg = std::atan2(raw_ay, raw_az) * rad_to_deg;
        const float yz_norm = std::sqrt((raw_ay * raw_ay) + (raw_az * raw_az));
        sample.pitch_deg = std::atan2(-raw_ax, yz_norm) * rad_to_deg;

        // Read magnetometer and compute tilt-compensated compass heading
        if (mag_available_)
        {
            uint8_t mag_ready = 0U;
            if (lsm9ds1_mag_flag_data_ready_get(&mag_ctx, &mag_ready) == 0 && mag_ready != 0U)
            {
                int16_t raw_mag[3]{};
                if (lsm9ds1_magnetic_raw_get(&mag_ctx, raw_mag) == 0)
                {
                    const float mx = lsm9ds1_from_fs4gauss_to_mG(raw_mag[0]);
                    const float my = lsm9ds1_from_fs4gauss_to_mG(raw_mag[1]);
                    const float mz = lsm9ds1_from_fs4gauss_to_mG(raw_mag[2]);

                    const float roll_rad = sample.roll_deg * deg_to_rad;
                    const float pitch_rad = sample.pitch_deg * deg_to_rad;

                    const float cos_r = std::cos(roll_rad);
                    const float sin_r = std::sin(roll_rad);
                    const float cos_p = std::cos(pitch_rad);
                    const float sin_p = std::sin(pitch_rad);

                    // Tilt compensation (Note: LSM9DS1 mag X axis is inverted relative to accel X)
                    const float mag_x_comp = (-mx * cos_p) + (mz * sin_p);
                    const float mag_y_comp = (-mx * sin_r * sin_p) + (my * cos_r) - (mz * sin_r * cos_p);

                    float heading = std::atan2(mag_y_comp, mag_x_comp) * rad_to_deg;
                    if (heading < 0.0F)
                    {
                        heading += 360.0F;
                    }
                    last_heading_deg_ = heading;
                }
            }
        }
        sample.heading_deg = last_heading_deg_;

        return true;
    }

    void Lsm9ds1::task_entry(void *context)
    {
        static_cast<Lsm9ds1 *>(context)->run();
    }

    void Lsm9ds1::run()
    {
        calibrate_bias();

        ImuSample sample{};
        for (;;)
        {
            if (read_sample(sample))
            {
                for (std::size_t i = 0U; i < listener_count_; ++i)
                {
                    listeners_[i]->on_imu_updated(sample);
                }
            }
            vTaskDelay(sample_period);
        }
    }

} // namespace stm32f407