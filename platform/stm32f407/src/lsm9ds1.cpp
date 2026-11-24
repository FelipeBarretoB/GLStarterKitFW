#include "stm32f407/lsm9ds1.hpp"

#include <cstdint>
#include <printf/printf.h>

extern "C" {
#include "lsm9ds1_reg.h"
}

#include "stm32f4xx_hal.h"

namespace {

// 7-bit I2C address = 0x6B (SDO_A/G pulled high).
// STM32 HAL expects the address shifted left by 1 bit (0x6B << 1).
constexpr std::uint16_t lsm9ds1_ag_addr = (0x6BU << 1U);

I2C_HandleTypeDef hi2c1{};
stmdev_ctx_t dev_ctx{};

int32_t platform_write(void* handle, uint8_t reg, const uint8_t* bufp, uint16_t len)
{
    auto* i2c = static_cast<I2C_HandleTypeDef*>(handle);
    if (HAL_I2C_Mem_Write(i2c, lsm9ds1_ag_addr, reg, I2C_MEMADD_SIZE_8BIT,
                          const_cast<uint8_t*>(bufp), len, 100U) != HAL_OK) {
        return -1;
    }
    return 0;
}

int32_t platform_read(void* handle, uint8_t reg, uint8_t* bufp, uint16_t len)
{
    auto* i2c = static_cast<I2C_HandleTypeDef*>(handle);
    if (HAL_I2C_Mem_Read(i2c, lsm9ds1_ag_addr, reg, I2C_MEMADD_SIZE_8BIT,
                         bufp, len, 100U) != HAL_OK) {
        return -1;
    }
    return 0;
}

bool initialize_i2c1()
{
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_I2C1_CLK_ENABLE();

    // Configure PB6 (I2C1_SCL) and PB9 (I2C1_SDA) in Open-Drain mode with Pull-Up
    GPIO_InitTypeDef gpio{};
    gpio.Pin = GPIO_PIN_6 | GPIO_PIN_9;
    gpio.Mode = GPIO_MODE_AF_OD;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF4_I2C1;
    HAL_GPIO_Init(GPIOB, &gpio);

    hi2c1.Instance = I2C1;
    hi2c1.Init.ClockSpeed = 100000U; // 100 kHz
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

namespace stm32f407 {

bool initialize_lsm9ds1()
{
    if (!initialize_i2c1()) {
        printf("Error: failed to initialize I2C1\n");
        return false;
    }

    // Bind ST driver callbacks to our platform I2C functions
    dev_ctx.write_reg = platform_write;
    dev_ctx.read_reg = platform_read;
    dev_ctx.mdelay = [](uint32_t ms) { HAL_Delay(ms); };
    dev_ctx.handle = &hi2c1;

    lsm9ds1_id_t id{};
    if (lsm9ds1_dev_id_get(nullptr, &dev_ctx, &id) != 0 || id.imu != LSM9DS1_IMU_ID) {
        printf("Error: LSM9DS1 not detected on I2C1\n");
        return false;
    }

    // Enable Block Data Update (prevents reading mixed MSB/LSB from different samples)
    lsm9ds1_block_data_update_set(nullptr, &dev_ctx, PROPERTY_ENABLE);

    // Set full scale: ±2g for accelerometer and ±245 dps for gyroscope
    lsm9ds1_xl_full_scale_set(&dev_ctx, LSM9DS1_2g);
    lsm9ds1_gy_full_scale_set(&dev_ctx, LSM9DS1_245dps);

    // Wake up both sensors at 119 Hz output data rate
    lsm9ds1_imu_data_rate_set(&dev_ctx, LSM9DS1_IMU_119Hz);

    return true;
}

bool read_lsm9ds1(ImuSample& sample)
{
    lsm9ds1_status_t status{};
    if (lsm9ds1_dev_status_get(nullptr, &dev_ctx, &status) != 0) {
        return false;
    }

    // Return immediately if no new accelerometer sample is available yet
    if (status.status_imu.xlda == 0U) {
        return false;
    }

    int16_t raw_xl[3]{};
    int16_t raw_gy[3]{};

    if (lsm9ds1_acceleration_raw_get(&dev_ctx, raw_xl) != 0 ||
        lsm9ds1_angular_rate_raw_get(&dev_ctx, raw_gy) != 0) {
        return false;
    }

    sample.ax_mg = lsm9ds1_from_fs2g_to_mg(raw_xl[0]);
    sample.ay_mg = lsm9ds1_from_fs2g_to_mg(raw_xl[1]);
    sample.az_mg = lsm9ds1_from_fs2g_to_mg(raw_xl[2]);

    sample.gx_mdps = lsm9ds1_from_fs245dps_to_mdps(raw_gy[0]);
    sample.gy_mdps = lsm9ds1_from_fs245dps_to_mdps(raw_gy[1]);
    sample.gz_mdps = lsm9ds1_from_fs245dps_to_mdps(raw_gy[2]);

    return true;
}

} // namespace stm32f407
