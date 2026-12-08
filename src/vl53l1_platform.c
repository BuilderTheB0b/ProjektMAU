/**
 *
- Copyright (c) 2023 STMicroelectronics.
- All rights reserved.
 *
- This software is licensed under terms that can be found in the LICENSE file
- in the root directory of this software component.
- If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */

#include "vl53l1_platform.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdlib.h>
#include <string.h>

#define VL53L1_I2C_TIMEOUT_MS 100
#define VL53L1_I2C_CLK_HZ     100000

static const char *TAG = "VL53L1_PLAT";

static i2c_master_bus_handle_t s_bus_handle = NULL;
static i2c_master_dev_handle_t s_dev_handle = NULL;
static uint8_t s_dev_addr_7bit = 0;

/* Call this from initI2C() in sensor_module.c with your sensor bus handle */
void vl53l1_platform_set_bus(i2c_master_bus_handle_t bus_handle)
{
    if (s_dev_handle != NULL)
    {
        i2c_master_bus_rm_device(s_dev_handle);
        s_dev_handle = NULL;
        s_dev_addr_7bit = 0;
    }
    s_bus_handle = bus_handle;
}

static uint8_t normalize_7bit_addr(uint16_t dev)
{
    /* Your original ReadMulti used (dev >> 1); handle 8-bit or 7-bit values safely */
    return (dev > 0x7Fu) ? (uint8_t)(dev >> 1) : (uint8_t)dev;
}

static i2c_master_dev_handle_t get_or_create_device(uint16_t dev)
{
    uint8_t addr7 = normalize_7bit_addr(dev);



    if (s_bus_handle == NULL)
    {
        ESP_LOGE(TAG, "I2C bus handle not set; call vl53l1_platform_set_bus() first");
        return NULL;
    }

    if (s_dev_handle != NULL && s_dev_addr_7bit == addr7)
    {
        return s_dev_handle;
    }

    if (s_dev_handle != NULL)
    {
        i2c_master_bus_rm_device(s_dev_handle);
        s_dev_handle = NULL;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr7,
        .scl_speed_hz = VL53L1_I2C_CLK_HZ,
    };

    esp_err_t err = i2c_master_bus_add_device(s_bus_handle, &dev_cfg, &s_dev_handle);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "i2c_master_bus_add_device(0x%02X) failed: %s",
                 addr7, esp_err_to_name(err));
        s_dev_handle = NULL;
        return NULL;
    }

    s_dev_addr_7bit = addr7;
    return s_dev_handle;
}

int8_t VL53L1_WriteMulti(uint16_t dev, uint16_t index,
                         uint8_t *pdata, uint32_t count)
{
    i2c_master_dev_handle_t dev_handle = get_or_create_device(dev);
    if (dev_handle == NULL || (count > 0 && pdata == NULL))
    {
        return -1;
    }

    size_t tx_len = 2U + (size_t)count;
    uint8_t *tx_buf = (uint8_t *)malloc(tx_len);
    if (tx_buf == NULL)
    {
        return -1;
    }

    tx_buf[0] = (uint8_t)((index >> 8) & 0xFFU);
    tx_buf[1] = (uint8_t)(index & 0xFFU);
    if (count > 0)
    {
        memcpy(&tx_buf[2], pdata, count);
    }

    esp_err_t result = i2c_master_transmit(
        dev_handle, tx_buf, tx_len, VL53L1_I2C_TIMEOUT_MS);

    free(tx_buf);

    if (result != ESP_OK)
    {
        ESP_LOGE(TAG, "WriteMulti reg 0x%04X failed: %s", index, esp_err_to_name(result));
        return -1;
    }

    return 0;
}

int8_t VL53L1_ReadMulti(uint16_t dev, uint16_t index,
                        uint8_t *pdata, uint32_t count)
{
    i2c_master_dev_handle_t dev_handle = get_or_create_device(dev);
    if (dev_handle == NULL || pdata == NULL || count == 0)
    {
        return -1;
    }

    uint8_t reg[2] = {
        (uint8_t)((index >> 8) & 0xFFU),
        (uint8_t)(index & 0xFFU),
    };

    esp_err_t result = i2c_master_transmit_receive(
        dev_handle, reg, sizeof(reg), pdata, (size_t)count, VL53L1_I2C_TIMEOUT_MS);

    if (result != ESP_OK)
    {
        ESP_LOGE(TAG, "ReadMulti reg 0x%04X failed: %s", index, esp_err_to_name(result));
        return -1;
    }

    return 0;
}

int8_t VL53L1_WrByte(uint16_t dev, uint16_t index,
                     uint8_t data)
{
    return VL53L1_WriteMulti(dev, index, &data, 1);
}

int8_t VL53L1_WrWord(uint16_t dev, uint16_t index,
                     uint16_t data)
{
    uint8_t buffer[2] = {
        (uint8_t)(data >> 8),
        (uint8_t)data};

    return VL53L1_WriteMulti(dev, index, buffer, 2);
}

int8_t VL53L1_WrDWord(uint16_t dev, uint16_t index,
                      uint32_t data)
{
    uint8_t buffer[4] = {
        (uint8_t)(data >> 24),
        (uint8_t)(data >> 16),
        (uint8_t)(data >> 8),
        (uint8_t)data};

    return VL53L1_WriteMulti(dev, index, buffer, 4);
}

int8_t VL53L1_RdByte(uint16_t dev, uint16_t index,
                     uint8_t *data)
{
    return VL53L1_ReadMulti(dev, index, data, 1);
}

int8_t VL53L1_RdWord(uint16_t dev, uint16_t index,
                     uint16_t *data)
{
    uint8_t buffer[2];

    int8_t status = VL53L1_ReadMulti(
        dev, index, buffer, 2);

    if (status == 0)
    {
        *data = ((uint16_t)buffer[0] << 8) |
                buffer[1];
    }

    return status;
}

int8_t VL53L1_RdDWord(uint16_t dev, uint16_t index,
                      uint32_t *data)
{
    uint8_t buffer[4];

    int8_t status = VL53L1_ReadMulti(
        dev, index, buffer, 4);

    if (status == 0)
    {
        *data = ((uint32_t)buffer[0] << 24) |
                ((uint32_t)buffer[1] << 16) |
                ((uint32_t)buffer[2] << 8) |
                buffer[3];
    }

    return status;
}

int8_t VL53L1_WaitMs(uint16_t dev, int32_t wait_ms)
{
    (void)dev;

    if (wait_ms > 0)
    {
        TickType_t ticks = pdMS_TO_TICKS(wait_ms);
        vTaskDelay(ticks > 0 ? ticks : 1);
    }

    return 0;
}