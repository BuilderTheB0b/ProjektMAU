#include "vl53l1_platform.h"
#include "sensor_module.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdlib.h>
#include <string.h>

#define I2C_TIMEOUT_MS 100
#define VL53L1_I2C_CLK_HZ 400000

static i2c_master_dev_handle_t s_vl53_dev = NULL;
static uint16_t s_vl53_addr7 = 0;

static uint16_t to_addr7(uint16_t dev)
{
    return (dev > 0x7Fu) ? (uint16_t)(dev >> 1) : dev;
}

static i2c_master_dev_handle_t get_vl53_dev(uint16_t dev)
{
    uint16_t addr7 = to_addr7(dev);

    if (sensor_bus == NULL)
    {
        return NULL;
    }

    if (s_vl53_dev != NULL && s_vl53_addr7 == addr7)
    {
        return s_vl53_dev;
    }

    if (s_vl53_dev != NULL)
    {
        i2c_master_bus_rm_device(s_vl53_dev);
        s_vl53_dev = NULL;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr7,
        .scl_speed_hz = VL53L1_I2C_CLK_HZ,
    };

    if (i2c_master_bus_add_device(sensor_bus, &dev_cfg, &s_vl53_dev) != ESP_OK)
    {
        s_vl53_dev = NULL;
        return NULL;
    }

    s_vl53_addr7 = addr7;
    return s_vl53_dev;
}

int8_t VL53L1_WriteMulti(uint16_t dev, uint16_t index,
                         uint8_t *pdata, uint32_t count)
{
    i2c_master_dev_handle_t handle = get_vl53_dev(dev);
    if (handle == NULL || (count > 0 && pdata == NULL))
    {
        return -1;
    }

    size_t total_len = 2 + (size_t)count;
    uint8_t *buf = (uint8_t *)malloc(total_len);
    if (buf == NULL)
    {
        return -1;
    }

    buf[0] = (uint8_t)(index >> 8);
    buf[1] = (uint8_t)(index & 0xFF);
    if (count > 0)
    {
        memcpy(&buf[2], pdata, count);
    }

    esp_err_t err = i2c_master_transmit(handle, buf, total_len, I2C_TIMEOUT_MS);
    free(buf);

    return (err == ESP_OK) ? 0 : -1;
}

int8_t VL53L1_ReadMulti(uint16_t dev, uint16_t index,
                        uint8_t *pdata, uint32_t count)
{
    i2c_master_dev_handle_t handle = get_vl53_dev(dev);
    if (handle == NULL || pdata == NULL || count == 0)
    {
        return -1;
    }

    uint8_t reg[2] = {
        (uint8_t)(index >> 8),
        (uint8_t)(index & 0xFF),
    };

    esp_err_t err = i2c_master_transmit_receive(
        handle, reg, sizeof(reg), pdata, count, I2C_TIMEOUT_MS);

    return (err == ESP_OK) ? 0 : -1;
}

int8_t VL53L1_WrByte(uint16_t dev, uint16_t index, uint8_t data)
{
    return VL53L1_WriteMulti(dev, index, &data, 1);
}

int8_t VL53L1_WrWord(uint16_t dev, uint16_t index, uint16_t data)
{
    uint8_t buffer[2] = {
        (uint8_t)(data >> 8),
        (uint8_t)data,
    };
    return VL53L1_WriteMulti(dev, index, buffer, 2);
}

int8_t VL53L1_WrDWord(uint16_t dev, uint16_t index, uint32_t data)
{
    uint8_t buffer[4] = {
        (uint8_t)(data >> 24),
        (uint8_t)(data >> 16),
        (uint8_t)(data >> 8),
        (uint8_t)data,
    };
    return VL53L1_WriteMulti(dev, index, buffer, 4);
}

int8_t VL53L1_RdByte(uint16_t dev, uint16_t index, uint8_t *data)
{
    return VL53L1_ReadMulti(dev, index, data, 1);
}

int8_t VL53L1_RdWord(uint16_t dev, uint16_t index, uint16_t *data)
{
    uint8_t buffer[2];
    int8_t status = VL53L1_ReadMulti(dev, index, buffer, 2);
    if (status == 0)
    {
        *data = ((uint16_t)buffer[0] << 8) | buffer[1];
    }
    return status;
}

int8_t VL53L1_RdDWord(uint16_t dev, uint16_t index, uint32_t *data)
{
    uint8_t buffer[4];
    int8_t status = VL53L1_ReadMulti(dev, index, buffer, 4);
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