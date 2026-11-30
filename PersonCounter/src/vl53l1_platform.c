/**
 *
 * Copyright (c) 2023 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */

#include "vl53l1_platform.h"
#include "driver/i2c.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define I2C_PORT I2C_NUM_0
#define I2C_TIMEOUT pdMS_TO_TICKS(100)

int8_t VL53L1_WriteMulti(uint16_t dev, uint16_t index,
						 uint8_t *pdata, uint32_t count)
{
	i2c_cmd_handle_t cmd = i2c_cmd_link_create();

	if (cmd == NULL)
		return -1;

	i2c_master_start(cmd);

	i2c_master_write_byte(cmd, (dev & 0xFE), true);

	i2c_master_write_byte(cmd, (index >> 8) & 0xFF, true);
	i2c_master_write_byte(cmd, index & 0xFF, true);

	i2c_master_write(cmd, pdata, count, true);

	i2c_master_stop(cmd);

	esp_err_t result = i2c_master_cmd_begin(
		I2C_PORT, cmd, I2C_TIMEOUT);

	i2c_cmd_link_delete(cmd);

	return result == ESP_OK ? 0 : -1;
}

int8_t VL53L1_ReadMulti(uint16_t dev, uint16_t index,
						uint8_t *pdata, uint32_t count)
{
	uint8_t reg[2] = {
		(uint8_t)(index >> 8),
		(uint8_t)(index & 0xFF)};

	esp_err_t result = i2c_master_write_read_device(
		I2C_PORT,
		dev >> 1,
		reg,
		2,
		pdata,
		count,
		I2C_TIMEOUT);

	return result == ESP_OK ? 0 : -1;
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
