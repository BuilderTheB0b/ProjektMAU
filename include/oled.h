#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "driver/i2c_master.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SH1107_WIDTH        128
#define SH1107_HEIGHT       128
#define SH1107_PAGES        (SH1107_HEIGHT / 8)
#define SH1107_I2C_ADDR_DEF 0x3C

typedef struct {
    i2c_master_bus_handle_t bus;
    uint8_t i2c_addr;
    uint32_t scl_speed_hz;
} oled_config_t;

typedef struct oled_t *oled_handle_t;

esp_err_t oled_new(const oled_config_t *config, oled_handle_t *ret_handle);
esp_err_t oled_del(oled_handle_t dev);

esp_err_t oled_clear(oled_handle_t dev);
esp_err_t oled_flush(oled_handle_t dev);
esp_err_t oled_set_pixel(oled_handle_t dev, int x, int y, bool on);
esp_err_t oled_draw_char(oled_handle_t dev, int x, int y, char c, bool on,int size);
esp_err_t oled_draw_string(oled_handle_t dev, int x, int y, const char *str, bool on,int size);
esp_err_t oled_set_contrast(oled_handle_t dev, uint8_t contrast);
esp_err_t oled_display_on(oled_handle_t dev, bool on);
esp_err_t oled_draw_line(oled_handle_t dev, int x0, int y0, int x1, int y1);
esp_err_t visaVarning(oled_handle_t dev);
esp_err_t visaHoger(oled_handle_t dev);
esp_err_t visaVanster(oled_handle_t dev);
esp_err_t visaUpp(oled_handle_t dev);
esp_err_t visaNer(oled_handle_t dev);
#ifdef __cplusplus
}
#endif