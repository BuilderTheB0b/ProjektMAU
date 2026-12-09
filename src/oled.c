#include "oled.h"
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_check.h"

#define SH1107_CTRL_CMD 0x00
#define SH1107_CTRL_DATA 0x40
#define SH1107_BUF_SIZE (SH1107_WIDTH * SH1107_PAGES)

struct oled_t
{
    i2c_master_dev_handle_t i2c_dev;
    uint8_t fb[SH1107_BUF_SIZE];
};

// Compact 5x7 ASCII font (32..126), each byte is a column (LSB = top)
static const uint8_t FONT_5X7[][5] = {
    {0x00, 0x00, 0x00, 0x00, 0x00}, // ' ' (32)
    {0x00, 0x00, 0x5F, 0x00, 0x00}, // '!'
    {0x00, 0x07, 0x00, 0x07, 0x00}, // '"'
    {0x14, 0x7F, 0x14, 0x7F, 0x14}, // '#'
    {0x24, 0x2A, 0x7F, 0x2A, 0x12}, // '$'
    {0x23, 0x13, 0x08, 0x64, 0x62}, // '%'
    {0x36, 0x49, 0x55, 0x22, 0x50}, // '&'
    {0x00, 0x05, 0x03, 0x00, 0x00}, // '\''
    {0x00, 0x1C, 0x22, 0x41, 0x00}, // '('
    {0x00, 0x41, 0x22, 0x1C, 0x00}, // ')'
    {0x14, 0x08, 0x3E, 0x08, 0x14}, // '*'
    {0x08, 0x08, 0x3E, 0x08, 0x08}, // '+'
    {0x00, 0x50, 0x30, 0x00, 0x00}, // ','
    {0x08, 0x08, 0x08, 0x08, 0x08}, // '-'
    {0x00, 0x60, 0x60, 0x00, 0x00}, // '.'
    {0x20, 0x10, 0x08, 0x04, 0x02}, // '/'
    {0x3E, 0x51, 0x49, 0x45, 0x3E}, // '0' (48)
    {0x00, 0x42, 0x7F, 0x40, 0x00}, // '1'
    {0x42, 0x61, 0x51, 0x49, 0x46}, // '2'
    {0x21, 0x41, 0x45, 0x4B, 0x31}, // '3'
    {0x18, 0x14, 0x12, 0x7F, 0x10}, // '4'
    {0x27, 0x45, 0x45, 0x45, 0x39}, // '5'
    {0x3C, 0x4A, 0x49, 0x49, 0x30}, // '6'
    {0x01, 0x71, 0x09, 0x05, 0x03}, // '7'
    {0x36, 0x49, 0x49, 0x49, 0x36}, // '8'
    {0x06, 0x49, 0x49, 0x29, 0x1E}, // '9'
    {0x00, 0x36, 0x36, 0x00, 0x00}, // ':'
    {0x00, 0x56, 0x36, 0x00, 0x00}, // ';'
    {0x08, 0x14, 0x22, 0x41, 0x00}, // '<'
    {0x14, 0x14, 0x14, 0x14, 0x14}, // '='
    {0x00, 0x41, 0x22, 0x14, 0x08}, // '>'
    {0x02, 0x01, 0x51, 0x09, 0x06}, // '?'
    {0x32, 0x49, 0x79, 0x41, 0x3E}, // '@'
    {0x7E, 0x11, 0x11, 0x11, 0x7E}, // 'A' (65)
    {0x7F, 0x49, 0x49, 0x49, 0x36}, // 'B'
    {0x3E, 0x41, 0x41, 0x41, 0x22}, // 'C'
    {0x7F, 0x41, 0x41, 0x22, 0x1C}, // 'D'
    {0x7F, 0x49, 0x49, 0x49, 0x41}, // 'E'
    {0x7F, 0x09, 0x09, 0x09, 0x01}, // 'F'
    {0x3E, 0x41, 0x49, 0x49, 0x7A}, // 'G'
    {0x7F, 0x08, 0x08, 0x08, 0x7F}, // 'H'
    {0x00, 0x41, 0x7F, 0x41, 0x00}, // 'I'
    {0x20, 0x40, 0x41, 0x3F, 0x01}, // 'J'
    {0x7F, 0x08, 0x14, 0x22, 0x41}, // 'K'
    {0x7F, 0x40, 0x40, 0x40, 0x40}, // 'L'
    {0x7F, 0x02, 0x0C, 0x02, 0x7F}, // 'M'
    {0x7F, 0x04, 0x08, 0x10, 0x7F}, // 'N'
    {0x3E, 0x41, 0x41, 0x41, 0x3E}, // 'O'
    {0x7F, 0x09, 0x09, 0x09, 0x06}, // 'P'
    {0x3E, 0x41, 0x51, 0x21, 0x5E}, // 'Q'
    {0x7F, 0x09, 0x19, 0x29, 0x46}, // 'R'
    {0x46, 0x49, 0x49, 0x49, 0x31}, // 'S'
    {0x01, 0x01, 0x7F, 0x01, 0x01}, // 'T'
    {0x3F, 0x40, 0x40, 0x40, 0x3F}, // 'U'
    {0x1F, 0x20, 0x40, 0x20, 0x1F}, // 'V'
    {0x3F, 0x40, 0x38, 0x40, 0x3F}, // 'W'
    {0x63, 0x14, 0x08, 0x14, 0x63}, // 'X'
    {0x07, 0x08, 0x70, 0x08, 0x07}, // 'Y'
    {0x61, 0x51, 0x49, 0x45, 0x43}, // 'Z'
    {0x00, 0x7F, 0x41, 0x41, 0x00}, // '['
    {0x02, 0x04, 0x08, 0x10, 0x20}, // '\\'
    {0x00, 0x41, 0x41, 0x7F, 0x00}, // ']'
    {0x04, 0x02, 0x01, 0x02, 0x04}, // '^'
    {0x40, 0x40, 0x40, 0x40, 0x40}, // '_'
    {0x00, 0x01, 0x02, 0x04, 0x00}, // '`'
    {0x20, 0x54, 0x54, 0x54, 0x78}, // 'a' (97)
    {0x7F, 0x48, 0x44, 0x44, 0x38}, // 'b'
    {0x38, 0x44, 0x44, 0x44, 0x20}, // 'c'
    {0x38, 0x44, 0x44, 0x48, 0x7F}, // 'd'
    {0x38, 0x54, 0x54, 0x54, 0x18}, // 'e'
    {0x08, 0x7E, 0x09, 0x01, 0x02}, // 'f'
    {0x0C, 0x52, 0x52, 0x52, 0x3E}, // 'g'
    {0x7F, 0x08, 0x04, 0x04, 0x78}, // 'h'
    {0x00, 0x44, 0x7D, 0x40, 0x00}, // 'i'
    {0x20, 0x40, 0x44, 0x3D, 0x00}, // 'j'
    {0x7F, 0x10, 0x28, 0x44, 0x00}, // 'k'
    {0x00, 0x41, 0x7F, 0x40, 0x00}, // 'l'
    {0x7C, 0x04, 0x18, 0x04, 0x78}, // 'm'
    {0x7C, 0x08, 0x04, 0x04, 0x78}, // 'n'
    {0x38, 0x44, 0x44, 0x44, 0x38}, // 'o'
    {0x7C, 0x14, 0x14, 0x14, 0x08}, // 'p'
    {0x08, 0x14, 0x14, 0x18, 0x7C}, // 'q'
    {0x7C, 0x08, 0x04, 0x04, 0x08}, // 'r'
    {0x48, 0x54, 0x54, 0x54, 0x20}, // 's'
    {0x04, 0x3F, 0x44, 0x40, 0x20}, // 't'
    {0x3C, 0x40, 0x40, 0x20, 0x7C}, // 'u'
    {0x1C, 0x20, 0x40, 0x20, 0x1C}, // 'v'
    {0x3C, 0x40, 0x30, 0x40, 0x3C}, // 'w'
    {0x44, 0x28, 0x10, 0x28, 0x44}, // 'x'
    {0x0C, 0x50, 0x50, 0x50, 0x3C}, // 'y'
    {0x44, 0x64, 0x54, 0x4C, 0x44}, // 'z'
    {0x00, 0x08, 0x36, 0x41, 0x00}, // '{'
    {0x00, 0x00, 0x7F, 0x00, 0x00}, // '|'
    {0x00, 0x41, 0x36, 0x08, 0x00}, // '}'
    {0x08, 0x08, 0x2A, 0x1C, 0x08}, // '~'
};

static esp_err_t write_cmd(oled_handle_t dev, uint8_t cmd)
{
    uint8_t buf[2] = {SH1107_CTRL_CMD, cmd};
    return i2c_master_transmit(dev->i2c_dev, buf, sizeof(buf), -1);
}

static esp_err_t write_page_data(oled_handle_t dev, uint8_t page, const uint8_t *data, size_t len)
{
    uint8_t pkt[1 + SH1107_WIDTH];
    if (len > SH1107_WIDTH)
    {
        return ESP_ERR_INVALID_SIZE;
    }
    ESP_RETURN_ON_ERROR(write_cmd(dev, 0xB0 | (page & 0x0F)), "sh1107", "page addr failed");
    ESP_RETURN_ON_ERROR(write_cmd(dev, 0x00), "sh1107", "col low failed");
    ESP_RETURN_ON_ERROR(write_cmd(dev, 0x10), "sh1107", "col high failed");

    pkt[0] = SH1107_CTRL_DATA;
    memcpy(&pkt[1], data, len);
    return i2c_master_transmit(dev->i2c_dev, pkt, 1 + len, -1);
}

esp_err_t oled_new(const oled_config_t *config, oled_handle_t *ret_handle)
{
    ESP_RETURN_ON_FALSE(config && config->bus && ret_handle, ESP_ERR_INVALID_ARG, "sh1107", "bad arg");

    oled_handle_t dev = calloc(1, sizeof(struct oled_t));
    ESP_RETURN_ON_FALSE(dev, ESP_ERR_NO_MEM, "sh1107", "no mem");

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = config->i2c_addr ? config->i2c_addr : SH1107_I2C_ADDR_DEF,
        .scl_speed_hz = config->scl_speed_hz ? config->scl_speed_hz : 400000,
    };
    esp_err_t err = i2c_master_bus_add_device(config->bus, &dev_cfg, &dev->i2c_dev);
    if (err != ESP_OK)
    {
        free(dev);
        return err;
    }

    const uint8_t init_cmds[] = {
        0xAE, // Display OFF
        0xDC,
        0x00, // Set display start line = 0
        0x81,
        0x80, // Contrast
        0x20, // Page addressing mode
        0xA0, // Segment remap
        0xC0, // Common output scan direction
        0xA8,
        0x7F, // Multiplex ratio = 128 s(0x7F)
        0xD3,
        0x00, // Display offset = 0
        0xD5,
        0x50, // Clock divide / oscillator frequency
        0xD9,
        0x1F, // Pre-charge period
        0xDB,
        0x27, // VCOMH deselect level
        0xA6, // Normal display (not inverted)
        0xA4, // Output follows RAM content
        0xAF, // Display ON
    };

    for (size_t i = 0; i < sizeof(init_cmds); i++)
    {
        err = write_cmd(dev, init_cmds[i]);
        if (err != ESP_OK)
        {
            oled_del(dev);
            return err;
        }
    }

    vTaskDelay(pdMS_TO_TICKS(50));
    oled_clear(dev);
    oled_flush(dev);

    *ret_handle = dev;
    return ESP_OK;
}

esp_err_t oled_del(oled_handle_t dev)
{
    if (!dev)
        return ESP_OK;
    if (dev->i2c_dev)
    {
        i2c_master_bus_rm_device(dev->i2c_dev);
    }
    free(dev);
    return ESP_OK;
}

esp_err_t oled_clear(oled_handle_t dev)
{
    ESP_RETURN_ON_FALSE(dev, ESP_ERR_INVALID_ARG, "sh1107", "bad arg");
    memset(dev->fb, 0x00, sizeof(dev->fb));
    return ESP_OK;
}

esp_err_t oled_flush(oled_handle_t dev)
{
    ESP_RETURN_ON_FALSE(dev, ESP_ERR_INVALID_ARG, "sh1107", "bad arg");
    for (int page = 0; page < SH1107_PAGES; page++)
    {
        ESP_RETURN_ON_ERROR(
            write_page_data(dev, (uint8_t)page, &dev->fb[page * SH1107_WIDTH], SH1107_WIDTH),
            "sh1107", "flush failed");
    }
    return ESP_OK;
}

esp_err_t oled_set_pixel(oled_handle_t dev, int x, int y, bool on)
{
    ESP_RETURN_ON_FALSE(dev, ESP_ERR_INVALID_ARG, "sh1107", "bad arg");
    if (x < 0 || x >= SH1107_WIDTH || y < 0 || y >= SH1107_HEIGHT)
    {
        return ESP_OK;
    }
    uint8_t *byte = &dev->fb[(y / 8) * SH1107_WIDTH + x];
    uint8_t mask = (uint8_t)(1U << (y % 8));
    if (on)
    {
        *byte |= mask;
    }
    else
    {
        *byte &= (uint8_t)~mask;
    }
    return ESP_OK;
}

esp_err_t oled_draw_char(oled_handle_t dev, int x, int y, char c, bool on, int size)
{
    ESP_RETURN_ON_FALSE(dev, ESP_ERR_INVALID_ARG, "sh1107", "bad arg");
    if (c < 32 || c > 126)
        c = ' ';
    const uint8_t *glyph = FONT_5X7[c - 32];
    for (int col = 0; col < 5; col++)
    {
        uint8_t line = glyph[col];
        for (int row = 0; row < 7; row++)
        {
            int bx = col * size + x;
            int by = row * size + y;
            if (line & (1U << row))
            {

                for (size_t yi = 0; yi < size; yi++)
                {
                    for (size_t xi = 0; xi < size; xi++)
                    {
                        oled_set_pixel(dev, bx + xi, by + yi, on);
                    }
                }
            }
        }
    }
    return ESP_OK;
}

esp_err_t oled_draw_line(oled_handle_t dev, int x0, int y0, int x1, int y1)
{

    ESP_RETURN_ON_FALSE(dev, ESP_ERR_INVALID_ARG, "sh1107", "bad arg");
    int dx = abs(x1 - x0);
    int sx = (x0 < x1) ? 1 : -1;

    int dy = -abs(y1 - y0);
    int sy = (y0 < y1) ? 1 : -1;

    int err = dx + dy;

    while (1)
    {

        oled_set_pixel(dev, x0, y0, true);

        if (x0 == x1 && y0 == y1)
        {
            break;
        }

        int e2 = 2 * err;

        if (e2 >= dy)
        {
            err += dy;
            x0 += sx;
        }

        if (e2 <= dx)
        {
            err += dx;
            y0 += sy;
        }
    }
    return ESP_OK;
}

esp_err_t oled_draw_string(oled_handle_t dev, int x, int y, const char *str, bool on, int size)
{
    ESP_RETURN_ON_FALSE(dev && str, ESP_ERR_INVALID_ARG, "sh1107", "bad arg");
    int cursor_x = x;
    int cursor_y = y;
    for (size_t i = 0; str[i] != '\0'; i++)
    {
        if (str[i] == '\n')
        {
            cursor_x = x;
            cursor_y += y;
            continue;
        }
        oled_draw_char(dev, cursor_x, cursor_y, str[i], on, size);
        cursor_x += (6*size);
        if (120 < cursor_x)
        {
            cursor_x = x;
            cursor_y += 8 * size;
            continue;
        }
    }
    return ESP_OK;
}

esp_err_t oled_set_contrast(oled_handle_t dev, uint8_t contrast)
{
    ESP_RETURN_ON_FALSE(dev, ESP_ERR_INVALID_ARG, "sh1107", "bad arg");
    ESP_RETURN_ON_ERROR(write_cmd(dev, 0x81), "sh1107", "contrast cmd");
    return write_cmd(dev, contrast);
}

esp_err_t oled_display_on(oled_handle_t dev, bool on)
{
    ESP_RETURN_ON_FALSE(dev, ESP_ERR_INVALID_ARG, "sh1107", "bad arg");
    return write_cmd(dev, on ? 0xAF : 0xAE);
}

/// ALLA FORMER

// =====================================
// VISA VARNING
// =====================================

esp_err_t visaVarning(oled_handle_t dev)
{

    oled_clear(dev);

    oled_draw_string(dev, 39, 8, "VARNING", true, 1);
    return ESP_OK;
}

// =====================================
// PIL HÖGER
// =====================================

esp_err_t visaHoger(oled_handle_t dev)
{
    visaVarning(dev);

    oled_draw_line(dev, 20, 75, 108, 75);
    oled_draw_line(dev, 82, 49, 108, 75);
    oled_draw_line(dev, 82, 101, 108, 75);

    oled_flush(dev);
    return ESP_OK;
}

// =====================================
// PIL VÄNSTER
// =====================================

esp_err_t visaVanster(oled_handle_t dev)
{
    visaVarning(dev);

    oled_draw_line(dev, 20, 75, 108, 75);
    oled_draw_line(dev, 20, 75, 46, 49);
    oled_draw_line(dev, 20, 75, 46, 101);

    oled_flush(dev);
    return ESP_OK;
}
// =====================================
// PIL UPP
// =====================================

esp_err_t visaUpp(oled_handle_t dev)
{
    visaVarning(dev);

    oled_draw_line(dev, 64, 115, 64, 35);
    oled_draw_line(dev, 38, 61, 64, 35);
    oled_draw_line(dev, 90, 61, 64, 35);

    oled_flush(dev);
    return ESP_OK;
}
// =====================================
// PIL NER
// =====================================

esp_err_t visaNer(oled_handle_t dev)
{
    visaVarning(dev);

    oled_draw_line(dev, 64, 35, 64, 115);
    oled_draw_line(dev, 38, 89, 64, 115);
    oled_draw_line(dev, 90, 89, 64, 115);

    oled_flush(dev);
    return ESP_OK;
}
