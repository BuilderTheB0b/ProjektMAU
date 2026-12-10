#include "speaker.h"
#include <stdatomic.h>
#include <stdint.h>
#include "sdkconfig.h"
#include "driver/dac_continuous.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#if CONFIG_DAC_DMA_AUTO_16BIT_ALIGN
typedef uint8_t sample_t;
#define SAMPLE(x) ((sample_t)(x))
#else
typedef uint16_t sample_t;
#define SAMPLE(x) ((sample_t)((x) << 8))
#endif

static sample_t sound[512], silence[512];
static dac_continuous_handle_t dac;
static TaskHandle_t task;
static atomic_bool alarm_on;

static void speaker_task(void *arg)
{
    (void)arg;
    bool active = false, beep = false;

    for (;;)
    {
        if (ulTaskNotifyTake(pdTRUE,
                             active ? pdMS_TO_TICKS(400) : portMAX_DELAY))
        {
            active = atomic_load(&alarm_on);
            beep = active;
        }
        else
        {
            beep = !beep;
        }

        ESP_ERROR_CHECK(dac_continuous_stop_cyclically(dac));
        ESP_ERROR_CHECK(dac_continuous_write_cyclically(
            dac, beep ? sound : silence, sizeof(sound), NULL));
    }
}

esp_err_t speaker_init(void)
{
    if (task != NULL)
        return ESP_OK;

    for (int i = 0; i < 512; i++)
    {
        sound[i] = SAMPLE(i % 16 < 8 ? 192 : 64);
        silence[i] = SAMPLE(128);
    }

    dac_continuous_config_t config = {
        .chan_mask = DAC_CHANNEL_MASK_CH0, /* GPIO25 */
        .desc_num = 4,
        .buf_size = 256,
        .freq_hz = 40000,
        .clk_src = DAC_DIGI_CLK_SRC_DEFAULT,
        .chan_mode = DAC_CHANNEL_MODE_SIMUL,
    };

    bool enabled = false, playing = false;
    esp_err_t err = dac_continuous_new_channels(&config, &dac);
    if (err != ESP_OK)
        return err;

    err = dac_continuous_enable(dac);
    if (err != ESP_OK)
        goto fail;
    enabled = true;

    err = dac_continuous_write_cyclically(
        dac, silence, sizeof(silence), NULL);
    if (err != ESP_OK)
        goto fail;
    playing = true;

    if (xTaskCreate(speaker_task, "speaker", 3072,
                    NULL, 3, &task) != pdPASS)
    {
        err = ESP_ERR_NO_MEM;
        goto fail;
    }

    xTaskNotifyGive(task);
    return ESP_OK;

fail:
    if (playing)
        dac_continuous_stop_cyclically(dac);
    if (enabled)
        dac_continuous_disable(dac);
    dac_continuous_del_channels(dac);
    dac = NULL;
    return err;
}

void speaker_set_alarm(bool active)
{
    bool previous = atomic_exchange(&alarm_on, active);
    if (previous != active && task != NULL)
        xTaskNotifyGive(task);
}