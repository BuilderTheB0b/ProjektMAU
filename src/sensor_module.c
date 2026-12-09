#include "sensor_module.h"
#include "mesh_comm.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_timer.h"
#include "esp_log.h"
#include <stdint.h>
#include <stdbool.h>
#include "esp_mesh.h"
#include "mesh_comm_internal.h"
#include "config.h"
#include "VL53L1X_api.h"
#include "oled.h"
#include "vl53l1_platform.h"
#include "driver/i2c_master.h"

static const char *TAG = "SENSOR_MOD";

#define APP_MSG_PEOPLE_STATUS ((mesh_app_message_type_t)0x0401u)
#define APP_MSG_ROUTE_UPDATE ((mesh_app_message_type_t)0x0402u)
#define DEST_NODE_ID 0 // 0 = root node

#define SENSOR_I2C_PORT I2C_NUM_0
#define OLED_I2C_PORT I2C_NUM_1
#define SDA_PIN 21
#define SCL_PIN 22
#define SENSOR_ADDRESS 0x29

#define CALIBRATION_MARGIN 150
#define CALIBRATION_SAMPLES 20
#define DEFAULT_DISTANCE 1500

#define HYSTERESIS 20
#define PASSAGE_TIMEOUT 3000
#define CLEAR_TIME 100

#define PIN_HMMD_IN GPIO_NUM_26
#define PIN_HMMD_OUT GPIO_NUM_27

#define SCREEN_SDA GPIO_NUM_5
#define SCREEN_SCL GPIO_NUM_4

oled_handle_t oled = NULL;
i2c_master_bus_handle_t sensor_bus = NULL;
static i2c_master_bus_handle_t oled_bus = NULL;
esp_err_t err;
static int personCount = 0;
static portMUX_TYPE count_lock = portMUX_INITIALIZER_UNLOCKED;
static int detected = 0;

static const uint8_t zoneCenter[2] = {175, 231};

static int detectionDistance[2] = {
    DEFAULT_DISTANCE, DEFAULT_DISTANCE};

static bool occupied[2] = {false, false};

static int64_t millis_now(void)
{
    return esp_timer_get_time() / 1000;
}

static void initI2C(void)
{

    i2c_master_bus_config_t sensor_bus_cfg = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = SENSOR_I2C_PORT,
        .sda_io_num = SDA_PIN,
        .scl_io_num = SCL_PIN,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    err = (i2c_new_master_bus(&sensor_bus_cfg, &sensor_bus));
    if (err != ESP_OK)
    {

        ESP_LOGW("sensor", " not detected (%s)", esp_err_to_name(err));
    }

    i2c_master_bus_config_t oled_bus_cfg = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = OLED_I2C_PORT,
        .sda_io_num = SCREEN_SDA,
        .scl_io_num = SCREEN_SCL,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    err = (i2c_new_master_bus(&oled_bus_cfg, &oled_bus));
    if (err != ESP_OK)
    {

        ESP_LOGW("OLED", "SH1107 not detected (%s)", esp_err_to_name(err));
    }

    oled_config_t oled_cfg = {
        .bus = oled_bus,
        .i2c_addr = SH1107_I2C_ADDR_DEF,
        .scl_speed_hz = 400000,
    };
    err = (oled_new(&oled_cfg, &oled));

    if (err != ESP_OK)
    {
        oled = NULL;
        ESP_LOGW("OLED", "SH1107 not detected (%s)", esp_err_to_name(err));
    }

    vl53l1_platform_set_bus(sensor_bus);
}

static bool initSensor(void)
{
    int8_t status = 0;
    uint8_t bootState = 0;
    uint64_t start = millis_now();

    // Configure input pins
    gpio_config_t in_cfg = {
        .pin_bit_mask = (1ULL << PIN_HMMD_IN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    err = (gpio_config(&in_cfg));
    if (err != ESP_OK)
    {

        ESP_LOGW("PINS", "PIN not detected (%s)", esp_err_to_name(err));
    }

    // Configure output pin 27
    gpio_config_t out_cfg = {
        .pin_bit_mask = (1ULL << PIN_HMMD_OUT),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    err = (gpio_config(&out_cfg));
    if (err != ESP_OK)
    {

        ESP_LOGW("PINS", "PIN not detected (%s)", esp_err_to_name(err));
    }
    while (!bootState)
    {
        status = VL53L1X_BootState(SENSOR_ADDRESS, &bootState);
        if (status != 0)
        {
            ESP_LOGE(TAG, "VL53L1X_BootState failed: %d", status);
            return false;
        }

        if (millis_now() - start > 1000)
        {
            ESP_LOGE(TAG, "VL53L1X_BootState timed out (bootState=%u)", bootState);
            return false;
        }

        vTaskDelay(1);
    }

    status = VL53L1X_SensorInit(SENSOR_ADDRESS);
    if (status != 0)
    {
        ESP_LOGE(TAG, "SensorInit failed: %d", status);
        return false;
    }

    status = VL53L1X_SetDistanceMode(SENSOR_ADDRESS, 2);
    if (status != 0)
    {
        ESP_LOGE(TAG, "SetDistanceMode failed: %d", status);
        return false;
    }

    status = VL53L1X_SetTimingBudgetInMs(SENSOR_ADDRESS, 33);
    if (status != 0)
    {
        ESP_LOGE(TAG, "SetTimingBudgetInMs failed: %d", status);
        return false;
    }

    status = VL53L1X_SetInterMeasurementInMs(SENSOR_ADDRESS, 40);
    if (status != 0)
    {
        ESP_LOGE(TAG, "SetInterMeasurementInMs failed: %d", status);
        return false;
    }

    status = VL53L1X_SetROI(SENSOR_ADDRESS, 8, 16);
    if (status != 0)
    {
        ESP_LOGE(TAG, "SetROI failed: %d", status);
        return false;
    }

    return true;
}

static bool measureZone(int zone, uint16_t *distance,
                        uint8_t *rangeStatus)
{
    uint8_t ready = 0;

    if (VL53L1X_SetROICenter(
            SENSOR_ADDRESS, zoneCenter[zone]) != 0)
    {
        return false;
    }

    if (VL53L1X_StartRanging(SENSOR_ADDRESS) != 0)
    {
        return false;
    }

    uint64_t start = millis_now();

    while (!ready)
    {
        if (VL53L1X_CheckForDataReady(
                SENSOR_ADDRESS, &ready) != 0 ||
            millis_now() - start > 150)
        {
            VL53L1X_StopRanging(SENSOR_ADDRESS);
            VL53L1X_ClearInterrupt(SENSOR_ADDRESS);
            return false;
        }

        if (!ready)
        {
            vTaskDelay(1);
        }
    }

    int8_t distanceResult =
        VL53L1X_GetDistance(SENSOR_ADDRESS, distance);

    int8_t statusResult =
        VL53L1X_GetRangeStatus(SENSOR_ADDRESS, rangeStatus);

    VL53L1X_StopRanging(SENSOR_ADDRESS);
    VL53L1X_ClearInterrupt(SENSOR_ADDRESS);

    return distanceResult == 0 && statusResult == 0;
}

static void calibrateSensor(void)
{
    printf("Kalibrering startar\n");
    printf("Hall passageomradet tomt\n");

    vTaskDelay(pdMS_TO_TICKS(3000));

    for (int zone = 0; zone < 2; zone++)
    {

        uint32_t totalDistance = 0;
        int validSamples = 0;
        int attempts = 0;

        while (validSamples < CALIBRATION_SAMPLES &&
               attempts < CALIBRATION_SAMPLES * 3)
        {
            uint16_t distance = 0;
            uint8_t rangeStatus = 0;

            attempts++;

            if (measureZone(zone, &distance, &rangeStatus) &&
                rangeStatus == 0 &&
                distance > 0)
            {
                totalDistance += distance;
                validSamples++;
            }

            vTaskDelay(1);
        }

        if (validSamples == CALIBRATION_SAMPLES)
        {
            int averageDistance =
                totalDistance / validSamples;

            if (averageDistance > CALIBRATION_MARGIN)
            {
                detectionDistance[zone] =
                    averageDistance - CALIBRATION_MARGIN;
            }
            else
            {
                detectionDistance[zone] = 0;
                printf("Varning: Bakgrunden ar for nara\n");
            }

            printf("Zon %d - Bakgrund: %d mm\n",
                   zone + 1, averageDistance);
        }
        else
        {
            detectionDistance[zone] = DEFAULT_DISTANCE;

            printf("Zon %d - Kalibrering misslyckades\n",
                   zone + 1);
        }

        if (detectionDistance[zone] == DEFAULT_DISTANCE)
        {
            printf("Zon %d - Reservgrans: %d mm\n",
                   zone + 1, DEFAULT_DISTANCE);
        }
        else
        {
            printf("Zon %d - Detektionsgrans: %d mm\n",
                   zone + 1, detectionDistance[zone]);
        }
    }

    printf("Kalibrering avslutad\n");
}

static void readZone(int zone)
{
    uint16_t distance = 0;
    uint8_t rangeStatus = 0;

    if (!measureZone(zone, &distance, &rangeStatus))
    {
        return;
    }

    if (rangeStatus != 0 || distance == 0)
    {
        occupied[zone] = false;
        return;
    }

    if (distance <= detectionDistance[zone])
    {
        occupied[zone] = true;
    }
    else if (distance >
             detectionDistance[zone] + HYSTERESIS)
    {
        occupied[zone] = false;
    }
}

static int updatePersonCount(void)
{
    static int state = 0;
    static uint64_t activeTime = 0;

    uint64_t now = millis_now();
    bool zoneA = occupied[0];
    bool zoneB = occupied[1];

    if (state == 0)
    {
        if (zoneA && !zoneB)
        {
            state = 1;
            activeTime = now;
        }
        else if (zoneB && !zoneA)
        {
            state = 2;
            activeTime = now;
        }
    }
    else
    {
        if ((now - activeTime) > PASSAGE_TIMEOUT)
        {
            state = 0;
        }
        else if (state == 1 && zoneB)
        {
            portENTER_CRITICAL(&count_lock);
            personCount++;
            portEXIT_CRITICAL(&count_lock);
            printf("Going in!\n");
            state = 0;
            vTaskDelay(pdMS_TO_TICKS(300));
        }
        else if (state == 2 && zoneA)
        {
            portENTER_CRITICAL(&count_lock);
            if (personCount > 0)
            {
                personCount--;
            }
            portEXIT_CRITICAL(&count_lock);
            printf("Going out!\n");
            state = 0;
            vTaskDelay(pdMS_TO_TICKS(300));
        }
    }

    portENTER_CRITICAL(&count_lock);
    int current_count = personCount;
    portEXIT_CRITICAL(&count_lock);
    return current_count;
}

static void screen_task(void *arg)
{
    (void)arg;
    while (oled == NULL)
    {
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    char line2[32];
    while (true)
    {

        int count = personCount;

        snprintf(line2, sizeof(line2), "People:%d", count);
        oled_clear(oled);

        oled_draw_string(oled, 4, 20, "Node s Ready", true, 2);
        oled_draw_string(oled, 4, 70, line2, true, 3);

        oled_flush(oled);

        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

static void sensor_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "Waiting for mesh layer...");
    while (esp_mesh_get_layer() == 0)
    {
        vTaskDelay(pdMS_TO_TICKS(500));
    }
    ESP_LOGI(TAG, "Mesh layer ready: %d", esp_mesh_get_layer());

    initI2C();

    if (!initSensor())
    {
        ESP_LOGE(TAG, "VL53L1X initSensor() failed! Check wiring/I2C/0x52");
        while (true)
        {
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }
    ESP_LOGI(TAG, "VL53L1X initialized OK");

    calibrateSensor();

    printf("Personraknare startad\n");
    printf("Antal personer: 0\n");

    while (true)
    {
        readZone(0);
        readZone(1);

        detected = gpio_get_level(PIN_HMMD_IN) ? 1 : 0;
        personCount = updatePersonCount();

        printf("People: %d, detected: %d", personCount, detected);
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

people_status_t getPeople(void)
{
    people_status_t status;

    status.people = personCount;

    status.detected = detected;

    return status;
}

void sensor_module_start(void)
{
    xTaskCreate(sensor_task, "sensor_task", 4096, NULL, 5, NULL);
    xTaskCreate(screen_task, "screen_task", 4096, NULL, 5, NULL);
}
