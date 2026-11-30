
#include "person_counter.h"
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>

#include "driver/i2c.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "VL53L1X_api.h"

#define I2C_PORT I2C_NUM_0
#define SDA_PIN 21
#define SCL_PIN 22
#define SENSOR_ADDRESS 0x52

#define CALIBRATION_MARGIN 150
#define CALIBRATION_SAMPLES 20
#define DEFAULT_DISTANCE 1500

#define HYSTERESIS 20
#define PASSAGE_TIMEOUT 3000
#define CLEAR_TIME 50

static int personCount = 0;

static const uint8_t zoneCenter[2] = {175, 231};

static int detectionDistance[2] = {
    DEFAULT_DISTANCE, DEFAULT_DISTANCE};

static bool occupied[2] = {false, false};

static int firstZone = 0;
static int lastZone = 0;

static uint64_t passageStart = 0;
static uint64_t lastDetection = 0;

static bool waitForClear = false;

static uint64_t millis(void)
{
    return esp_timer_get_time() / 1000;
}

static void initI2C(void)
{
    i2c_config_t config = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = SDA_PIN,
        .scl_io_num = SCL_PIN,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = 400000};

    ESP_ERROR_CHECK(i2c_param_config(I2C_PORT, &config));

    ESP_ERROR_CHECK(i2c_driver_install(
        I2C_PORT, I2C_MODE_MASTER, 0, 0, 0));
}

static bool initSensor(void)
{
    uint8_t bootState = 0;
    uint64_t start = millis();

    while (!bootState)
    {
        if (VL53L1X_BootState(
                SENSOR_ADDRESS, &bootState) != 0)
        {
            return false;
        }

        if (millis() - start > 1000)
        {
            return false;
        }

        vTaskDelay(1);
    }

    if (VL53L1X_SensorInit(SENSOR_ADDRESS) != 0 ||
        VL53L1X_SetDistanceMode(SENSOR_ADDRESS, 2) != 0 ||
        VL53L1X_SetTimingBudgetInMs(SENSOR_ADDRESS, 33) != 0 ||
        VL53L1X_SetInterMeasurementInMs(SENSOR_ADDRESS, 40) != 0 ||
        VL53L1X_SetROI(SENSOR_ADDRESS, 8, 16) != 0)
    {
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

    uint64_t start = millis();

    while (!ready)
    {
        if (VL53L1X_CheckForDataReady(
                SENSOR_ADDRESS, &ready) != 0 ||
            millis() - start > 150)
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

static void updatePersonCount(void)
{
    uint64_t now = millis();

    bool zoneA = occupied[0];
    bool zoneB = occupied[1];

    if (zoneA || zoneB)
    {
        lastDetection = now;
    }

    if (waitForClear)
    {
        if (!zoneA && !zoneB &&
            now - lastDetection >= CLEAR_TIME)
        {
            waitForClear = false;
        }

        return;
    }

    int currentZone = 0;

    if (zoneA && !zoneB)
    {
        currentZone = 1;
    }
    else if (zoneB && !zoneA)
    {
        currentZone = 2;
    }

    if (currentZone != 0)
    {
        if (firstZone == 0)
        {
            firstZone = currentZone;
            passageStart = now;
        }

        lastZone = currentZone;
    }

    if (firstZone != 0 &&
        !zoneA && !zoneB &&
        now - lastDetection >= CLEAR_TIME)
    {
        if (firstZone == 1 && lastZone == 2)
        {
            personCount++;

            printf("Going in!\n");
            printf("Antal personer: %d\n", personCount);
        }
        else if (firstZone == 2 && lastZone == 1)
        {
            if (personCount > 0)
            {
                personCount--;
            }

            printf("Going out!\n");
            printf("Antal personer: %d\n", personCount);
        }

        firstZone = 0;
        lastZone = 0;
    }

    if (firstZone != 0 &&
        now - passageStart > PASSAGE_TIMEOUT)
    {
        firstZone = 0;
        lastZone = 0;
        waitForClear = true;
    }
}

static void personCounterTask(void *parameters)
{
    (void)parameters;

    while (1)
    {
        readZone(0);
        readZone(1);

        updatePersonCount();

        vTaskDelay(1);
    }
}

void person_counter_start(void)
{
    initI2C();

    if (!initSensor())
    {
        printf("Sensorinitiering misslyckades\n");
        return;
    }

    calibrateSensor();

    printf("Personraknare startad\n");
    printf("Antal personer: 0\n");

    if (xTaskCreate(
            personCounterTask,
            "person_counter",
            4096,
            NULL,
            5,
            NULL) != pdPASS)
    {
        printf("Kunde inte starta personraknaren\n");
    }
}
