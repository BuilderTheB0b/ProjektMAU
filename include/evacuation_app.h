
#ifndef EVACUATION_APP_H
#define EVACUATION_APP_H

#include "esp_err.h"
#include "evacuation.h"
#include <stdbool.h>
#include <stdint.h>

void evacuation_app_set_alarm_callback(void (*callback)(uint8_t node_id, bool active));
esp_err_t evacuation_app_init(void);
esp_err_t evacuation_app_set_local_alarm(bool active);
esp_err_t evacuation_app_set_test_offline_mask(uint32_t mask);

esp_err_t evacuation_app_set_test_people_counts(const uint16_t counts[EVAC_NUM_NODES]);

#endif
