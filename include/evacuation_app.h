
#ifndef EVACUATION_APP_H
#define EVACUATION_APP_H

#include "esp_err.h"
#include <stdbool.h>

esp_err_t evacuation_app_init(void);
esp_err_t evacuation_app_set_local_alarm(bool active);

#endif
