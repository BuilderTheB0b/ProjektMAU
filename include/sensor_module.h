#include "driver/i2c_master.h"
extern i2c_master_bus_handle_t sensor_bus;

#ifndef SENSOR_MOUDULE_H
#define SENSOR_MOUDULE_H

typedef struct {
    int people;
    int detected;
} people_status_t;


void sensor_module_start(void);
people_status_t getPeople(void);
#endif