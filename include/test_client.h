#ifndef TEST_CLIENT_H
#define TEST_CLIENT_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

esp_err_t test_client_register_mesh_callback(void);

esp_err_t test_client_start(const char *server_ip, uint16_t port,
                            bool (*root_ready)(void));

#endif
