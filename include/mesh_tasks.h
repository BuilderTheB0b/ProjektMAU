/**
 * @file mesh_tasks.h
 * @brief Deklaration av FreeRTOS-uppgifter för ESP-MESH-kommunikation.
 *
 * Filen innehåller funktionsdeklarationer för sändning och
 * mottagning av meddelanden i mesh-nätverket.
 *
 * mesh_tx_task skickar köade meddelanden, heartbeat och nodstatus.
 *
 * mesh_rx_task tar emot meddelanden från andra noder och hanterar ACK,
 * nodregistrering, status och callbacks.
 */
#ifndef MESH_TASKS_H
#define MESH_TASKS_H

#include <stdint.h>

#include "esp_err.h"

void mesh_tasks_mark_peer_offline(uint8_t node_id);
esp_err_t mesh_tasks_init(void);

void mesh_tx_task(void *arg);
void mesh_rx_task(void *arg);

#endif