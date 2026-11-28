#ifndef MESH_COMM_H
#define MESH_COMM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "mesh_messages.h"

#define MESH_COMM_MAX_PAYLOAD_SIZE MESH_MESSAGE_MAX_PAYLOAD_SIZE

esp_err_t mesh_comm_get_node_status(uint8_t node_id, mesh_node_status_t *status);

esp_err_t mesh_comm_init(void);

typedef void (*mesh_comm_receive_callback_t)(uint8_t source_node, message_type_t type,
                                             const uint8_t *payload, size_t payload_size,
                                             void *context);

/* Runs in the RX task; copy payload data before returning if it is needed later. */
typedef void (*mesh_comm_app_receive_callback_t)(uint8_t source_node,
                                                 mesh_app_message_type_t app_type,
                                                 const uint8_t *payload, size_t payload_size,
                                                 void *context);

typedef void (*mesh_comm_delivery_callback_t)(uint32_t message_id, uint8_t destination_node,
                                              esp_err_t result, void *context);

esp_err_t mesh_comm_register_callback(message_type_t type, mesh_comm_receive_callback_t callback,
                                      void *context);

/* Register or replace the callback for one application message ID. */
esp_err_t mesh_comm_register_app_callback(mesh_app_message_type_t app_type,
                                          mesh_comm_app_receive_callback_t callback, void *context);

esp_err_t mesh_comm_send(uint8_t destination_node, message_type_t type, message_priority_t priority,
                         const void *payload, size_t payload_size, bool require_ack,
                         mesh_comm_delivery_callback_t callback, void *context);

/* Queue a message for broadcast to all nodes through the mesh root. */
esp_err_t mesh_comm_broadcast(message_type_t type, message_priority_t priority,
                              const void *payload, size_t payload_size,
                              mesh_comm_delivery_callback_t callback, void *context);

/*
 * Queue application data for transmission. Application IDs are independent
 * of the built-in message_type_t values; ID zero is reserved.
 */
esp_err_t mesh_comm_send_app(uint8_t destination_node, mesh_app_message_type_t app_type,
                             message_priority_t priority, const void *payload, size_t payload_size,
                             bool require_ack, mesh_comm_delivery_callback_t callback,
                             void *context);

#endif