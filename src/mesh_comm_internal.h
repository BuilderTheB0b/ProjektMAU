#ifndef MESH_COMM_INTERNAL_H
#define MESH_COMM_INTERNAL_H

#include "freertos/FreeRTOS.h"
#include "mesh_comm.h"

esp_err_t mesh_comm_set_node_status(const mesh_node_status_t *status);
esp_err_t mesh_comm_copy_peers(mesh_peer_directory_entry_t *entries, size_t capacity,
                               size_t *count);
bool mesh_comm_get_peer_mac(uint8_t node_id, uint8_t mac[6]);
esp_err_t mesh_comm_register_peer(uint8_t node_id, const uint8_t mac[6]);

bool mesh_comm_get_peer_node(const uint8_t mac[6], uint8_t *node_id);

typedef struct {
    uint8_t destination_node;
    message_type_t type;
    mesh_app_message_type_t app_type;
    message_priority_t priority;
    uint16_t payload_size;
    bool require_ack;
    mesh_comm_delivery_callback_t callback;
    void *context;
    uint8_t payload[MESH_COMM_MAX_PAYLOAD_SIZE];
} mesh_comm_tx_request_t;

esp_err_t mesh_comm_receive_tx_request(mesh_comm_tx_request_t *request, TickType_t wait_ticks,
                                       bool *received);

void mesh_comm_dispatch_received(uint8_t source_node, message_type_t type, const uint8_t *payload,
                                 size_t payload_size);

bool mesh_comm_dispatch_app_received(uint8_t source_node, mesh_app_message_type_t app_type,
                                     const uint8_t *payload, size_t payload_size);

#endif