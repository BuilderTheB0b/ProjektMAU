#include "mesh_comm_internal.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include <string.h>
#include "config.h"

#define MESH_COMM_CALLBACK_SLOTS 8
#define MESH_COMM_TX_QUEUE_LENGTH 8
#define MESH_NODE_STATUS_TIMEOUT_MS 30000

typedef struct {
    bool used;
    message_type_t type;
    mesh_comm_receive_callback_t callback;
    void *context;
} callback_entry_t;

typedef struct {
    bool used;
    mesh_app_message_type_t app_type;
    mesh_comm_app_receive_callback_t callback;
    void *context;
} app_callback_entry_t;

typedef struct {
    bool used;
    uint8_t node_id;
    uint8_t mac[6];
} peer_entry_t;

static callback_entry_t callbacks[MESH_COMM_CALLBACK_SLOTS];
static app_callback_entry_t app_callbacks[MESH_COMM_APP_CALLBACK_SLOTS];
static peer_entry_t peers[MESH_COMM_MAX_NODES];
static portMUX_TYPE peer_table_lock = portMUX_INITIALIZER_UNLOCKED;
static QueueHandle_t tx_queue;
typedef struct {
    bool used;
    mesh_node_status_t status;
    TickType_t updated_at;
} node_status_entry_t;

static node_status_entry_t node_statuses[MESH_COMM_MAX_NODES];
static portMUX_TYPE node_status_lock = portMUX_INITIALIZER_UNLOCKED;

bool mesh_comm_get_peer_node(const uint8_t mac[6], uint8_t *node_id) {
    if (mac == NULL || node_id == NULL) {
        return false;
    }

    taskENTER_CRITICAL(&peer_table_lock);

    for (size_t i = 0; i < MESH_COMM_MAX_NODES; ++i) {
        if (peers[i].used && memcmp(peers[i].mac, mac, sizeof(peers[i].mac)) == 0) {
            *node_id = peers[i].node_id;
            taskEXIT_CRITICAL(&peer_table_lock);
            return true;
        }
    }

    taskEXIT_CRITICAL(&peer_table_lock);
    return false;
}

esp_err_t mesh_comm_init(void) {
    if (tx_queue != NULL) {
        return ESP_OK;
    }

    tx_queue = xQueueCreate(MESH_COMM_TX_QUEUE_LENGTH, sizeof(mesh_comm_tx_request_t));

    return tx_queue != NULL ? ESP_OK : ESP_ERR_NO_MEM;
}

static esp_err_t enqueue_message(uint8_t destination_node, message_type_t type,
                                 mesh_app_message_type_t app_type, message_priority_t priority,
                                 const void *payload, size_t payload_size, bool require_ack,
                                 mesh_comm_delivery_callback_t callback, void *context) {
    if ((int)type < (int)MSG_HEARTBEAT || type >= MSG_TYPE_COUNT ||
        (type == MSG_APP_DATA && app_type == MESH_APP_MESSAGE_TYPE_INVALID) ||
        (type != MSG_APP_DATA && app_type != MESH_APP_MESSAGE_TYPE_INVALID) ||
        (int)priority < (int)PRIORITY_LOW || priority > PRIORITY_HIGH ||
        payload_size > MESH_COMM_MAX_PAYLOAD_SIZE || (payload_size > 0 && payload == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }

    if (tx_queue == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    mesh_comm_tx_request_t request = {.destination_node = destination_node,
                                      .type = type,
                                      .app_type = app_type,
                                      .priority = priority,
                                      .payload_size = (uint16_t)payload_size,
                                      .require_ack = require_ack,
                                      .callback = callback,
                                      .context = context};

    if (payload_size > 0) {
        memcpy(request.payload, payload, payload_size);
    }

    if (xQueueSend(tx_queue, &request, 0) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    return ESP_OK;
}

esp_err_t mesh_comm_send(uint8_t destination_node, message_type_t type, message_priority_t priority,
                         const void *payload, size_t payload_size, bool require_ack,
                         mesh_comm_delivery_callback_t callback, void *context) {
    if (type == MSG_APP_DATA) {
        return ESP_ERR_INVALID_ARG;
    }

    return enqueue_message(destination_node, type, MESH_APP_MESSAGE_TYPE_INVALID, priority, payload,
                           payload_size, require_ack, callback, context);
}

esp_err_t mesh_comm_broadcast(message_type_t type, message_priority_t priority,
                              const void *payload, size_t payload_size,
                              mesh_comm_delivery_callback_t callback, void *context) {
    if (type != MSG_ALARM_ON && type != MSG_ALARM_OFF) {
        return ESP_ERR_INVALID_ARG;
    }

    return enqueue_message(MESH_BROADCAST_NODE_ID, type, MESH_APP_MESSAGE_TYPE_INVALID, priority,
                           payload, payload_size, true, callback, context);
}

esp_err_t mesh_comm_send_app(uint8_t destination_node, mesh_app_message_type_t app_type,
                             message_priority_t priority, const void *payload, size_t payload_size,
                             bool require_ack, mesh_comm_delivery_callback_t callback,
                             void *context) {
    if (app_type == MESH_APP_MESSAGE_TYPE_INVALID) {
        return ESP_ERR_INVALID_ARG;
    }

    return enqueue_message(destination_node, MSG_APP_DATA, app_type, priority, payload,
                           payload_size, require_ack, callback, context);
}

esp_err_t mesh_comm_receive_tx_request(mesh_comm_tx_request_t *request, TickType_t wait_ticks,
                                       bool *received) {
    if (request == NULL || received == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (tx_queue == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    *received = xQueueReceive(tx_queue, request, wait_ticks) == pdTRUE;
    return ESP_OK;
}
esp_err_t mesh_comm_register_peer(uint8_t node_id, const uint8_t mac[6]) {
    if (node_id == 0 || mac == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    taskENTER_CRITICAL(&peer_table_lock);

    peer_entry_t *free_entry = NULL;
    for (size_t i = 0; i < MESH_COMM_MAX_NODES; ++i) {
        if (peers[i].used && peers[i].node_id == node_id) {
            memcpy(peers[i].mac, mac, sizeof(peers[i].mac));
            taskEXIT_CRITICAL(&peer_table_lock);
            return ESP_OK;
        }

        if (!peers[i].used && free_entry == NULL) {
            free_entry = &peers[i];
        }
    }

    if (free_entry == NULL) {
        taskEXIT_CRITICAL(&peer_table_lock);
        return ESP_ERR_NO_MEM;
    }

    free_entry->node_id = node_id;
    memcpy(free_entry->mac, mac, sizeof(free_entry->mac));
    free_entry->used = true;

    taskEXIT_CRITICAL(&peer_table_lock);
    return ESP_OK;
}

esp_err_t mesh_comm_set_node_status(const mesh_node_status_t *status) {
    if (status == NULL || status->node_id == 0 || status->online > 1) {
        return ESP_ERR_INVALID_ARG;
    }

    node_status_entry_t *free_entry = NULL;
    TickType_t now = xTaskGetTickCount();

    taskENTER_CRITICAL(&node_status_lock);

    for (size_t i = 0; i < MESH_COMM_MAX_NODES; ++i) {
        if (node_statuses[i].used && node_statuses[i].status.node_id == status->node_id) {
            node_statuses[i].status = *status;
            node_statuses[i].updated_at = now;
            taskEXIT_CRITICAL(&node_status_lock);
            return ESP_OK;
        }

        if (!node_statuses[i].used && free_entry == NULL) {
            free_entry = &node_statuses[i];
        }
    }

    if (free_entry == NULL) {
        taskEXIT_CRITICAL(&node_status_lock);
        return ESP_ERR_NO_MEM;
    }

    free_entry->status = *status;
    free_entry->updated_at = now;
    free_entry->used = true;

    taskEXIT_CRITICAL(&node_status_lock);
    return ESP_OK;
}

esp_err_t mesh_comm_get_node_status(uint8_t node_id, mesh_node_status_t *status) {
    if (node_id == 0 || status == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    taskENTER_CRITICAL(&node_status_lock);

    for (size_t i = 0; i < MESH_COMM_MAX_NODES; ++i) {
        if (node_statuses[i].used && node_statuses[i].status.node_id == node_id) {
            *status = node_statuses[i].status;
            TickType_t updated_at = node_statuses[i].updated_at;
            taskEXIT_CRITICAL(&node_status_lock);
            if (xTaskGetTickCount() - updated_at >=
                pdMS_TO_TICKS(MESH_NODE_STATUS_TIMEOUT_MS)) {
                status->online = 0;
            }
            return ESP_OK;
        }
    }

    taskEXIT_CRITICAL(&node_status_lock);
    return ESP_ERR_NOT_FOUND;
}

esp_err_t mesh_comm_copy_peers(mesh_peer_directory_entry_t *entries, size_t capacity,
                               size_t *count) {
    if (count == NULL || (capacity > 0 && entries == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }

    taskENTER_CRITICAL(&peer_table_lock);

    size_t peer_count = 0;
    for (size_t i = 0; i < MESH_COMM_MAX_NODES; ++i) {
        if (peers[i].used) {
            ++peer_count;
        }
    }

    *count = peer_count;

    if (peer_count > capacity) {
        taskEXIT_CRITICAL(&peer_table_lock);
        return ESP_ERR_INVALID_SIZE;
    }

    size_t copied = 0;
    for (size_t i = 0; i < MESH_COMM_MAX_NODES; ++i) {
        if (peers[i].used) {
            entries[copied].node_id = peers[i].node_id;
            memcpy(entries[copied].mac, peers[i].mac, sizeof(entries[copied].mac));
            ++copied;
        }
    }

    taskEXIT_CRITICAL(&peer_table_lock);
    return ESP_OK;
}

bool mesh_comm_get_peer_mac(uint8_t node_id, uint8_t mac[6]) {
    if (node_id == 0 || mac == NULL) {
        return false;
    }

    bool found = false;
    taskENTER_CRITICAL(&peer_table_lock);

    for (size_t i = 0; i < MESH_COMM_MAX_NODES; ++i) {
        if (peers[i].used && peers[i].node_id == node_id) {
            memcpy(mac, peers[i].mac, sizeof(peers[i].mac));
            found = true;
            break;
        }
    }

    taskEXIT_CRITICAL(&peer_table_lock);
    return found;
}

esp_err_t mesh_comm_register_callback(message_type_t type, mesh_comm_receive_callback_t callback,
                                      void *context) {
    if ((int)type < (int)MSG_HEARTBEAT || type >= MSG_TYPE_COUNT || type == MSG_APP_DATA ||
        callback == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    callback_entry_t *free_entry = NULL;

    for (size_t i = 0; i < MESH_COMM_CALLBACK_SLOTS; ++i) {
        if (callbacks[i].used && callbacks[i].type == type) {
            callbacks[i].callback = callback;
            callbacks[i].context = context;
            return ESP_OK;
        }

        if (!callbacks[i].used && free_entry == NULL) {
            free_entry = &callbacks[i];
        }
    }

    if (free_entry == NULL) {
        return ESP_ERR_NO_MEM;
    }

    free_entry->used = true;
    free_entry->type = type;
    free_entry->callback = callback;
    free_entry->context = context;
    return ESP_OK;
}

esp_err_t mesh_comm_register_app_callback(mesh_app_message_type_t app_type,
                                          mesh_comm_app_receive_callback_t callback,
                                          void *context) {
    if (app_type == MESH_APP_MESSAGE_TYPE_INVALID || callback == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    app_callback_entry_t *free_entry = NULL;

    for (size_t i = 0; i < MESH_COMM_APP_CALLBACK_SLOTS; ++i) {
        if (app_callbacks[i].used && app_callbacks[i].app_type == app_type) {
            app_callbacks[i].callback = callback;
            app_callbacks[i].context = context;
            return ESP_OK;
        }

        if (!app_callbacks[i].used && free_entry == NULL) {
            free_entry = &app_callbacks[i];
        }
    }

    if (free_entry == NULL) {
        return ESP_ERR_NO_MEM;
    }

    free_entry->used = true;
    free_entry->app_type = app_type;
    free_entry->callback = callback;
    free_entry->context = context;
    return ESP_OK;
}

void mesh_comm_dispatch_received(uint8_t source_node, message_type_t type, const uint8_t *payload,
                                 size_t payload_size) {
    for (size_t i = 0; i < MESH_COMM_CALLBACK_SLOTS; ++i) {
        if (callbacks[i].used && callbacks[i].type == type) {
            callbacks[i].callback(source_node, type, payload, payload_size, callbacks[i].context);
            return;
        }
    }
}

bool mesh_comm_dispatch_app_received(uint8_t source_node, mesh_app_message_type_t app_type,
                                     const uint8_t *payload, size_t payload_size) {
    for (size_t i = 0; i < MESH_COMM_APP_CALLBACK_SLOTS; ++i) {
        if (app_callbacks[i].used && app_callbacks[i].app_type == app_type) {
            app_callbacks[i].callback(source_node, app_type, payload, payload_size,
                                      app_callbacks[i].context);
            return true;
        }
    }

    return false;
}