#include "mesh_tasks.h"
#include "mesh_comm_internal.h"
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_mesh.h"
#include "mesh_messages.h"
#include "config.h"
#include "esp_wifi.h"
#include <stdbool.h>
#include <stddef.h>

#define MESH_HEARTBEAT_INTERVAL_MS 10000
#define MESH_HEARTBEAT_TIMEOUT_MS 30000
#define MESH_STATUS_SNAPSHOT_INTERVAL_MS 5000
#define MESH_ACK_TIMEOUT_MS 2000
#define MESH_ACK_MAX_ATTEMPTS 3
static const char *TAG_RX = "MESH_RX";

typedef struct {
    uint32_t message_id;
    uint8_t source_node;
    uint8_t destination_node;
} ack_notice_t;

#define MESH_HEARTBEAT_MAX_PEERS MESH_COMM_MAX_NODES

typedef struct {
    uint8_t node_id;
    bool valid;
    bool offline;
    TickType_t last_seen;
} heartbeat_entry_t;

typedef struct {
    uint8_t node_id;
    uint8_t online;
} node_status_update_t;

static void queue_node_status_update(uint8_t node_id, bool online);

static heartbeat_entry_t heartbeat_peers[MESH_HEARTBEAT_MAX_PEERS];

#define MESH_DUPLICATE_CACHE_SIZE 16

typedef struct {
    uint32_t message_id;
    uint8_t source_node;
    bool valid;
} received_message_t;

static received_message_t received_messages[MESH_DUPLICATE_CACHE_SIZE];
static size_t received_message_index;

void mesh_tasks_mark_peer_offline(uint8_t node_id) {
    if (!esp_mesh_is_root() || node_id == 0) {
        return;
    }

    heartbeat_entry_t *entry = NULL;
    heartbeat_entry_t *free_entry = NULL;

    for (size_t i = 0; i < MESH_HEARTBEAT_MAX_PEERS; ++i) {
        if (heartbeat_peers[i].valid && heartbeat_peers[i].node_id == node_id) {
            entry = &heartbeat_peers[i];
            break;
        }

        if (!heartbeat_peers[i].valid && free_entry == NULL) {
            free_entry = &heartbeat_peers[i];
        }
    }

    if (entry == NULL) {
        entry = free_entry;
    }

    if (entry == NULL) {
        ESP_LOGE("MESH_TX", "Kan inte registrera nod %u offline: heartbeat-tabellen är full",
                 (unsigned)node_id);
        return;
    }

    if (!entry->offline) {
        entry->node_id = node_id;
        entry->valid = true;
        entry->offline = true;
        entry->last_seen = xTaskGetTickCount();

        ESP_LOGW("MESH_TX", "Nod %u markerad offline via Wi-Fi-bortkoppling", (unsigned)node_id);
        queue_node_status_update(node_id, false);
    }
}
static bool is_duplicate_message(uint8_t source_node, uint32_t message_id) {
    for (size_t i = 0; i < MESH_DUPLICATE_CACHE_SIZE; ++i) {
        if (received_messages[i].valid && received_messages[i].source_node == source_node &&
            received_messages[i].message_id == message_id) {
            return true;
        }
    }

    received_messages[received_message_index] =
        (received_message_t){.message_id = message_id, .source_node = source_node, .valid = true};

    received_message_index = (received_message_index + 1) % MESH_DUPLICATE_CACHE_SIZE;

    return false;
}

static QueueHandle_t ack_queue;
static QueueHandle_t node_status_queue;

esp_err_t mesh_tasks_init(void) {
    ack_queue = xQueueCreate(4, sizeof(ack_notice_t));
    if (ack_queue == NULL) {
        return ESP_ERR_NO_MEM;
    }

    node_status_queue = xQueueCreate(MESH_COMM_MAX_NODES, sizeof(node_status_update_t));

    return node_status_queue != NULL ? ESP_OK : ESP_ERR_NO_MEM;
}

static void queue_node_status_update(uint8_t node_id, bool online) {
    if (!esp_mesh_is_root() || node_id == 0) {
        return;
    }

    mesh_node_status_t status = {.node_id = node_id, .online = online ? 1 : 0};
    esp_err_t err = mesh_comm_set_node_status(&status);
    if (err != ESP_OK) {
        ESP_LOGE("MESH_TX", "Kunde inte spara status för nod %u: %s",
                 (unsigned)node_id, esp_err_to_name(err));
    }

    node_status_update_t update = {.node_id = node_id, .online = online ? 1 : 0};

    if (node_status_queue == NULL || xQueueSend(node_status_queue, &update, 0) != pdTRUE) {
        ESP_LOGE("MESH_TX", "Kunde inte köa status för nod %u", (unsigned)node_id);
    }
}
/*
 * @brief Skicka ett ACK-meddelande som svar på ett mottaget meddelande.
 *
 * @param to Pekare till mottagarens noder.
 * @param received Pekare till det mottagna meddelandet.
 */
static void send_ack(const mesh_addr_t *to, const mesh_message_t *received) {

    mesh_message_t ack = {.message_id = received->message_id,
                          .source_node = MESH_NODE_ID,
                          .destination_node = received->source_node,
                          .msg_type = MSG_ACK,
                          .priority = PRIORITY_LOW,
                          .timestamp = esp_mesh_get_tsf_time()};

    mesh_data_t ack_data = {
        .data = (uint8_t *)&ack, .size = sizeof(ack), .proto = MESH_PROTO_BIN, .tos = MESH_TOS_P2P};

    esp_err_t err = esp_mesh_send(to, &ack_data, MESH_DATA_P2P, NULL, 0);

    if (err == ESP_OK) {
        ESP_LOGI(TAG_RX, "ACK skickat till nod %u för ID=%lu", received->source_node,
                 (unsigned long)received->message_id);
    } else {
        ESP_LOGE(TAG_RX, "ACK misslyckades: %s", esp_err_to_name(err));
    }
}
/*
 * @brief Kontrollera om ett meddelande kräver ett ACK-svar.
 *
 * @param type Meddelandetyp.
 * @return 1 om ACK krävs, 0 annars.
 */
static int message_requires_ack(message_type_t type) {
    switch (type) {
    case MSG_ALARM_ON:
    case MSG_ALARM_OFF:
    case MSG_NODE_STATUS:
        return 1;

    case MSG_HEARTBEAT:
    case MSG_ACK:

    default:
        return 0;
    }
}
static int wait_for_ack(uint32_t message_id, uint8_t expected_source_node) {
    TickType_t start = xTaskGetTickCount();
    TickType_t timeout = pdMS_TO_TICKS(MESH_ACK_TIMEOUT_MS);
    ack_notice_t notice;

    while (true) {
        TickType_t elapsed = xTaskGetTickCount() - start;
        if (elapsed >= timeout) {
            return 0;
        }

        TickType_t remaining = timeout - elapsed;
        if (xQueueReceive(ack_queue, &notice, remaining) != pdTRUE) {
            return 0;
        }
        if (notice.message_id == message_id &&
            (expected_source_node == 0 || notice.source_node == expected_source_node) &&
            notice.destination_node == MESH_NODE_ID) {
            return 1;
        }

        ESP_LOGW("MESH_TX", "Ignorerar omatchat ACK: ID=%lu från nod %u",
                 (unsigned long)notice.message_id, (unsigned)notice.source_node);
    }
}

static void send_node_status_to_peers(const node_status_update_t *update,
                                      uint32_t *next_message_id) {
    mesh_peer_directory_entry_t peers[MESH_COMM_MAX_NODES];
    size_t peer_count = 0;

    esp_err_t err = mesh_comm_copy_peers(peers, MESH_COMM_MAX_NODES, &peer_count);

    if (err != ESP_OK) {
        ESP_LOGE("MESH_TX", "Kunde inte läsa peer-katalogen för status: %s", esp_err_to_name(err));
        return;
    }

    mesh_node_status_t status = {.node_id = update->node_id, .online = update->online};

    for (size_t i = 0; i < peer_count; ++i) {
        if (peers[i].node_id == MESH_NODE_ID || peers[i].node_id == update->node_id) {
            continue;
        }

        mesh_node_status_t peer_status;
        if (mesh_comm_get_node_status(peers[i].node_id, &peer_status) != ESP_OK ||
            !peer_status.online) {
            continue;
        }

        mesh_addr_t destination = {0};
        memcpy(destination.addr, peers[i].mac, sizeof(destination.addr));

        mesh_message_t message = {.message_id = (*next_message_id)++,
                                  .source_node = MESH_NODE_ID,
                                  .destination_node = peers[i].node_id,
                                  .msg_type = MSG_NODE_STATUS,
                                  .priority = PRIORITY_LOW,
                                  .timestamp = esp_mesh_get_tsf_time(),
                                  .payload_size = sizeof(status)};
        memcpy(message.payload, &status, sizeof(status));

        mesh_data_t data = {.data = (uint8_t *)&message,
                            .size = sizeof(message),
                            .proto = MESH_PROTO_BIN,
                            .tos = MESH_TOS_P2P};

        esp_err_t result = ESP_ERR_TIMEOUT;

        for (int attempt = 1; attempt <= MESH_ACK_MAX_ATTEMPTS; ++attempt) {
            err = esp_mesh_send(&destination, &data, MESH_DATA_FROMDS, NULL, 0);

            if (err != ESP_OK) {
                result = err;
                break;
            }

            if (wait_for_ack(message.message_id, peers[i].node_id)) {
                result = ESP_OK;
                break;
            }
        }

        if (result != ESP_OK) {
            ESP_LOGE("MESH_TX", "Status för nod %u nådde inte peer %u: %s",
                     (unsigned)update->node_id, (unsigned)peers[i].node_id,
                     esp_err_to_name(result));
        }
    }
}

static void send_node_status_snapshot(uint32_t *next_message_id) {
    mesh_peer_directory_entry_t peers[MESH_COMM_MAX_NODES];
    size_t peer_count = 0;

    if (mesh_comm_copy_peers(peers, MESH_COMM_MAX_NODES, &peer_count) != ESP_OK) {
        return;
    }

    mesh_node_status_t statuses[MESH_COMM_MAX_NODES];
    _Static_assert(sizeof(statuses) <= MESH_MESSAGE_MAX_PAYLOAD_SIZE,
                   "Node status snapshot exceeds payload size");

    for (size_t i = 0; i < MESH_COMM_MAX_NODES; ++i) {
        uint8_t node_id = (uint8_t)(i + 1);
        statuses[i] = (mesh_node_status_t){.node_id = node_id, .online = 0};
        if (node_id == MESH_NODE_ID) {
            statuses[i].online = 1;
        } else {
            mesh_node_status_t status;
            if (mesh_comm_get_node_status(node_id, &status) == ESP_OK) {
                statuses[i] = status;
            }
        }
    }

    for (size_t i = 0; i < peer_count; ++i) {
        uint8_t node_id = peers[i].node_id;
        if (node_id == MESH_NODE_ID || node_id == 0 ||
            node_id > MESH_COMM_MAX_NODES || !statuses[node_id - 1].online) {
            continue;
        }

        mesh_addr_t destination = {0};
        memcpy(destination.addr, peers[i].mac, sizeof(destination.addr));

        mesh_message_t message = {.message_id = (*next_message_id)++,
                                  .source_node = MESH_NODE_ID,
                                  .destination_node = node_id,
                                  .msg_type = MSG_NODE_STATUS,
                                  .priority = PRIORITY_LOW,
                                  .timestamp = esp_mesh_get_tsf_time(),
                                  .payload_size = sizeof(statuses)};
        memcpy(message.payload, statuses, sizeof(statuses));

        mesh_data_t data = {.data = (uint8_t *)&message,
                            .size = sizeof(message),
                            .proto = MESH_PROTO_BIN,
                            .tos = MESH_TOS_P2P};

        esp_err_t err = esp_mesh_send(&destination, &data, MESH_DATA_FROMDS, NULL, 0);
        if (err != ESP_OK) {
            ESP_LOGW("MESH_TX", "Statusöversikt till nod %u misslyckades: %s",
                     (unsigned)node_id, esp_err_to_name(err));
        }
    }
}

/*
 * Skicka en kopia av ett meddelande till varje känd peer.
 * Root-noden använder detta för broadcast. destination_node sätts till
 * mottagande nod-ID så att återstående meddelandeflöde förblir P2P.
 */
static esp_err_t send_mesh_broadcast(const mesh_message_t *source_message) {
    mesh_peer_directory_entry_t peers[MESH_COMM_MAX_NODES];
    size_t peer_count = 0;

    esp_err_t err = mesh_comm_copy_peers(peers, MESH_COMM_MAX_NODES, &peer_count);
    if (err != ESP_OK) {
        return err;
    }

    esp_err_t result = ESP_OK;
    size_t sent_count = 0;

    ESP_LOGI("MESH_TX", "Broadcast: antal registrerade noder=%u",
         (unsigned)peer_count);

    for (size_t i = 0; i < peer_count; ++i) {
        if (peers[i].node_id == MESH_NODE_ID) {
            continue;
        }

        mesh_addr_t destination = {0};
        memcpy(destination.addr, peers[i].mac, sizeof(destination.addr));

        mesh_message_t message = *source_message;
        message.destination_node = peers[i].node_id;
        message.timestamp = esp_mesh_get_tsf_time();

        mesh_data_t data = {.data = (uint8_t *)&message,
                            .size = sizeof(message),
                            .proto = MESH_PROTO_BIN,
                            .tos = MESH_TOS_P2P};

        err = esp_mesh_send(&destination, &data, MESH_DATA_FROMDS, NULL, 0);

        ESP_LOGI("MESH_TX", "Broadcast ID=%lu till nod %u: %s",
                (unsigned long)message.message_id,
                (unsigned)peers[i].node_id,
                esp_err_to_name(err));        
        if (err != ESP_OK) {
            if (result == ESP_OK) {
                result = err;
            }
            ESP_LOGE("MESH_TX", "Broadcast misslyckades till nod %u: %s",
                     (unsigned)peers[i].node_id, esp_err_to_name(err));
        } else {
            ++sent_count;
        }
    }

    if (sent_count == 0) {
        ESP_LOGW("MESH_TX", "Broadcast: inga meddelanden skickades");
        return result == ESP_OK ? ESP_ERR_NOT_FOUND : result;
    }

        return result;
    }

/**
 * @brief FreeRTOS-uppgift för sändning av mesh-meddelanden.
 *
 * Funktionen körs som en separat task och skickar med jämna
 * mellanrum meddelanden till mesh-nätverket. I den aktuella
 * implementationen används den främst för heartbeat-meddelanden
 * som innehåller nod-ID och tidsstämpel.
 *
 * @param arg Pekare till eventuella uppstartsparametrar.
 */
void mesh_tx_task(void *arg) {
    (void)arg;

    TickType_t last_heartbeat_attempt = 0;
    TickType_t last_status_snapshot = 0;
    uint32_t next_message_id = 1;
    bool registration_sent = false;
    uint32_t registration_message_id = 0;
    bool registration_id_initialized = false;

    while (true) {
        mesh_comm_tx_request_t request;
        bool received = false;

        esp_err_t queue_err = mesh_comm_receive_tx_request(&request, pdMS_TO_TICKS(50), &received);

        if (queue_err != ESP_OK) {
            ESP_LOGE("MESH_TX", "Kunde inte läsa sändkön: %s", esp_err_to_name(queue_err));
        } else if (received) {
            mesh_message_t msg = {.message_id = next_message_id++,
                                  .source_node = MESH_NODE_ID,
                                  .destination_node = request.destination_node,
                                  .msg_type = request.type,
                                  .app_type = request.app_type,
                                  .flags = request.require_ack ? MESH_MESSAGE_FLAG_ACK_REQUIRED : 0,
                                  .priority = request.priority,
                                  .timestamp = esp_mesh_get_tsf_time(),
                                  .payload_size = request.payload_size};

            memcpy(msg.payload, request.payload, request.payload_size);

            mesh_addr_t destination = {0};
            mesh_addr_t *to = NULL;

            if (request.destination_node != 0 &&
                request.destination_node != MESH_BROADCAST_NODE_ID) {
                if (!mesh_comm_get_peer_mac(request.destination_node, destination.addr)) {
                    ESP_LOGE("MESH_TX", "Okänd nod-ID: %u", (unsigned)request.destination_node);

                    if (request.callback != NULL) {
                        request.callback(msg.message_id, request.destination_node,
                                         ESP_ERR_NOT_FOUND, request.context);
                    }

                    continue;
                }

                to = &destination;
            }

            const int send_flags =
                request.destination_node == 0 || request.destination_node == MESH_BROADCAST_NODE_ID
                    ? MESH_DATA_TODS
                    : MESH_DATA_P2P;

            mesh_data_t data = {.data = (uint8_t *)&msg,
                                .size = sizeof(msg),
                                .proto = MESH_PROTO_BIN,
                                .tos = MESH_TOS_P2P};

            esp_err_t result;

            if (request.destination_node == MESH_BROADCAST_NODE_ID) {
                if (esp_mesh_is_root()) {
                    result = send_mesh_broadcast(&msg);
                } else {
                    result = esp_mesh_send(NULL, &data, MESH_DATA_TODS, NULL, 0);
                }
            } else if (request.require_ack && request.destination_node == 0) {
                ESP_LOGE("MESH_TX", "ACK krävs men root-destinationen (ID=0) "
                                    "kan inte matchas mot ett nod-ID");
                result = ESP_ERR_INVALID_ARG;
            } else if (request.require_ack) {
                result = ESP_ERR_TIMEOUT;

                for (int attempt = 1; attempt <= MESH_ACK_MAX_ATTEMPTS; ++attempt) {
                    esp_err_t send_err = esp_mesh_send(to, &data, send_flags, NULL, 0);

                    if (send_err != ESP_OK) {
                        ESP_LOGE("MESH_TX", "Skickning ID=%lu misslyckades: %s",
                                 (unsigned long)msg.message_id, esp_err_to_name(send_err));
                        result = send_err;
                        break;
                    }

                    if (wait_for_ack(msg.message_id, request.destination_node)) {
                        ESP_LOGI("MESH_TX", "ACK mottaget för ID=%lu efter försök %d",
                                 (unsigned long)msg.message_id, attempt);
                        result = ESP_OK;
                        break;
                    }

                    if (attempt < MESH_ACK_MAX_ATTEMPTS) {
                        ESP_LOGW("MESH_TX", "Ingen ACK för ID=%lu; försöker igen",
                                 (unsigned long)msg.message_id);
                    }
                }

                if (result == ESP_ERR_TIMEOUT) {
                    ESP_LOGE("MESH_TX", "Inget ACK för ID=%lu efter %d försök",
                             (unsigned long)msg.message_id, MESH_ACK_MAX_ATTEMPTS);
                }
            } else {
                result = esp_mesh_send(to, &data, send_flags, NULL, 0);

                if (result != ESP_OK) {
                    ESP_LOGE("MESH_TX", "Skickning ID=%lu misslyckades: %s",
                             (unsigned long)msg.message_id, esp_err_to_name(result));
                }
            }

            if (request.callback != NULL) {
                request.callback(msg.message_id, request.destination_node, result, request.context);
            }
        }

        if (!esp_mesh_is_root() && !registration_sent && esp_mesh_get_layer() > MESH_ROOT_LAYER) {
            if (!registration_id_initialized) {
                registration_message_id = next_message_id++;
                registration_id_initialized = true;
            }

            mesh_message_t registration = {.message_id = registration_message_id,
                                           .source_node = MESH_NODE_ID,
                                           .destination_node = 0,
                                           .msg_type = MSG_NODE_REGISTER,
                                           .priority = PRIORITY_LOW,
                                           .timestamp = esp_mesh_get_tsf_time(),
                                           .payload_size = 0};

            mesh_data_t registration_data = {.data = (uint8_t *)&registration,
                                             .size = sizeof(registration),
                                             .proto = MESH_PROTO_BIN,
                                             .tos = MESH_TOS_P2P};

            for (int attempt = 1; attempt <= MESH_ACK_MAX_ATTEMPTS; ++attempt) {
                registration.timestamp = esp_mesh_get_tsf_time();

                esp_err_t registration_err =
                    esp_mesh_send(NULL, &registration_data, MESH_DATA_P2P, NULL, 0);

                if (registration_err != ESP_OK) {
                    ESP_LOGE("MESH_TX", "Registration send failed: %s",
                             esp_err_to_name(registration_err));
                } else if (wait_for_ack(registration.message_id, 0)) {
                    registration_sent = true;
                    ESP_LOGI("MESH_TX",
                             "Registration ACK received for node %u "
                             "on attempt %d",
                             (unsigned)MESH_NODE_ID, attempt);
                    break;
                } else {
                    ESP_LOGW("MESH_TX", "No registration ACK on attempt %d", attempt);
                }

                if (attempt < MESH_ACK_MAX_ATTEMPTS) {
                    vTaskDelay(pdMS_TO_TICKS(250));
                }
            }

            if (!registration_sent) {
                ESP_LOGE("MESH_TX",
                         "Registration not acknowledged after %d attempts; "
                         "retrying",
                         MESH_ACK_MAX_ATTEMPTS);
                vTaskDelay(pdMS_TO_TICKS(5000));
            }
        }
        if (esp_mesh_is_root()) {
            node_status_update_t status_update;

            if (xQueueReceive(node_status_queue, &status_update, 0) == pdTRUE) {
                send_node_status_to_peers(&status_update, &next_message_id);
            }

            TickType_t now = xTaskGetTickCount();
            if (now - last_status_snapshot >= pdMS_TO_TICKS(MESH_STATUS_SNAPSHOT_INTERVAL_MS)) {
                last_status_snapshot = now;
                send_node_status_snapshot(&next_message_id);
            }
        }

        if (!esp_mesh_is_root() && registration_sent &&
            xTaskGetTickCount() - last_heartbeat_attempt >=
                pdMS_TO_TICKS(MESH_HEARTBEAT_INTERVAL_MS)) {
            last_heartbeat_attempt = xTaskGetTickCount();

            mesh_message_t heartbeat = {.message_id = next_message_id++,
                                        .source_node = MESH_NODE_ID,
                                        .destination_node = 0,
                                        .msg_type = MSG_HEARTBEAT,
                                        .priority = PRIORITY_LOW,
                                        .timestamp = esp_mesh_get_tsf_time(),
                                        .payload_size = 0};

            mesh_data_t heartbeat_data = {.data = (uint8_t *)&heartbeat,
                                          .size = sizeof(heartbeat),
                                          .proto = MESH_PROTO_BIN,
                                          .tos = MESH_TOS_P2P};

            esp_err_t heartbeat_err = esp_mesh_send(NULL, &heartbeat_data, MESH_DATA_TODS, NULL, 0);

            if (heartbeat_err == ESP_OK) {
                ESP_LOGI("MESH_TX", "Heartbeat sent for node %u", (unsigned)MESH_NODE_ID);
            } else {
                ESP_LOGW("MESH_TX", "Heartbeat send failed: %s", esp_err_to_name(heartbeat_err));
            }
        }

        if (esp_mesh_is_root()) {
            TickType_t now = xTaskGetTickCount();

            for (size_t i = 0; i < MESH_HEARTBEAT_MAX_PEERS; ++i) {
                heartbeat_entry_t *entry = &heartbeat_peers[i];

                if (!entry->valid || entry->offline) {
                    continue;
                }

                if (now - entry->last_seen >= pdMS_TO_TICKS(MESH_HEARTBEAT_TIMEOUT_MS)) {
                    entry->offline = true;
                    ESP_LOGW("MESH_TX", "Nod %u markerad offline", (unsigned)entry->node_id);

                    queue_node_status_update(entry->node_id, false);
                }
            }
        }
    }
}

/**
 * @brief FreeRTOS-uppgift för mottagning av mesh-meddelanden.
 *
 * Funktionen väntar på inkommande meddelanden från mesh-nätverket.
 * När ett meddelande tas emot kontrolleras meddelandetyp,
 * avsändarnod och tidsstämpel. Mottagningstiden används för att
 * beräkna latensen mellan sändare och mottagare.
 *
 * @param arg Pekare till eventuella uppstartsparametrar.
 */
void mesh_rx_task(void *arg) {

    ESP_LOGI("MESH_RX", "RX task started");

    mesh_addr_t from;
    mesh_data_t data = {0};

    mesh_message_t msg;

    data.data = (uint8_t *)&msg;
    ESP_LOGI(TAG_RX, "I am root = %d", esp_mesh_is_root());
    int flag = 0;

    uint8_t self_mac[6];
    esp_err_t mac_err = esp_wifi_get_mac(WIFI_IF_STA, self_mac);
    if (mac_err != ESP_OK) {
        ESP_LOGE(TAG_RX, "Kunde inte läsa egen MAC: %s", esp_err_to_name(mac_err));
        vTaskDelete(NULL);
        return;
    }

    esp_err_t self_err = mesh_comm_register_peer(MESH_NODE_ID, self_mac);
    if (self_err != ESP_OK) {
        ESP_LOGE(TAG_RX, "Kunde inte registrera egen nod: %s", esp_err_to_name(self_err));
        vTaskDelete(NULL);
        return;
    }
    while (true) {
        data.size = sizeof(msg);
        //ESP_LOGI(TAG_RX, "Waiting for packet...");

        esp_err_t err = esp_mesh_recv(&from, &data, portMAX_DELAY, &flag, NULL, 0);

        if (err == ESP_OK) {
            if (data.size != sizeof(msg)) {
                ESP_LOGW(TAG_RX, "Fel meddelandelängd: %u", (unsigned)data.size);
                continue;
            }

            int64_t rx_time = esp_mesh_get_tsf_time();
            int64_t latency_us = rx_time - msg.timestamp;
            ESP_LOGI(TAG_RX, "ID=%lu Node=%u Type=%d Priority=%d Latency=%lld us",
                     (unsigned long)msg.message_id, (unsigned)msg.source_node, msg.msg_type,
                     msg.priority, (long long)latency_us);

            if (msg.payload_size > MESH_MESSAGE_MAX_PAYLOAD_SIZE) {
                ESP_LOGW(TAG_RX, "Ogiltig payload-längd: %u", (unsigned)msg.payload_size);
                continue;
            }
            bool duplicate = false;

            bool status_snapshot = msg.msg_type == MSG_NODE_STATUS &&
                msg.payload_size == MESH_COMM_MAX_NODES * sizeof(mesh_node_status_t);
            bool requires_ack = (message_requires_ack(msg.msg_type) && !status_snapshot) ||
                (msg.flags & MESH_MESSAGE_FLAG_ACK_REQUIRED) != 0;

            if (requires_ack || msg.msg_type == MSG_NODE_REGISTER) {
                duplicate = is_duplicate_message(msg.source_node, msg.message_id);

                if (duplicate) {
                    ESP_LOGW(TAG_RX, "Dubblett ignoreras: nod=%u ID=%lu", (unsigned)msg.source_node,
                             (unsigned long)msg.message_id);
                }
            }

            bool message_valid = true;

            if (esp_mesh_is_root() &&
                msg.destination_node == MESH_BROADCAST_NODE_ID &&
                (msg.msg_type == MSG_ALARM_ON || msg.msg_type == MSG_ALARM_OFF) &&
                !duplicate) {
                esp_err_t broadcast_err = send_mesh_broadcast(&msg);
                if (broadcast_err != ESP_OK) {
                    ESP_LOGW(TAG_RX, "Vissa noder kunde inte ta emot broadcast-larmet");
                }
            }

            switch (msg.msg_type) {
            case MSG_NODE_REGISTER:
                ESP_LOGI(TAG_RX, "Registrering: Node=%u MAC=%02X:%02X:%02X:%02X:%02X:%02X",
                         (unsigned)msg.source_node, from.addr[0], from.addr[1], from.addr[2],
                         from.addr[3], from.addr[4], from.addr[5]);

                if (esp_mesh_is_root()) {
                    esp_err_t register_err = mesh_comm_register_peer(msg.source_node, from.addr);

                    if (register_err == ESP_OK) {
                        mesh_peer_directory_entry_t peers[MESH_COMM_MAX_NODES];
                        size_t peer_count = 0;

                        esp_err_t snapshot_err =
                            mesh_comm_copy_peers(peers, MESH_COMM_MAX_NODES, &peer_count);
                        bool directory_send_ok = snapshot_err == ESP_OK;

                        if (snapshot_err != ESP_OK) {
                            ESP_LOGE(TAG_RX, "Kunde inte kopiera peer-katalogen: %s",
                                     esp_err_to_name(snapshot_err));
                        } else {
                            for (size_t i = 0; i < peer_count; ++i) {
                                mesh_message_t directory = {.message_id = 0,
                                                            .source_node = MESH_NODE_ID,
                                                            .destination_node = msg.source_node,
                                                            .msg_type = MSG_PEER_DIRECTORY,
                                                            .priority = PRIORITY_LOW,
                                                            .timestamp = esp_mesh_get_tsf_time(),
                                                            .payload_size = sizeof(peers[i])};

                                memcpy(directory.payload, &peers[i], sizeof(peers[i]));

                                mesh_data_t directory_data = {.data = (uint8_t *)&directory,
                                                              .size = sizeof(directory),
                                                              .proto = MESH_PROTO_BIN,
                                                              .tos = MESH_TOS_P2P};

                                esp_err_t directory_err = esp_mesh_send(&from, &directory_data,
                                                                        MESH_DATA_FROMDS, NULL, 0);

                                if (directory_err != ESP_OK) {
                                    directory_send_ok = false;
                                    ESP_LOGE(TAG_RX, "Katalogpost för nod %u misslyckades: %s",
                                             (unsigned)peers[i].node_id,
                                             esp_err_to_name(directory_err));
                                }
                            }
                        }
                        if (snapshot_err == ESP_OK) {
                            mesh_peer_directory_entry_t new_peer = {.node_id = msg.source_node};
                            memcpy(new_peer.mac, from.addr, sizeof(new_peer.mac));

                            for (size_t target = 0; target < peer_count; ++target) {
                                if (peers[target].node_id == MESH_NODE_ID ||
                                    peers[target].node_id == msg.source_node) {
                                    continue;
                                }

                                mesh_addr_t target_addr = {0};
                                memcpy(target_addr.addr, peers[target].mac,
                                       sizeof(target_addr.addr));

                                mesh_message_t update = {.message_id = 0,
                                                         .source_node = MESH_NODE_ID,
                                                         .destination_node = peers[target].node_id,
                                                         .msg_type = MSG_PEER_DIRECTORY,
                                                         .priority = PRIORITY_LOW,
                                                         .timestamp = esp_mesh_get_tsf_time(),
                                                         .payload_size = sizeof(new_peer)};
                                memcpy(update.payload, &new_peer, sizeof(new_peer));

                                mesh_data_t update_data = {.data = (uint8_t *)&update,
                                                           .size = sizeof(update),
                                                           .proto = MESH_PROTO_BIN,
                                                           .tos = MESH_TOS_P2P};

                                esp_err_t update_err = esp_mesh_send(&target_addr, &update_data,
                                                                     MESH_DATA_FROMDS, NULL, 0);

                                if (update_err != ESP_OK) {
                                    ESP_LOGE(TAG_RX,
                                             "Peer-uppdatering till nod %u misslyckades: %s",
                                             (unsigned)peers[target].node_id,
                                             esp_err_to_name(update_err));
                                }
                            }
                        }
                        if (directory_send_ok) {
                            send_ack(&from, &msg);
                        } else {
                            ESP_LOGE(
                                TAG_RX,
                                "Katalogen skickades inte komplett; registrerings-ACK uteblir");
                        }
                    } else {
                        ESP_LOGE(TAG_RX, "Kunde inte registrera nod %u: %s",
                                 (unsigned)msg.source_node, esp_err_to_name(register_err));
                    }
                }
                break;

            case MSG_PEER_DIRECTORY: {
                if (msg.payload_size != sizeof(mesh_peer_directory_entry_t)) {
                    ESP_LOGW(TAG_RX, "Fel längd på peer directory: %u", (unsigned)msg.payload_size);
                    break;
                }

                mesh_peer_directory_entry_t entry;
                memcpy(&entry, msg.payload, sizeof(entry));

                esp_err_t peer_err = mesh_comm_register_peer(entry.node_id, entry.mac);

                if (peer_err != ESP_OK) {
                    ESP_LOGE(TAG_RX, "Kunde inte registrera peer %u: %s", (unsigned)entry.node_id,
                             esp_err_to_name(peer_err));
                } else {
                    ESP_LOGI(TAG_RX, "Peer registrerad: ID=%u MAC=%02X:%02X:%02X:%02X:%02X:%02X",
                             (unsigned)entry.node_id, entry.mac[0], entry.mac[1], entry.mac[2],
                             entry.mac[3], entry.mac[4], entry.mac[5]);
                }
                break;
            }

            case MSG_NODE_STATUS: {
                if (status_snapshot) {
                    mesh_node_status_t statuses[MESH_COMM_MAX_NODES];
                    memcpy(statuses, msg.payload, sizeof(statuses));

                    for (size_t i = 0; i < MESH_COMM_MAX_NODES; ++i) {
                        if (statuses[i].node_id != i + 1 || statuses[i].online > 1) {
                            message_valid = false;
                            break;
                        }
                    }

                    if (message_valid) {
                        for (size_t i = 0; i < MESH_COMM_MAX_NODES; ++i) {
                            if (mesh_comm_set_node_status(&statuses[i]) != ESP_OK) {
                                message_valid = false;
                                break;
                            }
                        }
                    }
                    break;
                }

                if (msg.payload_size != sizeof(mesh_node_status_t)) {
                    ESP_LOGW(TAG_RX, "Fel längd på node status: %u", (unsigned)msg.payload_size);
                    message_valid = false;
                    break;
                }

                mesh_node_status_t status;
                memcpy(&status, msg.payload, sizeof(status));

                if (status.node_id == 0 || status.online > 1) {
                    ESP_LOGW(TAG_RX, "Ogiltig node status");
                    message_valid = false;
                    break;
                }

                esp_err_t status_err = mesh_comm_set_node_status(&status);
                if (status_err != ESP_OK) {
                    ESP_LOGE(TAG_RX, "Kunde inte spara status för nod %u: %s",
                             (unsigned)status.node_id, esp_err_to_name(status_err));
                    message_valid = false;
                    break;
                }

                ESP_LOGI(TAG_RX, "Status från root: nod %u är %s", (unsigned)status.node_id,
                         status.online ? "online" : "offline");
                break;
            }

            case MSG_APP_DATA:
                if (msg.app_type == MESH_APP_MESSAGE_TYPE_INVALID) {
                    ESP_LOGW(TAG_RX, "Ogiltig applikationstyp i meddelande");
                    message_valid = false;
                }
                break;

            case MSG_HEARTBEAT: {
                if (esp_mesh_is_root()) {
                    if (msg.source_node > 0 &&
                        msg.source_node <= MESH_COMM_MAX_NODES &&
                        msg.source_node != MESH_NODE_ID) {

                        esp_err_t peer_err =
                            mesh_comm_register_peer(msg.source_node, from.addr);

                        if (peer_err != ESP_OK) {
                            ESP_LOGW(TAG_RX, "Kunde inte registrera nod %u via heartbeat: %s",
                                    (unsigned)msg.source_node,
                                    esp_err_to_name(peer_err));
                        }
                    }

                    heartbeat_entry_t *entry = NULL;
                    heartbeat_entry_t *free_entry = NULL;
                    TickType_t now = xTaskGetTickCount();

                    for (size_t i = 0; i < MESH_HEARTBEAT_MAX_PEERS; ++i) {
                        if (heartbeat_peers[i].valid &&
                            heartbeat_peers[i].node_id == msg.source_node) {
                            entry = &heartbeat_peers[i];
                            break;
                        }

                        if (!heartbeat_peers[i].valid && free_entry == NULL) {
                            free_entry = &heartbeat_peers[i];
                        }
                    }

                    if (entry == NULL) {
                        entry = free_entry;
                    }

                    if (entry != NULL) {
                        bool became_online = !entry->valid || entry->offline;

                        if (entry->valid && entry->offline) {
                            ESP_LOGI(TAG_RX, "Nod %u är online igen", (unsigned)msg.source_node);
                        }
                        if (became_online) {
                            queue_node_status_update(msg.source_node, true);
                        } else {
                            mesh_node_status_t status = {.node_id = msg.source_node, .online = 1};
                            mesh_comm_set_node_status(&status);
                        }

                        entry->node_id = msg.source_node;
                        entry->valid = true;
                        entry->offline = false;
                        entry->last_seen = now;
                    }
                }

                ESP_LOGI(TAG_RX, "Heartbeat från nod %u (ID=%lu) latens=%lld us", msg.source_node,
                        (unsigned long)msg.message_id, latency_us);
                
                //ESP_LOGI(TAG_RX, "Heartbeat från nod %u (ID=%lu) latens=%lld us Personcount: %u", msg.source_node,
                  //       (unsigned long)msg.message_id, latency_us, ");
            } break;
            case MSG_ALARM_ON:
                if (!duplicate) {
                    ESP_LOGW(TAG_RX, "LARM från nod %u (ID=%lu)", (unsigned)msg.source_node,
                             (unsigned long)msg.message_id);
                }
                break;

            case MSG_ALARM_OFF:
                if (!duplicate) {
                    ESP_LOGI(TAG_RX, "Larm återställt från nod %u (ID=%lu)",
                             (unsigned)msg.source_node, (unsigned long)msg.message_id);
                }
                break;
            case MSG_ACK:
                ESP_LOGI(TAG_RX, "ACK från nod %u för meddelande %lu", msg.source_node,
                         (unsigned long)msg.message_id);
                ack_notice_t notice = {.message_id = msg.message_id,
                                       .source_node = msg.source_node,
                                       .destination_node = msg.destination_node};

                if (xQueueSend(ack_queue, &notice, 0) != pdTRUE) {
                    ESP_LOGW(TAG_RX, "ACK-kön är full; ID=%lu tappades",
                             (unsigned long)msg.message_id);
                }
                break;

            default:
                ESP_LOGW(TAG_RX, "Okänd meddelandetyp %d", (int)msg.msg_type);
                break;
            }

            if (message_valid && requires_ack) {
                send_ack(&from, &msg);
            }

            if (message_valid && !duplicate && !status_snapshot) {
                if (msg.msg_type == MSG_APP_DATA) {
                    if (!mesh_comm_dispatch_app_received(msg.source_node, msg.app_type, msg.payload,
                                                         msg.payload_size)) {
                        ESP_LOGW(TAG_RX, "Ingen callback för applikationstyp %u",
                                 (unsigned)msg.app_type);
                    }
                } else {
                    mesh_comm_dispatch_received(msg.source_node, msg.msg_type, msg.payload,
                                                msg.payload_size);
                }
            }
        } else {
            ESP_LOGE(TAG_RX, "Mottagning misslyckades: %s", esp_err_to_name(err));
        }
    }
}