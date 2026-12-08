#include "test_client.h"
#include "evacuation_app.h"
#include "config.h"
#include "mesh_comm_internal.h"
#include "evacuation.h"
#include "esp_mesh.h"
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"

#define APP_MSG_TEST_ALARM ((mesh_app_message_type_t)0x7F01u)
#define APP_MSG_TEST_STATUS ((mesh_app_message_type_t)0x7F02u)
#define TEST_STATUS_SYNC_MS 500
#define TEST_STATUS_PAYLOAD_SIZE (4 + 2 * MESH_COMM_MAX_NODES)

_Static_assert(MESH_COMM_MAX_NODES <= 32, "Teststatus requires at most 32 nodes");

static const char *TAG = "TEST_CLIENT";
static struct sockaddr_in server_address;
static bool (*root_is_ready)(void);
static bool started;
static uint32_t root_offline_mask;
static uint16_t root_people_counts[EVAC_NUM_NODES];

_Static_assert(TEST_STATUS_PAYLOAD_SIZE <= MESH_COMM_MAX_PAYLOAD_SIZE,
               "Teststatus exceeds payload size");
_Static_assert(EVAC_NUM_NODES - 1 <= MESH_COMM_MAX_NODES,
               "Evacuation node IDs exceed mesh capacity");
static unsigned status_next_node = 1;
static TickType_t last_status_sync;
static bool status_sync_now = true;

static int connect_to_server(void) {
    int fd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (fd < 0) {
        return -1;
    }

    int nonblocking = 1;
    if (ioctl(fd, FIONBIO, &nonblocking) != 0) {
        close(fd);
        return -1;
    }

    if (connect(fd, (const struct sockaddr *)&server_address,
                sizeof(server_address)) == 0) {
        return fd;
    }

    if (errno == EINPROGRESS) {
        fd_set writable;
        FD_ZERO(&writable);
        FD_SET(fd, &writable);
        struct timeval timeout = {.tv_sec = 1, .tv_usec = 0};
        int socket_error = 0;
        socklen_t length = sizeof(socket_error);

        if (select(fd + 1, NULL, &writable, NULL, &timeout) > 0 &&
            getsockopt(fd, SOL_SOCKET, SO_ERROR, &socket_error, &length) == 0 &&
            socket_error == 0) {
            return fd;
        }
    }

    close(fd);
    return -1;
}

static void test_alarm_delivery(uint32_t message_id, uint8_t destination_node,
                                esp_err_t result, void *context) {
    (void)context;

    if (result == ESP_OK) {
        ESP_LOGI(TAG, "ACK för testlarm ID=%lu från nod %u",
                 (unsigned long)message_id, (unsigned)destination_node);
    } else {
        ESP_LOGE(TAG, "Testlarm ID=%lu till nod %u misslyckades: %s",
                 (unsigned long)message_id, (unsigned)destination_node,
                 esp_err_to_name(result));
    }
}

static void test_alarm_receive(uint8_t source_node,
                               mesh_app_message_type_t app_type,
                               const uint8_t *payload, size_t payload_size,
                               void *context) {
    (void)context;

    if (esp_mesh_is_root() || source_node == 0 ||
        source_node > MESH_COMM_MAX_NODES || source_node == MESH_NODE_ID ||
        app_type != APP_MSG_TEST_ALARM || payload == NULL ||
        payload_size != 2 || payload[0] != MESH_NODE_ID || payload[1] > 1) {
        ESP_LOGW(TAG, "Ogiltigt riktat testlarm, ignoreras");
        return;
    }

    esp_err_t err = evacuation_app_set_local_alarm(payload[1] == 1);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "Testlarm från nod %u köat lokalt: %s",
                 (unsigned)source_node, payload[1] ? "ON" : "OFF");
    } else {
        ESP_LOGE(TAG, "Kunde inte köa mottaget testlarm: %s", esp_err_to_name(err));
    }
}

static void test_status_receive(uint8_t source_node,
                                mesh_app_message_type_t app_type,
                                const uint8_t *payload, size_t payload_size,
                                void *context) {
    (void)context;

    if (esp_mesh_is_root() || source_node == 0 ||
        source_node > MESH_COMM_MAX_NODES || source_node == MESH_NODE_ID ||
        app_type != APP_MSG_TEST_STATUS || payload == NULL ||
        (payload_size != 4 && payload_size != TEST_STATUS_PAYLOAD_SIZE)) {
        return;
    }

    uint32_t mask = (uint32_t)payload[0] | ((uint32_t)payload[1] << 8) |
                    ((uint32_t)payload[2] << 16) | ((uint32_t)payload[3] << 24);
    esp_err_t err = evacuation_app_set_test_offline_mask(mask);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Kunde inte köa simulerad nodstatus: %s", esp_err_to_name(err));
        return;
    }

    if (payload_size == TEST_STATUS_PAYLOAD_SIZE) {
        uint16_t counts[EVAC_NUM_NODES] = {0};
        for (unsigned i = 1; i < EVAC_NUM_NODES; ++i) {
            size_t offset = 4 + 2 * (i - 1);
            counts[i] = (uint16_t)payload[offset] | ((uint16_t)payload[offset + 1] << 8);
        }
        err = evacuation_app_set_test_people_counts(counts);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Kunde inte köa simulerat personantal: %s", esp_err_to_name(err));
        }
    }
}

static void sync_test_status(void) {
    TickType_t now = xTaskGetTickCount();
    if (!status_sync_now && now - last_status_sync < pdMS_TO_TICKS(TEST_STATUS_SYNC_MS)) {
        return;
    }
    status_sync_now = false;
    last_status_sync = now;

    uint8_t payload[TEST_STATUS_PAYLOAD_SIZE] = {
        (uint8_t)root_offline_mask,
        (uint8_t)(root_offline_mask >> 8),
        (uint8_t)(root_offline_mask >> 16),
        (uint8_t)(root_offline_mask >> 24)
    };

    for (unsigned i = 1; i < EVAC_NUM_NODES; ++i) {
        size_t offset = 4 + 2 * (i - 1);
        payload[offset] = (uint8_t)root_people_counts[i];
        payload[offset + 1] = (uint8_t)(root_people_counts[i] >> 8);
    }

    for (unsigned i = 0; i < MESH_COMM_MAX_NODES; ++i) {
        uint8_t node_id = (uint8_t)status_next_node;
        status_next_node = status_next_node % MESH_COMM_MAX_NODES + 1;
        mesh_node_status_t status;
        uint8_t mac[6];
        if (node_id == MESH_NODE_ID ||
            !mesh_comm_get_peer_mac(node_id, mac) ||
            mesh_comm_get_node_status(node_id, &status) != ESP_OK || !status.online) {
            continue;
        }
        esp_err_t err = mesh_comm_send_app(node_id, APP_MSG_TEST_STATUS,
                                          PRIORITY_HIGH, payload, sizeof(payload),
                                          false, NULL, NULL);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Kunde inte köa teststatus till nod %u: %s",
                     (unsigned)node_id, esp_err_to_name(err));
        }
        return;
    }
}

esp_err_t test_client_register_mesh_callback(void) {
    esp_err_t err = mesh_comm_register_app_callback(APP_MSG_TEST_ALARM,
                                                    test_alarm_receive, NULL);
    if (err != ESP_OK) {
        return err;
    }
    return mesh_comm_register_app_callback(APP_MSG_TEST_STATUS,
                                           test_status_receive, NULL);
}

static void handle_people_command(const char *text) {
    char *end;
    errno = 0;
    long node_id = strtol(text, &end, 10);
    if (*text < '0' || *text > '9' || *end != ';' || errno == ERANGE ||
        node_id < 1 || node_id > MESH_COMM_MAX_NODES || node_id >= EVAC_NUM_NODES) {
        ESP_LOGW(TAG, "Ogiltigt nod-ID i personkommando: %s", text);
        return;
    }

    const char *count_text = end + 1;
    errno = 0;
    long count = strtol(count_text, &end, 10);
    if (*count_text < '0' || *count_text > '9' || *end != '\0' ||
        errno == ERANGE || count < 0 || count > UINT16_MAX) {
        ESP_LOGW(TAG, "Ogiltigt personantal: %s", count_text);
        return;
    }
    if (!root_is_ready()) {
        ESP_LOGW(TAG, "Testkommando ignoreras: root/IP saknas");
        return;
    }

    uint16_t counts[EVAC_NUM_NODES];
    memcpy(counts, root_people_counts, sizeof(counts));
    counts[node_id] = (uint16_t)count;
    esp_err_t err = evacuation_app_set_test_people_counts(counts);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Kunde inte köa personantal: %s", esp_err_to_name(err));
        return;
    }
    memcpy(root_people_counts, counts, sizeof(counts));
    status_sync_now = true;
    ESP_LOGI(TAG, "Testpersonantal nod %ld: %ld", node_id, count);
}

static void handle_command(const char *line) {
    if (strncmp(line, "PEOPLE_COUNT;", sizeof("PEOPLE_COUNT;") - 1) == 0) {
        handle_people_command(line + sizeof("PEOPLE_COUNT;") - 1);
        return;
    }

    bool active;
    bool status_command = false;
    const char *node_text;

    if (strncmp(line, "ALARM_ON;", sizeof("ALARM_ON;") - 1) == 0) {
        active = true;
        node_text = line + sizeof("ALARM_ON;") - 1;
    } else if (strncmp(line, "ALARM_OFF;", sizeof("ALARM_OFF;") - 1) == 0) {
        active = false;
        node_text = line + sizeof("ALARM_OFF;") - 1;
    } else if (strncmp(line, "NODE_OFFLINE;", sizeof("NODE_OFFLINE;") - 1) == 0) {
        status_command = true;
        active = false;
        node_text = line + sizeof("NODE_OFFLINE;") - 1;
    } else if (strncmp(line, "NODE_ONLINE;", sizeof("NODE_ONLINE;") - 1) == 0) {
        status_command = true;
        active = true;
        node_text = line + sizeof("NODE_ONLINE;") - 1;
    } else {
        ESP_LOGW(TAG, "Testkommandot stöds inte i detta steg: %s", line);
        return;
    }

    char *end;
    errno = 0;
    long node_id = strtol(node_text, &end, 10);
    if (*node_text < '0' || *node_text > '9' || *end != '\0' ||
        errno == ERANGE || node_id < 1 || node_id > MESH_COMM_MAX_NODES ||
        node_id >= EVAC_NUM_NODES) {
        ESP_LOGW(TAG, "Ogiltigt nod-ID: %s", node_text);
        return;
    }

    if (!root_is_ready()) {
        ESP_LOGW(TAG, "Testkommando ignoreras: root/IP saknas");
        return;
    }

    if (status_command) {
        uint32_t bit = UINT32_C(1) << (node_id - 1);
        uint32_t mask = active ? root_offline_mask & ~bit : root_offline_mask | bit;
        esp_err_t err = evacuation_app_set_test_offline_mask(mask);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Kunde inte köa teststatus: %s", esp_err_to_name(err));
            return;
        }
        root_offline_mask = mask;
        status_sync_now = true;
        ESP_LOGI(TAG, "Teststatus nod %ld: %s", node_id,
                 active ? "ONLINE (simulering avslutad)" : "OFFLINE");
        return;
    }

    if (node_id != MESH_NODE_ID) {
        uint8_t payload[] = {(uint8_t)node_id, active ? 1u : 0u};
        esp_err_t err = mesh_comm_send_app((uint8_t)node_id, APP_MSG_TEST_ALARM,
                                          PRIORITY_HIGH, payload, sizeof(payload),
                                          true, test_alarm_delivery, NULL);
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "Testlarm till nod %ld köat: %s",
                     node_id, active ? "ON" : "OFF");
        } else {
            ESP_LOGE(TAG, "Kunde inte köa testlarm till nod %ld: %s",
                     node_id, esp_err_to_name(err));
        }
        return;
    }

    esp_err_t err = evacuation_app_set_local_alarm(active);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "Lokalt testlarm köat: %s", active ? "ON" : "OFF");
    } else {
        ESP_LOGE(TAG, "Kunde inte köa testlarm: %s", esp_err_to_name(err));
    }
}

static void test_client_task(void *arg) {
    (void)arg;

    int fd = -1;
    char buffer[128];
    char line[128];
    size_t used = 0;
    bool overflow = false;
    bool was_root = false;

    while (true) {
        bool is_root = esp_mesh_is_root();
        if (is_root && !was_root) {
            root_offline_mask = 0;
            memset(root_people_counts, 0, sizeof(root_people_counts));
            esp_err_t people_err = evacuation_app_set_test_people_counts(root_people_counts);
            if (people_err != ESP_OK) {
                ESP_LOGW(TAG, "Kunde inte återställa testpersonantal: %s", esp_err_to_name(people_err));
            }
            status_next_node = 1;
            status_sync_now = true;
            esp_err_t err = evacuation_app_set_test_offline_mask(0);
            if (err != ESP_OK) {
                ESP_LOGW(TAG, "Kunde inte återställa teststatus: %s", esp_err_to_name(err));
            }
        }
        was_root = is_root;

        if (!root_is_ready()) {
            if (fd >= 0) {
                close(fd);
                fd = -1;
                ESP_LOGI(TAG, "Testserver: frånkopplad, root/IP saknas");
            }
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        sync_test_status();

        if (fd < 0) {
            fd = connect_to_server();
            if (fd < 0) {
                ESP_LOGW(TAG, "Kunde inte ansluta till testservern");
                vTaskDelay(pdMS_TO_TICKS(2000));
                continue;
            }
            used = 0;
            overflow = false;
            if (!root_is_ready()) {
                close(fd);
                fd = -1;
                continue;
            }
            ESP_LOGI(TAG, "Ansluten till testservern på port %u",
                     (unsigned)ntohs(server_address.sin_port));
        }

        fd_set readable;
        FD_ZERO(&readable);
        FD_SET(fd, &readable);
        struct timeval timeout = {.tv_sec = 0, .tv_usec = 500000};
        int ready = select(fd + 1, &readable, NULL, NULL, &timeout);

        if (!root_is_ready() || ready == 0) {
            continue;
        }

        if (ready > 0) {
            ssize_t received = recv(fd, buffer, sizeof(buffer), 0);
            if (received > 0) {
                for (ssize_t i = 0; i < received; ++i) {
                    char c = buffer[i];
                    if (c == '\n') {
                        if (overflow) {
                            ESP_LOGW(TAG, "För långt testkommando, ignoreras");
                        } else if (used > 0) {
                            if (line[used - 1] == '\r') {
                                --used;
                            }
                            line[used] = '\0';
                            if (used > 0) {
                                ESP_LOGI(TAG, "Mottaget kommando: %s", line);
                                handle_command(line);
                            }
                        }
                        used = 0;
                        overflow = false;
                    } else if (!overflow) {
                        if (used < sizeof(line) - 1) {
                            line[used++] = c;
                        } else {
                            overflow = true;
                        }
                    }
                }
                continue;
            }
            if (received < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
                continue;
            }
        } else if (errno == EINTR) {
            continue;
        }

        close(fd);
        fd = -1;
        ESP_LOGW(TAG, "Anslutning till testservern förlorad");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

esp_err_t test_client_start(const char *server_ip, uint16_t port,
                            bool (*root_ready)(void)) {
    if (server_ip == NULL || port == 0 || root_ready == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (started) {
        return ESP_ERR_INVALID_STATE;
    }

    server_address.sin_family = AF_INET;
    server_address.sin_port = htons(port);
    if (inet_pton(AF_INET, server_ip, &server_address.sin_addr) != 1) {
        return ESP_ERR_INVALID_ARG;
    }

    root_is_ready = root_ready;
    if (xTaskCreate(test_client_task, "test_client", 4096, NULL, 3, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    started = true;
    return ESP_OK;
}
