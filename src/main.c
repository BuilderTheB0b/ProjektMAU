/**
 * @file main.c
 * @brief Initiering och start av ESP-MESH-nätverket.
 *
 * Programmet initierar NVS, WiFi och ESP-MESH. Därefter
 * konfigureras mesh-nätverket med nätverks-ID, kanal och
 * routerinställningar. Två FreeRTOS-tasker startas:
 * mesh_tx_task() för sändning av meddelanden och
 * mesh_rx_task() för mottagning av meddelanden.
 *
 * Systemet skriver kontinuerligt ut nätverkets status,
 * inklusive lager, root-status och anslutningsstatus.
 */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>
#include "esp_log.h"
#include "esp_mesh.h"
#include "esp_wifi.h"
#include "nvs_flash.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "mesh_tasks.h"
#include "config.h"
#include "mesh_comm.h"
#include "mesh_comm_internal.h"
#include "evacuation_app.h"
#include "test_client.h"
#include "sensor_module.h"
/* Loggserver */
#include <errno.h>
#include <stdio.h>
#include <unistd.h>
#include "freertos/event_groups.h"
#include "freertos/queue.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"


static const char *TAG = "MESH_TEST";

static uint8_t MESH_ID[6] = {0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC};

/* Loggserver */
#define LOG_SERVER_IP "172.20.10.6" // Byt till IP-adressen för datorn som kör Java-loggservern.
#define LOG_SERVER_PORT 6000
#define LOG_QUEUE_LENGTH 24
#define LOG_ROOT_HAS_IP BIT0


// Kan sättas till 0 om man vill att den inte ansluter till testserver och fyller terminalen med failade connections
#define TEST_MODE 1
#define TEST_SERVER_IP "172.20.10.6"
#define TEST_SERVER_PORT 6001

typedef struct {
    char text[160];
} log_line_t;

static QueueHandle_t log_queue;
static EventGroupHandle_t log_ip_events;
static esp_netif_t *log_sta_netif;
static struct sockaddr_in log_server_address;

static void log_mesh_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data) {
    (void)arg;
    (void)base;
    (void)data;

    xEventGroupClearBits(log_ip_events, LOG_ROOT_HAS_IP);
    if (id == MESH_EVENT_PARENT_CONNECTED && esp_mesh_is_root()) {
        esp_err_t err = esp_netif_dhcpc_start(log_sta_netif);
        if (err != ESP_OK && err != ESP_ERR_ESP_NETIF_DHCP_ALREADY_STARTED) {
            ESP_LOGW(TAG, "Loggserver: DHCP kunde inte startas: %s", esp_err_to_name(err));
        }
    } else {
        esp_netif_dhcpc_stop(log_sta_netif);
    }
}

static void log_ip_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data) {
    (void)arg;
    (void)base;

    if (id == IP_EVENT_STA_LOST_IP) {
        xEventGroupClearBits(log_ip_events, LOG_ROOT_HAS_IP);
        return;
    }

    const ip_event_got_ip_t *event = data;
    if (event->esp_netif == log_sta_netif && esp_mesh_is_root()) {
        xEventGroupSetBits(log_ip_events, LOG_ROOT_HAS_IP);
        ESP_LOGI(TAG, "Loggserver: root har IP " IPSTR, IP2STR(&event->ip_info.ip));
    }
}

static bool log_root_ready(void) {
    if (!esp_mesh_is_root() || log_sta_netif == NULL) {
        return false;
    }

    esp_netif_ip_info_t ip_info = {0};

    if (!esp_netif_is_netif_up(log_sta_netif)) {
        return false;
    }

    if (esp_netif_get_ip_info(log_sta_netif, &ip_info) != ESP_OK) {
        return false;
    }

    return ip_info.ip.addr != 0;
}



static int log_connect(const struct sockaddr_in *server) {
    int fd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (fd < 0) {
        return -1;
    }

    int nonblocking = 1;
    if (ioctl(fd, FIONBIO, &nonblocking) == 0) {
        if (connect(fd, (const struct sockaddr *)server, sizeof(*server)) == 0) {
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
    }

    close(fd);
    return -1;
}

static bool log_send_line(int fd, const char *text) {
    size_t remaining = strlen(text);
    while (remaining > 0) {
        ssize_t sent = send(fd, text, remaining, 0);
        if (sent <= 0) {
            return false;
        }
        text += sent;
        remaining -= (size_t)sent;
    }
    return true;
}

static void log_client_task(void *arg) {
    (void)arg;

    ESP_LOGI(TAG, "Loggklient startad mot %s:%d",
         LOG_SERVER_IP, LOG_SERVER_PORT);

    int fd = -1;
    for (;;) {
        log_line_t line;
        bool has_line = xQueueReceive(log_queue, &line, pdMS_TO_TICKS(1000)) == pdTRUE;

        if (!log_root_ready()) {
            if (fd >= 0) {
                close(fd);
                fd = -1;
            }
            continue;
        }
        if (!has_line) {
            continue;
        }

        if (fd < 0) {
            ESP_LOGI(TAG, "Försöker ansluta till loggservern %s:%d",
                    LOG_SERVER_IP, LOG_SERVER_PORT);

            fd = log_connect(&log_server_address);

            if (fd >= 0) {
                ESP_LOGI(TAG, "Ansluten till loggservern");
            }
            
            if (fd < 0) {
                ESP_LOGW(TAG, "Loggserver: kunde inte ansluta till %s:%d",
                         LOG_SERVER_IP, LOG_SERVER_PORT);
                vTaskDelay(pdMS_TO_TICKS(1000));
                continue;
            }
        }

        // Kontrollera root-status igen efter ett eventuellt anslutningsförsök.
        if (!log_root_ready() || !log_send_line(fd, line.text)) {
            close(fd);
            fd = -1;
        }
    }
}

static void log_mesh_message(uint8_t source_node, message_type_t type, size_t payload_size) {
    if (!log_root_ready()) {
        return;
    }

    log_line_t line = {0};
    const char *event;
    switch (type) {
        case MSG_NODE_REGISTER:
            event = "NODE_REGISTER";
            break;
        case MSG_HEARTBEAT:
            event = "HEARTBEAT";
            break;
        case MSG_NODE_STATUS:
            event = "NODE_STATUS";
            break;
        case MSG_ALARM_ON:
            event = "ALARM_ON";
            break;
        case MSG_ALARM_OFF:
            event = "ALARM_OFF";
            break;
        default:
            return;
    }

    snprintf(line.text, sizeof(line.text), "root=%u src=%u event=%s payload_len=%u\n",
             (unsigned)MESH_NODE_ID, (unsigned)source_node, event, (unsigned)payload_size);
    if (xQueueSend(log_queue, &line, 0) != pdTRUE) {
        ESP_LOGW(TAG, "Loggserver: loggkön är full, src=%u event=%s",
                 (unsigned)source_node, event);
    } else if (type == MSG_ALARM_ON || type == MSG_ALARM_OFF) {
        ESP_LOGI(TAG, "Loggserver: brandhändelse köad, src=%u event=%s",
                 (unsigned)source_node, event);
    }
}

static void log_alarm_event(uint8_t node_id, bool active) {
    log_mesh_message(node_id, active ? MSG_ALARM_ON : MSG_ALARM_OFF, 0);
}

/* LOGGSERVER – slut */

static void wifi_ap_station_leave_handler(void *arg, esp_event_base_t event_base, int32_t event_id,
                                          void *event_data) {
    (void)arg;

    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_AP_STADISCONNECTED) {
        wifi_event_ap_stadisconnected_t *event = (wifi_event_ap_stadisconnected_t *)event_data;

        ESP_LOGW(TAG, "AP-station disconnect: MAC=%02X:%02X:%02X:%02X:%02X:%02X", event->mac[0],
                 event->mac[1], event->mac[2], event->mac[3], event->mac[4], event->mac[5]);

        uint8_t node_id = 0;
        if (mesh_comm_get_peer_node(event->mac, &node_id)) {
            mesh_tasks_mark_peer_offline(node_id);
        } else {
            ESP_LOGW(TAG, "Ingen nod-ID-match för bortkopplad MAC");
        }
    }
}

static void test_message_callback(uint8_t source_node, message_type_t type, const uint8_t *payload,
                                  size_t payload_size, void *context) {

    (void)context;
    if (type == MSG_NODE_STATUS && payload_size == sizeof(mesh_node_status_t)) {
        mesh_node_status_t received_status;
        memcpy(&received_status, payload, sizeof(received_status));

        mesh_node_status_t stored_status;
        esp_err_t err = mesh_comm_get_node_status(received_status.node_id, &stored_status);

        if (err == ESP_OK) {
            ESP_LOGI(TAG, "Cache: nod %u är %s", (unsigned)stored_status.node_id,
                     stored_status.online ? "online" : "offline");
        } else if (err == ESP_ERR_NOT_FOUND) {
            ESP_LOGI(TAG, "Ingen sparad status för nod %u ännu", (unsigned)received_status.node_id);
        } else {
            ESP_LOGE(TAG, "Kunde inte läsa nodstatus: %s", esp_err_to_name(err));
        }
    }

    ESP_LOGI(TAG, "APP callback: src=%u type=%d payload_len=%u", (unsigned)source_node, (int)type,
             (unsigned)payload_size);

    /* LOGGSERVER – köa mottagna mesh-händelser på rooten */
    log_mesh_message(source_node, type, payload_size);
    /* LOGGSERVER – slut */
}
void app_main(void) {
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_AP_STADISCONNECTED,
                                               wifi_ap_station_leave_handler, NULL));

    /* LOGGSERVER – nätverksinterface och kö för loggrader */
    ESP_ERROR_CHECK(esp_netif_create_default_wifi_mesh_netifs(&log_sta_netif, NULL));
    log_ip_events = xEventGroupCreate();
    log_queue = xQueueCreate(LOG_QUEUE_LENGTH, sizeof(log_line_t));
    ESP_ERROR_CHECK(log_ip_events != NULL && log_queue != NULL ? ESP_OK : ESP_ERR_NO_MEM);

    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                               log_ip_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_LOST_IP,
                                               log_ip_event_handler, NULL));
    /* LOGGSERVER – slut */

    wifi_init_config_t wifi_cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&wifi_cfg));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_ERROR_CHECK(esp_mesh_init());

    /* LOGGSERVER – starta DHCP när rooten ansluter till routern */
    ESP_ERROR_CHECK(esp_event_handler_register(MESH_EVENT, MESH_EVENT_PARENT_CONNECTED,
                                               log_mesh_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(MESH_EVENT, MESH_EVENT_PARENT_DISCONNECTED,
                                               log_mesh_event_handler, NULL));
    /* LOGGSERVER – slut */

    mesh_cfg_t cfg = MESH_INIT_CONFIG_DEFAULT();

    memcpy(cfg.mesh_id.addr, MESH_ID, 6);

    cfg.channel = 0;
    cfg.mesh_ap.max_connection = 6;

    strcpy((char *)cfg.mesh_ap.password, "12345678");

    strcpy((char *)cfg.router.ssid, "abc");
    cfg.router.ssid_len = strlen("abc");
    strcpy((char *)cfg.router.password, "12345678");

    ESP_ERROR_CHECK(esp_mesh_set_config(&cfg));
    ESP_ERROR_CHECK(esp_mesh_start());
    uint8_t sta_mac[6];
    ESP_ERROR_CHECK(esp_wifi_get_mac(WIFI_IF_STA, sta_mac));

    ESP_LOGI(TAG, "Node ID=%u STA MAC=%02X:%02X:%02X:%02X:%02X:%02X", (unsigned)MESH_NODE_ID,
             sta_mac[0], sta_mac[1], sta_mac[2], sta_mac[3], sta_mac[4], sta_mac[5]);

    ESP_LOGI(TAG, "Creating RX task");

    ESP_ERROR_CHECK(mesh_comm_register_callback(MSG_NODE_REGISTER, test_message_callback, NULL));

    //ESP_ERROR_CHECK(mesh_comm_register_callback(MSG_ALARM_ON, test_message_callback, NULL));

    //ESP_ERROR_CHECK(mesh_comm_register_callback(MSG_ALARM_OFF, test_message_callback, NULL));
    ESP_ERROR_CHECK(mesh_comm_register_callback(MSG_HEARTBEAT, test_message_callback, NULL));
    ESP_ERROR_CHECK(mesh_comm_register_callback(MSG_NODE_STATUS, test_message_callback, NULL));

    ESP_ERROR_CHECK(mesh_tasks_init());
    ESP_ERROR_CHECK(mesh_comm_init());

    evacuation_app_set_alarm_callback(log_alarm_event);
    ESP_ERROR_CHECK(evacuation_app_init());

#if TEST_MODE
    ESP_ERROR_CHECK(test_client_register_mesh_callback());
#endif

    xTaskCreate(mesh_rx_task, "mesh_rx", 4096, NULL, 5, NULL);

    ESP_LOGI(TAG, "Creating TX task");

    xTaskCreate(mesh_tx_task, "mesh_tx", 4096, NULL, 5, NULL);

    //sensorer start

     sensor_module_start();
     getPeople();
    
    /* LOGGSERVER – starta separat sändartask */
    log_server_address.sin_family = AF_INET;
    log_server_address.sin_port = htons(LOG_SERVER_PORT);
    if (inet_pton(AF_INET, LOG_SERVER_IP, &log_server_address.sin_addr) != 1) {
        ESP_LOGE(TAG, "Loggserver: ogiltig IPv4-adress: %s", LOG_SERVER_IP);
    } else if (xTaskCreate(log_client_task, "log_client", 4096, NULL, 3, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Loggserver: kunde inte starta sändartasken");
    }
    /* LOGGSERVER – slut */

    #if TEST_MODE
        ESP_LOGI(TAG, "Startar testklient mot %s:%d",
                TEST_SERVER_IP, TEST_SERVER_PORT);

        ESP_ERROR_CHECK(test_client_start(TEST_SERVER_IP, TEST_SERVER_PORT, log_root_ready));
    #else
        ESP_LOGW(TAG, "Testläge är avstängt");
    #endif

    while (true) {
        ESP_LOGI(TAG, "Layer=%d Root=%d Connected=%d", esp_mesh_get_layer(), esp_mesh_is_root(),
                 esp_mesh_is_root() || esp_mesh_get_layer() > 0);

        /* LOGGSERVER – skicka en statusrad var femte sekund från rooten */
        if (log_root_ready()) {
            log_line_t line = {0};
            snprintf(line.text, sizeof(line.text), "root=%u event=ROOT_STATUS layer=%d\n",
                     (unsigned)MESH_NODE_ID, esp_mesh_get_layer());
            xQueueSend(log_queue, &line, 0);
        }
        /* LOGGSERVER – slut */

        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}