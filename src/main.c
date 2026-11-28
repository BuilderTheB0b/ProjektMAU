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

static const char *TAG = "MESH_TEST";

static uint8_t MESH_ID[6] = {0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC};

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
}
void app_main(void) {
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_AP_STADISCONNECTED,
                                               wifi_ap_station_leave_handler, NULL));

    wifi_init_config_t wifi_cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&wifi_cfg));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_ERROR_CHECK(esp_mesh_init());

    mesh_cfg_t cfg = MESH_INIT_CONFIG_DEFAULT();

    memcpy(cfg.mesh_id.addr, MESH_ID, 6);

    cfg.channel = 6;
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
    
    ESP_ERROR_CHECK(evacuation_app_init());

    xTaskCreate(mesh_rx_task, "mesh_rx", 4096, NULL, 5, NULL);

    ESP_LOGI(TAG, "Creating TX task");

    xTaskCreate(mesh_tx_task, "mesh_tx", 4096, NULL, 5, NULL);

    while (true) {
        ESP_LOGI(TAG, "Layer=%d Root=%d Connected=%d", esp_mesh_get_layer(), esp_mesh_is_root(),
                 esp_mesh_is_root() || esp_mesh_get_layer() > 0);

        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}