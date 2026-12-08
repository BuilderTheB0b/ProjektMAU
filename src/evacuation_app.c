
#include "evacuation_app.h"
#include "evacuation.h"
#include "mesh_comm.h"
#include "config.h"

#include "esp_log.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#define BUTTON_PIN GPIO_NUM_14
#define NODE_STATUS_CHECK_MS 1000

static const char *TAG = "DIJKSTRA";

static evac_node_state_t node_states[EVAC_NUM_NODES] = {0};
static bool node_online[EVAC_NUM_NODES] = {false};
static bool node_fire[EVAC_NUM_NODES] = {false};

typedef struct {
    uint8_t node_id;
    bool alarm_active;
} alarm_event_t;

_Static_assert(EVAC_NUM_NODES >= 2 && EVAC_NUM_NODES <= 33,
               "Teststatus requires at most 32 node IDs");

static uint32_t test_offline_mask;
static QueueHandle_t test_status_queue;
static QueueHandle_t test_people_queue;
static QueueHandle_t alarm_queue;
static void (*alarm_callback)(uint8_t node_id, bool active);

void evacuation_app_set_alarm_callback(void (*callback)(uint8_t node_id, bool active))
{
    alarm_callback = callback;
}

static bool test_node_offline(uint8_t node_id)
{
    return (test_offline_mask & (UINT32_C(1) << (node_id - 1))) != 0;
}


static const char *direction_to_string(evac_direction_t direction)
{
    switch (direction) {
        case EVAC_LEFT:
            return "Vanster";

        case EVAC_RIGHT:
            return "Hoger";

        case EVAC_STRAIGHT:
            return "Rakt fram";

        case EVAC_EXIT:
            return "Utgang";

        case EVAC_NO_ROUTE:
            return "Ingen vag";

        default:
            return "Okand";
    }
}



static void calculate_route(void)
{
    if (test_node_offline(MESH_NODE_ID)) {
        ESP_LOGW(TAG,
                 "Nod %d | Ingen väg hittades (simulerad offline) | Riktning: %s",
                 MESH_NODE_ID,
                 direction_to_string(EVAC_NO_ROUTE));
        return;
    }

    evacuation_result_t result =
        evacuation_calculate_route(
            MESH_NODE_ID,
            node_states
        );

    if (result.route_found) {
        ESP_LOGI(TAG,
                 "Nod %d | Nästa nod: %d | Utgång: %d | Kostnad: %.1f | Riktning: %s",
                 MESH_NODE_ID,
                 result.next_node,
                 result.target_exit,
                 result.total_cost,
                 direction_to_string(result.direction));
    } else {
        ESP_LOGW(TAG,
                 "Nod %d | Ingen väg hittades | Riktning: %s",
                 MESH_NODE_ID,
                 direction_to_string(result.direction));
    }
}


static void update_node_state(uint8_t node_id)
{
    node_states[node_id].status = node_fire[node_id] ? EVAC_NODE_FIRE :
        (node_online[node_id] && !test_node_offline(node_id) ?
            EVAC_NODE_NORMAL : EVAC_NODE_OFFLINE);
}

esp_err_t evacuation_app_set_test_offline_mask(uint32_t mask)
{
    const uint32_t valid_mask = UINT32_MAX >> (33 - EVAC_NUM_NODES);
    if ((mask & ~valid_mask) != 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (test_status_queue == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    return xQueueOverwrite(test_status_queue, &mask) == pdTRUE ? ESP_OK : ESP_ERR_TIMEOUT;
}

static void apply_test_offline_mask(uint32_t mask)
{
    uint32_t changed = test_offline_mask ^ mask;
    if (changed == 0) {
        return;
    }
    test_offline_mask = mask;

    for (int i = 1; i < EVAC_NUM_NODES; ++i) {
        if ((changed & (UINT32_C(1) << (i - 1))) == 0) {
            continue;
        }
        update_node_state((uint8_t)i);
        ESP_LOGI(TAG, "Simulerad nodstatus nod %d: %s", i,
                 test_node_offline((uint8_t)i) ? "OFFLINE" :
                 (node_online[i] ? "ONLINE" : "Simulering avslutad, verklig status OFFLINE"));
    }
    calculate_route();
}

esp_err_t evacuation_app_set_test_people_counts(const uint16_t counts[EVAC_NUM_NODES])
{
    if (counts == NULL || counts[0] != 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (test_people_queue == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    return xQueueOverwrite(test_people_queue, counts) == pdTRUE ? ESP_OK : ESP_ERR_TIMEOUT;
}

static void apply_test_people_counts(const uint16_t counts[EVAC_NUM_NODES])
{
    bool changed = false;

    for (int i = 1; i < EVAC_NUM_NODES; ++i) {
        if (node_states[i].people_count == counts[i]) {
            continue;
        }
        node_states[i].people_count = counts[i];
        ESP_LOGI(TAG, "Simulerat personantal nod %d: %u", i, (unsigned)counts[i]);
        changed = true;
    }

    if (changed) calculate_route();
}

static void refresh_node_status(void)
{
    bool changed = false;

    for (int i = 1; i < EVAC_NUM_NODES; ++i) {
        uint8_t node_id = (uint8_t)i;
        if (node_id == MESH_NODE_ID) continue;

        mesh_node_status_t status;
        bool online = mesh_comm_get_node_status(node_id, &status) == ESP_OK &&
                      status.online == 1;

        if (node_online[node_id] != online) {
            node_online[node_id] = online;
            update_node_state(node_id);
            ESP_LOGI(TAG, "Nodstatus nod %u: %s", (unsigned)node_id,
                     online && !test_node_offline(node_id) ? "ONLINE" : "OFFLINE");
            changed = true;
        }
    }

    if (changed) calculate_route();
}

static void update_alarm(uint8_t node_id, bool active)
{
    if (node_id == 0 || node_id >= EVAC_NUM_NODES) {
        return;
    }

    node_fire[node_id] = active;
    update_node_state(node_id);

    ESP_LOGI(TAG, "Brandstatus nod %u: %s",
             (unsigned)node_id,
             active ? "BRAND" : "NORMAL");

    if (alarm_callback != NULL) {
        alarm_callback(node_id, active);
    }

    calculate_route();
}

static void set_local_alarm(bool active)
{
    update_alarm(MESH_NODE_ID, active);

    esp_err_t err = mesh_comm_broadcast(
        active ? MSG_ALARM_ON : MSG_ALARM_OFF,
        PRIORITY_HIGH,
        NULL,
        0,
        NULL,
        NULL
    );

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "Lokalt larm köat");
    } else {
        ESP_LOGE(TAG, "Kunde inte köa larm: %s",
                 esp_err_to_name(err));
    }
}

esp_err_t evacuation_app_set_local_alarm(bool active)
{
    if (alarm_queue == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    alarm_event_t event = {
        .node_id = MESH_NODE_ID,
        .alarm_active = active
    };

    return xQueueSend(alarm_queue, &event, 0) == pdTRUE ? ESP_OK : ESP_ERR_TIMEOUT;
}

static void alarm_receive_callback(
    uint8_t source_node,
    message_type_t type,
    const uint8_t *payload,
    size_t payload_size,
    void *context)
{
    (void)payload;
    (void)payload_size;
    (void)context;

    if (type != MSG_ALARM_ON &&
        type != MSG_ALARM_OFF) {
        return;
    }

    if (source_node == 0 ||
        source_node >= EVAC_NUM_NODES ||
        source_node == MESH_NODE_ID) {
        return;
    }

    alarm_event_t event = {
        .node_id = source_node,
        .alarm_active = type == MSG_ALARM_ON
    };

    if (xQueueSend(alarm_queue, &event, 0) != pdTRUE) {
        ESP_LOGE(TAG, "Larmkön är full");
    }
}

static void evacuation_task(void *arg)
{
    (void)arg;

    bool local_alarm = false;

    int last_raw = gpio_get_level(BUTTON_PIN);
    int stable_level = last_raw;

    TickType_t last_change = xTaskGetTickCount();
    TickType_t last_status_check = last_change;

    for (int i = 0; i < EVAC_NUM_NODES; ++i) {
        node_states[i].status = EVAC_NODE_OFFLINE;
    }
    node_online[MESH_NODE_ID] = true;
    update_node_state(MESH_NODE_ID);

    calculate_route();

    while (true) {
        uint32_t mask;
        if (xQueueReceive(test_status_queue, &mask, 0) == pdTRUE) {
            apply_test_offline_mask(mask);
        }

        alarm_event_t event;

        while (xQueueReceive(alarm_queue, &event, 0) == pdTRUE) {
            if (event.node_id == MESH_NODE_ID) {
                local_alarm = event.alarm_active;
                set_local_alarm(local_alarm);
            } else {
                update_alarm(event.node_id, event.alarm_active);
            }
        }

        uint16_t counts[EVAC_NUM_NODES];
        if (xQueueReceive(test_people_queue, counts, 0) == pdTRUE) {
            apply_test_people_counts(counts);
        }

        int level = gpio_get_level(BUTTON_PIN);
        TickType_t now = xTaskGetTickCount();

        if (now - last_status_check >= pdMS_TO_TICKS(NODE_STATUS_CHECK_MS)) {
            last_status_check = now;
            refresh_node_status();
        }

        if (level != last_raw) {
            last_raw = level;
            last_change = now;
        }

        if (now - last_change >= pdMS_TO_TICKS(50) &&
            level != stable_level) {

            stable_level = level;

            if (stable_level == 0) {
                local_alarm = !local_alarm;

                set_local_alarm(local_alarm);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

esp_err_t evacuation_app_init(void)
{
    if (MESH_NODE_ID < 1 ||
        MESH_NODE_ID >= EVAC_NUM_NODES) {
        return ESP_ERR_INVALID_ARG;
    }

    gpio_config_t button_config = {
        .pin_bit_mask = 1ULL << BUTTON_PIN,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    esp_err_t err = gpio_config(&button_config);

    if (err != ESP_OK) {
        return err;
    }

    alarm_queue = xQueueCreate(16, sizeof(alarm_event_t));

    if (alarm_queue == NULL) {
        return ESP_ERR_NO_MEM;
    }

    test_status_queue = xQueueCreate(1, sizeof(uint32_t));
    if (test_status_queue == NULL) {
        return ESP_ERR_NO_MEM;
    }

    test_people_queue = xQueueCreate(1, sizeof(uint16_t) * EVAC_NUM_NODES);
    if (test_people_queue == NULL) {
        return ESP_ERR_NO_MEM;
    }

    err = mesh_comm_register_callback(
        MSG_ALARM_ON,
        alarm_receive_callback,
        NULL
    );

    if (err != ESP_OK) {
        return err;
    }

    err = mesh_comm_register_callback(
        MSG_ALARM_OFF,
        alarm_receive_callback,
        NULL
    );

    if (err != ESP_OK) {
        return err;
    }

    if (xTaskCreate(evacuation_task,
                    "evacuation",
                    4096,
                    NULL,
                    5,
                    NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    return ESP_OK;
}
