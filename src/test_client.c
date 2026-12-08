#include "test_client.h"
#include "evacuation_app.h"
#include "config.h"
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"

static const char *TAG = "TEST_CLIENT";
static struct sockaddr_in server_address;
static bool (*root_is_ready)(void);
static bool started;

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

static void handle_command(const char *line) {
    bool active;
    const char *node_text;

    if (strncmp(line, "ALARM_ON;", sizeof("ALARM_ON;") - 1) == 0) {
        active = true;
        node_text = line + sizeof("ALARM_ON;") - 1;
    } else if (strncmp(line, "ALARM_OFF;", sizeof("ALARM_OFF;") - 1) == 0) {
        active = false;
        node_text = line + sizeof("ALARM_OFF;") - 1;
    } else {
        ESP_LOGW(TAG, "Testkommandot stöds inte i detta steg: %s", line);
        return;
    }

    char *end;
    errno = 0;
    long node_id = strtol(node_text, &end, 10);
    if (*node_text < '0' || *node_text > '9' || *end != '\0' ||
        errno == ERANGE || node_id < 1 || node_id > MESH_COMM_MAX_NODES) {
        ESP_LOGW(TAG, "Ogiltigt nod-ID: %s", node_text);
        return;
    }

    if (node_id != MESH_NODE_ID) {
        ESP_LOGW(TAG, "Distribution till nod %ld är inte implementerad ännu", node_id);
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

    while (true) {
        if (!root_is_ready()) {
            if (fd >= 0) {
                close(fd);
                fd = -1;
                ESP_LOGI(TAG, "Testserver: frånkopplad, root/IP saknas");
            }
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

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
