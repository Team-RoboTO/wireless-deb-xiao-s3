#include "web_telemetry.h"
#include "sdkconfig.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <stdatomic.h>
#include <unistd.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_http_server.h"

#ifdef HAVE_UART_TELEMETRY
#include "telemetry_esp.h"
#include "telemetry_defaults.h"
_Static_assert(TELEMETRY_DASHBOARD_REFRESH_RATE_HZ <= configTICK_RATE_HZ,
               "Dashboard rate exceeds the RTOS tick rate");
#endif

static const char *TAG = "WEB_TELEM";

// HTML file "web/index.html"
extern const uint8_t index_html_start[] asm("_binary_index_html_start");
extern const uint8_t index_html_end[]   asm("_binary_index_html_end");

#define MAX_WS_CLIENTS 4
#define WS_FRAME_SIZE 1600
#define WS_COMMAND_SIZE 2048

typedef struct {
    int fd;
    uint32_t *subscribed;
#ifdef HAVE_UART_TELEMETRY
    size_t schema_revision;
    size_t schema_next_id;
#endif
} ws_client_t;

/* Client state and message buffers are used only by the HTTP server task. */
static httpd_handle_t s_httpd;
static ws_client_t s_clients[MAX_WS_CLIENTS];
static char s_frame[WS_FRAME_SIZE];
static atomic_bool s_push_pending;

static ws_client_t *ws_find_client(int fd) {
    for (size_t i = 0; i < MAX_WS_CLIENTS; i++) {
        if (s_clients[i].fd == fd) {
            return &s_clients[i];
        }
    }
    return NULL;
}

static void ws_remove_client(ws_client_t *client) {
    free(client->subscribed);
    *client = (ws_client_t){.fd = -1};
}

static ws_client_t *ws_register_client(int fd) {
    ws_client_t *client = ws_find_client(-1);
    if (client == NULL) {
        httpd_sess_trigger_close(s_httpd, s_clients[0].fd);
        ws_remove_client(&s_clients[0]);
        memmove(s_clients, s_clients + 1, (MAX_WS_CLIENTS - 1) * sizeof(*s_clients));
        client = &s_clients[MAX_WS_CLIENTS - 1];
    }
    *client = (ws_client_t){.fd = fd};
    return client;
}

#ifdef HAVE_UART_TELEMETRY
static esp_err_t ws_send_text(int fd, const char *text, size_t len) {
    httpd_ws_frame_t frame = {
        .final = true,
        .type = HTTPD_WS_TYPE_TEXT,
        .payload = (uint8_t *)text,
        .len = len,
    };
    return httpd_ws_send_frame_async(s_httpd, fd, &frame);
}

/* The wire protocol uses ASCII names. Escape JSON delimiters and control bytes. */
static void ws_escape_name(const char *name, char *out) {
    for (; *name != '\0'; name++) {
        unsigned char ch = *name;
        if (ch < 32 || ch >= 127) {
            out += sprintf(out, "\\u%04x", (unsigned int)ch);
        } else {
            if (ch == '"' || ch == '\\') {
                *out++ = '\\';
            }
            *out++ = ch;
        }
    }
    *out = '\0';
}

static esp_err_t ws_send_schema(ws_client_t *client, size_t count, size_t announced) {
    if (announced == 0) {
        return ESP_OK;
    }
    if (client->schema_next_id == count) {
        if (client->schema_revision == announced) {
            return ESP_OK;
        }
        client->schema_next_id = 0;
    }
    if (client->schema_next_id == 0) {
        client->schema_revision = announced;
    }

    static char name[6 * TELEMETRY_VARIABLE_NAME_MAX_LENGTH + 1];
    static const char prefix[] = "{\"type\":\"metadata\",\"vars\":[";
    const size_t start = sizeof(prefix) - 1;
    size_t pos = start;
    memcpy(s_frame, prefix, start);

    size_t id;
    for (id = client->schema_next_id; id < count; id++) {
        telemetry_metadata_rx_t variable;
        if (!telemetry_esp_read_metadata(id, &variable)) {
            continue;
        }

        ws_escape_name(variable.name, name);
        size_t remaining = sizeof(s_frame) - pos - sizeof("]}");
        int written = snprintf(s_frame + pos, remaining,
                               "%s{\"idx\":%u,\"name\":\"%s\",\"type\":%u,\"writable\":%s}",
                               pos == start ? "" : ",", (unsigned int)id, name,
                               (unsigned int)variable.type, variable.writable ? "true" : "false");
        if (written < 0 || (size_t)written >= remaining) {
            break;
        }
        pos += written;
    }

    if (pos > start) {
        memcpy(s_frame + pos, "]}", 2);
        esp_err_t err = ws_send_text(client->fd, s_frame, pos + 2);
        if (err != ESP_OK) {
            return err;
        }
    }
    client->schema_next_id = id;
    return ESP_OK;
}
static esp_err_t ws_subscribe(ws_client_t *client, const char *json) {
    const char *list = strstr(json, "\"vars\"");
    if (list == NULL || (list = strchr(list, '[')) == NULL) {
        return ESP_OK;
    }

    size_t count = telemetry_esp_metadata_state(NULL);
    if (count == 0) {
        return ESP_OK;
    }

    size_t words = (count + 31) / 32;
    if (client->subscribed == NULL) {
        client->subscribed = calloc(words, sizeof(*client->subscribed));
        if (client->subscribed == NULL) {
            return ESP_ERR_NO_MEM;
        }
    } else if (strstr(json, "\"append\":true") == NULL) {
        memset(client->subscribed, 0, words * sizeof(*client->subscribed));
    }

    for (const char *p = list + 1; *p != '\0' && *p != ']'; p++) {
        if (isdigit((unsigned char)*p) || *p == '-') {
            char *end;
            long id = strtol(p, &end, 10);
            if (end != p) {
                if (id >= 0 && (size_t)id < count) {
                    client->subscribed[id / 32] |= UINT32_C(1) << (id % 32);
                }
                p = end - 1;
            }
        }
    }
    return ESP_OK;
}

static const char *ws_numeric_field(const char *json, const char *key) {
    const char *field = strstr(json, key);
    if (field == NULL) {
        return NULL;
    }
    field += strlen(key);
    while (isspace((unsigned char)*field)) {
        field++;
    }
    return *field == ':' ? field + 1 : NULL;
}

static bool ws_number_ends_field(const char *start, const char *end) {
    if (start == end) {
        return false;
    }
    while (isspace((unsigned char)*end)) {
        end++;
    }
    return *end == ',' || *end == '}';
}

static esp_err_t ws_write_variable(ws_client_t *client, const char *json) {
    const char *id_field = ws_numeric_field(json, "\"idx\"");
    const char *value_field = ws_numeric_field(json, "\"val\"");
    if (id_field == NULL) {
        return ESP_OK;
    }

    char *end;
    errno = 0;
    long id = strtol(id_field, &end, 10);
    if (errno == ERANGE || id < 0 || id > UINT16_MAX ||
        !ws_number_ends_field(id_field, end)) {
        return ESP_OK;
    }

    const char *error = "Invalid value";
    float applied = 0.0f;
    if (value_field != NULL) {
        float value = strtof(value_field, &end);
        if (isfinite(value) && ws_number_ends_field(value_field, end)) {
            telemetry_write_status_t status;
            esp_err_t err = telemetry_esp_write_float((uint16_t)id, value, &status, &applied);
            if (err == ESP_OK) {
                switch (status) {
                case TELEMETRY_WRITE_OK: error = NULL; break;
                case TELEMETRY_WRITE_UNKNOWN_VARIABLE: error = "Unknown variable"; break;
                case TELEMETRY_WRITE_READ_ONLY: error = "Read-only variable"; break;
                case TELEMETRY_WRITE_UNSUPPORTED_TYPE: error = "Unsupported type"; break;
                case TELEMETRY_WRITE_INVALID_VALUE: break;
                }
            } else {
                error = err == ESP_ERR_TIMEOUT ? "No STM32 acknowledgment" : "Telemetry UART unavailable";
            }
        }
    }

    char ack[128];
    int len;
    if (error == NULL) {
        len = snprintf(ack, sizeof(ack), "{\"type\":\"ack\",\"idx\":%ld,\"val\":%.9g,\"status\":0}",
                       id, applied);
    } else {
        len = snprintf(ack, sizeof(ack), "{\"type\":\"ack\",\"idx\":%ld,\"error\":\"%s\",\"status\":2}",
                       id, error);
    }
    return ws_send_text(client->fd, ack, len);
}

static esp_err_t ws_handle_client_json(ws_client_t *client, const char *json) {
    if (strstr(json, "\"sub\"") != NULL) {
        return ws_subscribe(client, json);
    }

    if (strstr(json, "\"set\"") != NULL) {
        return ws_write_variable(client, json);
    }
    return ESP_OK;
}

#endif

static esp_err_t http_index_handler(httpd_req_t *req) {
    size_t html_len = (size_t)(index_html_end - index_html_start);
    if (html_len > 0 && index_html_start[html_len - 1] == '\0') {
        html_len--;
    }
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    return httpd_resp_send(req, (const char *)index_html_start, html_len);
}

static esp_err_t ws_endpoint_handler(httpd_req_t *req) {
    int fd = httpd_req_to_sockfd(req);
#ifdef HAVE_UART_TELEMETRY
    if (httpd_ws_get_fd_info(s_httpd, fd) != HTTPD_WS_CLIENT_WEBSOCKET) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "WebSocket upgrade required");
    }
#endif
    ws_client_t *client = ws_find_client(fd);
    if (client == NULL) {
        client = ws_register_client(fd);
        ESP_LOGI(TAG, "WebSocket client connected (fd=%d)", fd);
    }
    if (req->method == HTTP_GET) {
        return ESP_OK;
    }

    httpd_ws_frame_t frame = {0};
    esp_err_t err = httpd_ws_recv_frame(req, &frame, 0);
    if (err != ESP_OK || frame.len == 0) {
        return err;
    }
    if (frame.len >= WS_COMMAND_SIZE) {
        return ESP_ERR_INVALID_SIZE;
    }

    char *buf = malloc(frame.len + 1);
    if (buf == NULL) {
        return ESP_ERR_NO_MEM;
    }

    frame.payload = (uint8_t *)buf;
    err = httpd_ws_recv_frame(req, &frame, frame.len);
#ifdef HAVE_UART_TELEMETRY
    if (err == ESP_OK && frame.type == HTTPD_WS_TYPE_TEXT) {
        buf[frame.len] = '\0';
        err = ws_handle_client_json(client, buf);
    }
#endif
    free(buf);
    return err;
}

static void on_ws_client_close(httpd_handle_t hd, int fd) {
    ws_client_t *client = ws_find_client(fd);
    if (client != NULL) {
        ESP_LOGI(TAG, "WebSocket client disconnected (fd=%d)", fd);
        ws_remove_client(client);
    }
    close(fd);
}

#ifdef HAVE_UART_TELEMETRY
static esp_err_t ws_send_samples(const ws_client_t *client, size_t count, uint32_t ts_ms) {
    const size_t start = snprintf(s_frame, sizeof(s_frame), "{\"type\":\"data\",\"t\":%lu,\"v\":[",
                                  (unsigned long)ts_ms);
    size_t pos = start;
    for (size_t id = 0; id < count; id++) {
        bool subscribed = client->subscribed != NULL
            ? (client->subscribed[id / 32] & (UINT32_C(1) << (id % 32))) != 0
            : id < 8;
        if (!subscribed) {
            continue;
        }
        telemetry_metadata_rx_t variable;
        if (!telemetry_esp_read_metadata(id, &variable) || !variable.has_value ||
            !isfinite(variable.value)) {
            continue;
        }
        float value = variable.value;
        char sample[40];
        size_t len = snprintf(sample, sizeof(sample), "[%u,%.9g]", (unsigned int)id, value);
        if (pos + len + sizeof(",]}") > sizeof(s_frame)) {
            memcpy(s_frame + pos, "]}", 2);
            esp_err_t err = ws_send_text(client->fd, s_frame, pos + 2);
            if (err != ESP_OK) {
                return err;
            }
            pos = start;
        }
        if (pos != start) {
            s_frame[pos++] = ',';
        }
        memcpy(s_frame + pos, sample, len);
        pos += len;
    }

    if (pos > start) {
        memcpy(s_frame + pos, "]}", 2);
        return ws_send_text(client->fd, s_frame, pos + 2);
    }
    return ESP_OK;
}

static void ws_push_telemetry(void *arg) {
    size_t announced;
    size_t count = telemetry_esp_metadata_state(&announced);
    uint32_t ts_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
    for (size_t i = 0; i < MAX_WS_CLIENTS; i++) {
        ws_client_t *client = &s_clients[i];
        if (client->fd < 0) {
            continue;
        }

        esp_err_t err = ws_send_schema(client, count, announced);
        if (err == ESP_OK && client->schema_next_id < count) {
            continue;
        }
        if (err == ESP_OK) {
            err = ws_send_samples(client, count, ts_ms);
        }
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "WS send error (fd=%d): %s", client->fd, esp_err_to_name(err));
            httpd_sess_trigger_close(s_httpd, client->fd);
            ws_remove_client(client);
        }
    }
    atomic_store(&s_push_pending, false);
}

static void web_telemetry_tx_task(void *arg) {
    // Round up to avoid refreshing faster than requested.
    const TickType_t period = 1 + (configTICK_RATE_HZ - 1) / TELEMETRY_DASHBOARD_REFRESH_RATE_HZ;
    TickType_t last_wake_time = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&last_wake_time, period);
        if (!atomic_exchange(&s_push_pending, true) &&
            httpd_queue_work(s_httpd, ws_push_telemetry, NULL) != ESP_OK) {
            atomic_store(&s_push_pending, false);
        }
    }
}

#endif

esp_err_t web_telemetry_start(void) {
    for (size_t i = 0; i < MAX_WS_CLIENTS; i++) {
        s_clients[i].fd = -1;
    }

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 80;
    config.ctrl_port = 32769;
    config.max_open_sockets = 7;
    config.lru_purge_enable = true;
    config.close_fn = on_ws_client_close;
    config.task_priority = 1;
    config.core_id = 0;

    esp_err_t err = httpd_start(&s_httpd, &config);
    if (err != ESP_OK) {
        return err;
    }

    const httpd_uri_t index = {
        .uri = "/",
        .method = HTTP_GET,
        .handler = http_index_handler,
    };
    const httpd_uri_t websocket = {
        .uri = "/ws",
        .method = HTTP_GET,
        .handler = ws_endpoint_handler,
        .is_websocket = true,
    };
    err = httpd_register_uri_handler(s_httpd, &index);
    if (err == ESP_OK) {
        err = httpd_register_uri_handler(s_httpd, &websocket);
    }
#ifdef HAVE_UART_TELEMETRY
    if (err == ESP_OK &&
        xTaskCreatePinnedToCore(web_telemetry_tx_task, "web_telem_tx", 4096,
                                NULL, 1, NULL, 0) != pdPASS) {
        err = ESP_ERR_NO_MEM;
    }
#endif
    if (err != ESP_OK) {
        httpd_stop(s_httpd);
        s_httpd = NULL;
        return err;
    }

    ESP_LOGI(TAG, "Web Telemetry started on http://<dap.local>/");
    return ESP_OK;
}
