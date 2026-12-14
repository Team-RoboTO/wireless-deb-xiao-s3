#include "web_telemetry.h"
#include "sdkconfig.h"

#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdatomic.h>
#include <unistd.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_http_server.h"

#ifdef CONFIG_IDF_TARGET_ESP32S3
#include "telemetry_esp.h"
#endif

static const char *TAG = "WEB_TELEM";

#define TELEM_PUSH_PERIOD_MS 100

// HTML file "web/index.html"
extern const uint8_t index_html_start[] asm("_binary_index_html_start");
extern const uint8_t index_html_end[]   asm("_binary_index_html_end");

#define MAX_WS_CLIENTS 4
#define WS_FRAME_SIZE 1600
#define WS_COMMAND_SIZE 2048

typedef struct {
    int fd;
    uint32_t *subscribed;
#ifdef CONFIG_IDF_TARGET_ESP32S3
    size_t schema_revision;
    size_t schema_next_id;
#endif
} ws_client_t;

/* Client state and message buffers are used only by the HTTP server task. */
static httpd_handle_t s_httpd;
static ws_client_t s_clients[MAX_WS_CLIENTS];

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

#ifdef CONFIG_IDF_TARGET_ESP32S3
/* Keep these wire values in sync with web/index.html and web/PROTOCOL.md. */
enum {
    WS_METADATA = 1,
    WS_SUBSCRIBE = 2,
    WS_DATA = 3,
    WS_SET = 4,
    WS_ACK = 5,
};

typedef enum {
    WS_WRITE_OK = 0,
    WS_WRITE_ERROR = 2,
    WS_WRITE_UNKNOWN_VARIABLE = 3,
    WS_WRITE_READ_ONLY = 4,
    WS_WRITE_UNSUPPORTED_TYPE = 5,
    WS_WRITE_INVALID_VALUE = 6,
    WS_WRITE_TIMEOUT = 7,
    WS_WRITE_UART_UNAVAILABLE = 8,
} ws_write_status_t;

#define WS_DATA_HEADER_SIZE 5
#define WS_SAMPLE_SIZE 6

_Static_assert(sizeof(float) == sizeof(uint32_t), "Web telemetry requires 32-bit floats");

static uint8_t s_frame[WS_FRAME_SIZE];
static atomic_bool s_push_pending;

static uint16_t ws_read_u16(const uint8_t *bytes) {
    return (uint16_t)bytes[0] | ((uint16_t)bytes[1] << 8);
}

static void ws_write_u16(uint8_t *bytes, uint16_t value) {
    bytes[0] = (uint8_t)value;
    bytes[1] = (uint8_t)(value >> 8);
}

static void ws_write_u32(uint8_t *bytes, uint32_t value) {
    bytes[0] = (uint8_t)value;
    bytes[1] = (uint8_t)(value >> 8);
    bytes[2] = (uint8_t)(value >> 16);
    bytes[3] = (uint8_t)(value >> 24);
}

static void ws_write_float(uint8_t *bytes, float value) {
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    ws_write_u32(bytes, bits);
}

static esp_err_t ws_send_binary(int fd, uint8_t *payload, size_t len) {
    httpd_ws_frame_t frame = {
        .final = true,
        .type = HTTPD_WS_TYPE_BINARY,
        .payload = payload,
        .len = len,
    };
    return httpd_ws_send_frame_async(s_httpd, fd, &frame);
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

    s_frame[0] = WS_METADATA;
    size_t pos = 1;
    size_t id;
    for (id = client->schema_next_id; id < count; id++) {
        telemetry_metadata_rx_t variable;
        if (!telemetry_esp_read_metadata(id, &variable)) {
            continue;
        }

        size_t name_len = strlen(variable.name);
        if (pos + 4 + name_len > sizeof(s_frame)) {
            break;
        }
        ws_write_u16(s_frame + pos, (uint16_t)id);
        s_frame[pos + 2] = variable.type;
        s_frame[pos + 3] = (uint8_t)name_len;
        memcpy(s_frame + pos + 4, variable.name, name_len);
        pos += 4 + name_len;
    }

    if (pos > 1) {
        esp_err_t err = ws_send_binary(client->fd, s_frame, pos);
        if (err != ESP_OK) {
            return err;
        }
    }
    client->schema_next_id = id;
    return ESP_OK;
}

static esp_err_t ws_subscribe(ws_client_t *client, bool append,
                              const uint8_t *ids, size_t len) {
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
    } else if (!append) {
        memset(client->subscribed, 0, words * sizeof(*client->subscribed));
    }

    for (size_t offset = 0; offset < len; offset += 2) {
        uint16_t id = ws_read_u16(ids + offset);
        if (id < count) {
            client->subscribed[id / 32] |= UINT32_C(1) << (id % 32);
        }
    }
    return ESP_OK;
}

static ws_write_status_t ws_write_variable(uint16_t id, float value, float *applied) {
    if (!isfinite(value)) {
        return WS_WRITE_INVALID_VALUE;
    }

    telemetry_write_status_t status;
    esp_err_t err = telemetry_esp_write_float(id, value, &status, applied);
    if (err == ESP_ERR_TIMEOUT) {
        return WS_WRITE_TIMEOUT;
    }
    if (err != ESP_OK) {
        return WS_WRITE_UART_UNAVAILABLE;
    }

    switch (status) {
    case TELEMETRY_WRITE_OK: return WS_WRITE_OK;
    case TELEMETRY_WRITE_UNKNOWN_VARIABLE: return WS_WRITE_UNKNOWN_VARIABLE;
    case TELEMETRY_WRITE_READ_ONLY: return WS_WRITE_READ_ONLY;
    case TELEMETRY_WRITE_UNSUPPORTED_TYPE: return WS_WRITE_UNSUPPORTED_TYPE;
    case TELEMETRY_WRITE_INVALID_VALUE: return WS_WRITE_INVALID_VALUE;
    }
    return WS_WRITE_ERROR;
}

static esp_err_t ws_set_variable(ws_client_t *client, uint16_t id, float value) {
    float applied = 0.0f;
    ws_write_status_t status = ws_write_variable(id, value, &applied);
    uint8_t ack[8] = { WS_ACK };
    ws_write_u16(ack + 1, id);
    ack[3] = (uint8_t)status;
    ws_write_float(ack + 4, applied);
    return ws_send_binary(client->fd, ack, sizeof(ack));
}

static esp_err_t ws_handle_command(ws_client_t *client, const uint8_t *bytes, size_t len) {
    switch (bytes[0]) {
    case WS_SUBSCRIBE:
        if (len >= 2 && len % 2 == 0 && bytes[1] <= 1) {
            return ws_subscribe(client, bytes[1] == 1, bytes + 2, len - 2);
        }
        break;
    case WS_SET:
        if (len == 7) {
            return ws_set_variable(client, ws_read_u16(bytes + 1), telemetry_read_float_le(bytes + 3));
        }
        break;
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
#ifdef CONFIG_IDF_TARGET_ESP32S3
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

    uint8_t *buf = malloc(frame.len);
    if (buf == NULL) {
        return ESP_ERR_NO_MEM;
    }

    frame.payload = buf;
    err = httpd_ws_recv_frame(req, &frame, frame.len);
#ifdef CONFIG_IDF_TARGET_ESP32S3
    if (err == ESP_OK && frame.type == HTTPD_WS_TYPE_BINARY && frame.final) {
        err = ws_handle_command(client, buf, frame.len);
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

#ifdef CONFIG_IDF_TARGET_ESP32S3
static esp_err_t ws_send_samples(const ws_client_t *client, size_t count, uint32_t ts_ms) {
    s_frame[0] = WS_DATA;
    ws_write_u32(s_frame + 1, ts_ms);
    size_t pos = WS_DATA_HEADER_SIZE;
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
        if (pos + WS_SAMPLE_SIZE > sizeof(s_frame)) {
            esp_err_t err = ws_send_binary(client->fd, s_frame, pos);
            if (err != ESP_OK) {
                return err;
            }
            pos = WS_DATA_HEADER_SIZE;
        }
        ws_write_u16(s_frame + pos, (uint16_t)id);
        ws_write_float(s_frame + pos + 2, value);
        pos += WS_SAMPLE_SIZE;
    }

    if (pos > WS_DATA_HEADER_SIZE) {
        return ws_send_binary(client->fd, s_frame, pos);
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
    TickType_t last_wake_time = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(TELEM_PUSH_PERIOD_MS));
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
#ifdef CONFIG_IDF_TARGET_ESP32S3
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
