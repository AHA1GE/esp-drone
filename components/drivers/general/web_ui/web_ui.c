/*
 * Drone-hosted HTTP + WebSocket bridge for the M4 control UI.
 *
 * www/index.html in this component is the only client. Flight semantics live
 * in flight_mode.c.
 *
 * All WebSocket traffic (acks, telemetry, responses) is sent inline from the
 * esp_http_server task. The client sends stick frames at 20 Hz and gets a
 * rate-limited state frame back on the same connection; this avoids any
 * cross-task WebSocket send serialization or control-queue dependency.
 */

#include "web_ui.h"

#include <ctype.h>
#include <errno.h>
#include <inttypes.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_err.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "sdkconfig.h"

#include "flight_mode.h"

#if !CONFIG_HTTPD_WS_SUPPORT
#error "web_ui requires CONFIG_HTTPD_WS_SUPPORT=y (ESP HTTP server WebSocket support)"
#endif

#define WEB_UI_HTTP_PORT             80
#define WEB_UI_MAX_SOCKETS           6
#define WEB_UI_TASK_STACK_SIZE       4096
#define WEB_UI_TASK_PRIORITY         3
#define WEB_UI_NETIF_RETRY_MS        200
#define WEB_UI_SEND_TIMEOUT_S        2
#define WEB_UI_WS_MAX_FRAME_LEN      255
#define WEB_UI_MAX_TOKENS            5
#define WEB_UI_STATE_JSON_MAX        640
#define WEB_UI_ACK_JSON_MAX          384
#define WEB_UI_MIN_STATE_INTERVAL_MS 100
#define WEB_UI_MAX_RATE_ENTRIES      6

static const char *TAG = "WEB_UI";

extern const char index_html_start[] asm("_binary_index_html_start");
extern const char index_html_end[] asm("_binary_index_html_end");

static httpd_handle_t s_server;
static bool s_started;

typedef struct {
    int fd;
    TickType_t tick;
} state_rate_t;

static state_rate_t s_state_rate[WEB_UI_MAX_RATE_ENTRIES];

static const char *bool_json(bool value)
{
    return value ? "true" : "false";
}

static float finite_or_zero(float value)
{
    return isfinite(value) ? value : 0.0f;
}

static int format_state_json(char *buf, size_t buf_size)
{
    flight_mode_status_t st;
    flight_mode_get_status(&st);

    int n = snprintf(buf, buf_size,
                     "{\"type\":\"state\",\"mode\":%d,\"armed\":%s,\"auto_land\":%s,"
                     "\"land_reason\":%d,\"text_api_killed\":%s,\"text_api_session_active\":%s,"
                     "\"flying\":%s,\"ready\":%s,\"tof_valid\":%s,\"flow_valid\":%s,"
                     "\"tof_present\":%s,\"flow_present\":%s,"
                     "\"roll\":%.2f,\"pitch\":%.2f,\"yaw\":%.2f,"
                     "\"x\":%.3f,\"y\":%.3f,\"z\":%.3f,"
                     "\"vx\":%.2f,\"vy\":%.2f,\"vz\":%.2f,"
                     "\"tof\":%.3f,\"max_height_m\":%.2f,"
                     "\"heartbeat_age_ms\":%" PRIu32 ",\"heartbeat_ok\":%s}",
                     (int)st.mode, bool_json(st.armed), bool_json(st.auto_land),
                     (int)st.land_reason, bool_json(st.text_api_killed),
                     bool_json(st.text_api_session_active), bool_json(st.flying),
                     bool_json(st.ready), bool_json(st.tof_valid), bool_json(st.flow_valid),
                     bool_json(st.tof_present), bool_json(st.flow_present),
                     (double)finite_or_zero(st.roll_deg),
                     (double)finite_or_zero(st.pitch_deg),
                     (double)finite_or_zero(st.yaw_deg),
                     (double)finite_or_zero(st.x_m),
                     (double)finite_or_zero(st.y_m),
                     (double)finite_or_zero(st.z_m),
                     (double)finite_or_zero(st.vx_mps),
                     (double)finite_or_zero(st.vy_mps),
                     (double)finite_or_zero(st.vz_mps),
                     (double)finite_or_zero(st.tof_m),
                     (double)finite_or_zero(st.max_height_m),
                     (uint32_t)st.heartbeat_age_ms, bool_json(st.heartbeat_ok));
    if (n < 0 || (size_t)n >= buf_size) {
        return -1;
    }
    return n;
}

static void json_escape(char *dst, size_t dst_size, const char *src)
{
    size_t out = 0;
    if (dst_size == 0) {
        return;
    }
    if (src != NULL) {
        for (const unsigned char *p = (const unsigned char *)src; *p != '\0'; p++) {
            char tmp[8];
            size_t n;
            if (*p == '"' || *p == '\\') {
                tmp[0] = '\\';
                tmp[1] = (char)*p;
                n = 2;
            } else if (*p < 0x20 || *p == 0x7f) {
                n = (size_t)snprintf(tmp, sizeof(tmp), "\\u%04x", (unsigned)*p);
            } else if (*p >= 0x80) {
                tmp[0] = '?';
                n = 1;
            } else {
                tmp[0] = (char)*p;
                n = 1;
            }
            if (out + n >= dst_size) {
                break;
            }
            memcpy(dst + out, tmp, n);
            out += n;
        }
    }
    dst[out] = '\0';
}

static esp_err_t ws_send_ack(httpd_req_t *req, const char *cmd, bool ok, const char *reason)
{
    char ack[WEB_UI_ACK_JSON_MAX];
    char esc_cmd[64];
    char esc_reason[192];

    json_escape(esc_cmd, sizeof(esc_cmd), cmd != NULL ? cmd : "");
    json_escape(esc_reason, sizeof(esc_reason), reason != NULL ? reason : "");

    int n = snprintf(ack, sizeof(ack),
                     "{\"type\":\"ack\",\"cmd\":\"%s\",\"ok\":%s,\"reason\":\"%s\"}",
                     esc_cmd, bool_json(ok), esc_reason);
    if (n < 0 || (size_t)n >= sizeof(ack)) {
        return ESP_FAIL;
    }

    httpd_ws_frame_t frame;
    memset(&frame, 0, sizeof(frame));
    frame.type = HTTPD_WS_TYPE_TEXT;
    frame.payload = (uint8_t *)ack;
    frame.len = (size_t)n;
    return httpd_ws_send_frame(req, &frame);
}

static esp_err_t ws_send_state(httpd_req_t *req)
{
    char json[WEB_UI_STATE_JSON_MAX];
    int len = format_state_json(json, sizeof(json));
    if (len <= 0) {
        ESP_LOGW(TAG, "state JSON formatting failed");
        return ESP_FAIL;
    }

    httpd_ws_frame_t frame;
    memset(&frame, 0, sizeof(frame));
    frame.type = HTTPD_WS_TYPE_TEXT;
    frame.payload = (uint8_t *)json;
    frame.len = (size_t)len;
    return httpd_ws_send_frame(req, &frame);
}

static bool state_rate_allow(int fd)
{
    TickType_t now = xTaskGetTickCount();
    const TickType_t min_ticks = pdMS_TO_TICKS(WEB_UI_MIN_STATE_INTERVAL_MS);
    int free_idx = -1;
    int oldest_idx = 0;

    for (int i = 0; i < WEB_UI_MAX_RATE_ENTRIES; i++) {
        if (s_state_rate[i].fd == fd) {
            if ((now - s_state_rate[i].tick) < min_ticks) {
                return false;
            }
            s_state_rate[i].tick = now;
            return true;
        }
        if (s_state_rate[i].fd == 0) {
            if (free_idx < 0) free_idx = i;
        } else if ((now - s_state_rate[oldest_idx].tick) >
                   (now - s_state_rate[i].tick) || s_state_rate[oldest_idx].fd == 0) {
            oldest_idx = i;
        }
    }

    int idx = (free_idx >= 0) ? free_idx : oldest_idx;
    s_state_rate[idx].fd = fd;
    s_state_rate[idx].tick = now;
    return true;
}

static int split_tokens(char *line, char *tokens[], int max_tokens)
{
    int count = 0;
    char *p = line;

    while (*p != '\0') {
        while (*p != '\0' && isspace((unsigned char)*p)) {
            p++;
        }
        if (*p == '\0') {
            break;
        }
        if (count == max_tokens) {
            return max_tokens + 1;
        }
        tokens[count++] = p;
        while (*p != '\0' && !isspace((unsigned char)*p)) {
            p++;
        }
        if (*p != '\0') {
            *p++ = '\0';
        }
    }
    return count;
}

static bool parse_stick(const char *token, float *out)
{
    char *end = NULL;
    errno = 0;
    float value = strtof(token, &end);
    if (end == token || end == NULL || *end != '\0' || errno == ERANGE || !isfinite(value)) {
        return false;
    }
    if (value < -1.0f) {
        value = -1.0f;
    } else if (value > 1.0f) {
        value = 1.0f;
    }
    *out = value;
    return true;
}

static bool parse_mode(const char *token, flight_mode_id_t *out)
{
    if (strcmp(token, "angle") == 0) {
        *out = FLIGHT_MODE_ANGLE;
    } else if (strcmp(token, "height") == 0) {
        *out = FLIGHT_MODE_HEIGHT;
    } else if (strcmp(token, "position") == 0) {
        *out = FLIGHT_MODE_POSITION;
    } else {
        return false;
    }
    return true;
}

/* Sends ack (for non-stick commands) and a state frame on the same request. */
static esp_err_t ack_and_state(httpd_req_t *req, const char *cmd, bool ok, const char *reason)
{
    esp_err_t ret = ws_send_ack(req, cmd, ok, reason);
    if (ret != ESP_OK) {
        return ret;
    }
    return ws_send_state(req);
}

static esp_err_t handle_ws_command(httpd_req_t *req, char *line)
{
    char *tokens[WEB_UI_MAX_TOKENS];
    int ntok = split_tokens(line, tokens, WEB_UI_MAX_TOKENS);

    if (ntok == 0) {
        return ws_send_ack(req, "", false, "bad_command");
    }
    const char *cmd = tokens[0];

    if (strcmp(cmd, "sticks") == 0) {
        flight_sticks_t sticks;
        if (ntok != 5 || !parse_stick(tokens[1], &sticks.thr) ||
            !parse_stick(tokens[2], &sticks.yaw) || !parse_stick(tokens[3], &sticks.pitch) ||
            !parse_stick(tokens[4], &sticks.roll)) {
            return ws_send_ack(req, "sticks", false, "bad_command");
        }
        flight_mode_set_sticks(&sticks);
        if (state_rate_allow(httpd_req_to_sockfd(req))) {
            return ws_send_state(req);
        }
        return ESP_OK;
    }

    if (strcmp(cmd, "mode") == 0) {
        flight_mode_id_t mode;
        if (ntok != 2 || !parse_mode(tokens[1], &mode)) {
            return ws_send_ack(req, "mode", false, "bad_command");
        }
        const char *reason = NULL;
        bool ok = flight_mode_set_mode(mode, &reason);
        ESP_LOGI(TAG, "mode %s -> %s%s%s", tokens[1], ok ? "ok" : "rejected",
                 ok ? "" : ": ", ok ? "" : reason);
        return ack_and_state(req, "mode", ok, reason);
    }

    if (strcmp(cmd, "unlock") == 0) {
        if (ntok != 1) {
            return ws_send_ack(req, "unlock", false, "bad_command");
        }
        const char *reason = NULL;
        bool ok = flight_mode_unlock(&reason);
        ESP_LOGI(TAG, "unlock -> %s%s%s", ok ? "ok" : "rejected",
                 ok ? "" : ": ", ok ? "" : reason);
        return ack_and_state(req, "unlock", ok, reason);
    }

    if (strcmp(cmd, "lock") == 0) {
        if (ntok != 1) {
            return ws_send_ack(req, "lock", false, "bad_command");
        }
        flight_mode_lock();
        ESP_LOGI(TAG, "lock -> ok");
        return ack_and_state(req, "lock", true, "");
    }

    if (strcmp(cmd, "takeover") == 0) {
        if (ntok != 1) {
            return ws_send_ack(req, "takeover", false, "bad_command");
        }
        flight_mode_take_over();
        ESP_LOGI(TAG, "takeover -> ok");
        return ack_and_state(req, "takeover", true, "");
    }

    if (strcmp(cmd, "restart_api") == 0) {
        if (ntok != 1) {
            return ws_send_ack(req, "restart_api", false, "bad_command");
        }
        flight_mode_restart_text_api();
        ESP_LOGI(TAG, "restart_api -> ok");
        return ack_and_state(req, "restart_api", true, "");
    }

    if (strcmp(cmd, "ping") == 0) {
        if (ntok != 1) {
            return ws_send_ack(req, "ping", false, "bad_command");
        }
        return ack_and_state(req, "ping", true, "");
    }

    return ws_send_ack(req, cmd, false, "bad_command");
}

static esp_err_t ws_handler(httpd_req_t *req)
{
    /* A plain HTTP GET on /ws never reaches the frame path: handshake requests
     * are consumed by esp_http_server before the handler runs, so method
     * HTTP_GET here means the client skipped the WebSocket upgrade. */
    if (req->method == HTTP_GET) {
        httpd_resp_set_status(req, "426 Upgrade Required");
        httpd_resp_set_hdr(req, "Upgrade", "websocket");
        return httpd_resp_send(req, "WebSocket upgrade required\n", HTTPD_RESP_USE_STRLEN);
    }

    httpd_ws_frame_t frame;
    memset(&frame, 0, sizeof(frame));
    frame.type = HTTPD_WS_TYPE_TEXT;

    esp_err_t err = httpd_ws_recv_frame(req, &frame, 0);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "WS frame header read failed: %s", esp_err_to_name(err));
        return err;
    }

    if (frame.type != HTTPD_WS_TYPE_TEXT) {
        /* PONG frames are dispatched to the handler even when control frames
         * are not requested; consume their payload so the stream stays aligned. */
        if (frame.type == HTTPD_WS_TYPE_PONG) {
            if (frame.len > WEB_UI_WS_MAX_FRAME_LEN) {
                return ESP_FAIL;
            }
            if (frame.len > 0) {
                char drain[WEB_UI_WS_MAX_FRAME_LEN];
                frame.payload = (uint8_t *)drain;
                err = httpd_ws_recv_frame(req, &frame, frame.len);
                if (err != ESP_OK) {
                    return err;
                }
            }
            return ESP_OK;
        }
        ESP_LOGW(TAG, "unsupported WS frame type %d", (int)frame.type);
        return ESP_FAIL;
    }

    if (!frame.final || frame.len > WEB_UI_WS_MAX_FRAME_LEN) {
        ESP_LOGW(TAG, "unsupported WS text frame (final=%d len=%u)",
                 (int)frame.final, (unsigned)frame.len);
        return ESP_FAIL;
    }

    char buf[WEB_UI_WS_MAX_FRAME_LEN + 1];
    if (frame.len > 0) {
        frame.payload = (uint8_t *)buf;
        err = httpd_ws_recv_frame(req, &frame, frame.len);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "WS frame payload read failed: %s", esp_err_to_name(err));
            return err;
        }
    }
    buf[frame.len] = '\0';

    err = handle_ws_command(req, buf);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "WS handler failed for fd %d: %s", httpd_req_to_sockfd(req),
                 esp_err_to_name(err));
    }
    return err;
}

static esp_err_t index_html_get(httpd_req_t *req)
{
    size_t len = (size_t)(index_html_end - index_html_start);
    if (len > 0 && index_html_start[len - 1] == '\0') {
        len--;
    }

    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    return httpd_resp_send(req, index_html_start, (ssize_t)len);
}

static esp_err_t favicon_get(httpd_req_t *req)
{
    httpd_resp_set_status(req, "204 No Content");
    return httpd_resp_send(req, NULL, 0);
}

static const httpd_uri_t s_uri_index = {
    .uri = "/",
    .method = HTTP_GET,
    .handler = index_html_get,
    .user_ctx = NULL,
};

static const httpd_uri_t s_uri_index_html = {
    .uri = "/index.html",
    .method = HTTP_GET,
    .handler = index_html_get,
    .user_ctx = NULL,
};

static const httpd_uri_t s_uri_favicon = {
    .uri = "/favicon.ico",
    .method = HTTP_GET,
    .handler = favicon_get,
    .user_ctx = NULL,
};

static const httpd_uri_t s_uri_ws = {
    .uri = "/ws",
    .method = HTTP_GET,
    .handler = ws_handler,
    .user_ctx = NULL,
    .is_websocket = true,
    .handle_ws_control_frames = false,
};

static esp_err_t start_http_server(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = WEB_UI_HTTP_PORT;
    config.max_open_sockets = WEB_UI_MAX_SOCKETS;
    config.send_wait_timeout = WEB_UI_SEND_TIMEOUT_S;

    httpd_handle_t server = NULL;
    esp_err_t err = httpd_start(&server, &config);
    if (err != ESP_OK) {
        return err;
    }

    const httpd_uri_t *routes[] = {
        &s_uri_index,
        &s_uri_index_html,
        &s_uri_favicon,
        &s_uri_ws,
    };
    for (size_t i = 0; i < sizeof(routes) / sizeof(routes[0]); i++) {
        err = httpd_register_uri_handler(server, routes[i]);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "failed to register URI %s: %s", routes[i]->uri, esp_err_to_name(err));
            httpd_stop(server);
            return err;
        }
    }

    s_server = server;
    return ESP_OK;
}

static void web_ui_task(void *arg)
{
    (void)arg;

    /* httpd_start() needs lwIP up; esp_netif_get_nr_of_ifs() is a plain counter
     * read, so it is safe to poll before esp_netif_init()/the AP netif exist. */
    while (s_server == NULL) {
        if (esp_netif_get_nr_of_ifs() > 0) {
            esp_err_t err = start_http_server();
            if (err == ESP_OK) {
                ESP_LOGI(TAG, "HTTP/WS server listening on port %d", WEB_UI_HTTP_PORT);
                break;
            }
            ESP_LOGW(TAG, "httpd start failed: %s; retrying", esp_err_to_name(err));
        }
        vTaskDelay(pdMS_TO_TICKS(WEB_UI_NETIF_RETRY_MS));
    }

    vTaskDelete(NULL);
}

void web_ui_start(void)
{
    if (s_started) {
        return;
    }
    s_started = true;

    if (xTaskCreate(web_ui_task, "WEB_UI", WEB_UI_TASK_STACK_SIZE, NULL,
                    WEB_UI_TASK_PRIORITY, NULL) != pdPASS) {
        ESP_LOGE(TAG, "failed to create task");
        s_started = false;
    }
}
