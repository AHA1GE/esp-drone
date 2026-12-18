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
/* Control WebSocket is bound to the first visitor; other visitors get a hint.
 * A quiet owner can be replaced by a reconnecting page after 600 ms (the page
 * sends stick frames every 50 ms); the owner is considered gone after 3 s,
 * which releases the page-owned text-API state. */
static int s_ws_owner_fd = -1;
static volatile TickType_t s_ws_owner_last_frame;
#define WEB_UI_OWNER_STALE_MS 600
#define WEB_UI_OWNER_GONE_MS  3000
#define WEB_UI_KEEPALIVE_IDLE_S 5
#define WEB_UI_KEEPALIVE_INTERVAL_S 2
#define WEB_UI_KEEPALIVE_COUNT 3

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
                     "\"flying\":%s,\"ready\":%s,\"wifi_connected\":%s,"
                     "\"tof_valid\":%s,\"flow_valid\":%s,"
                     "\"tof_present\":%s,\"flow_present\":%s,"
                     "\"roll\":%.2f,\"pitch\":%.2f,\"yaw\":%.2f,"
                     "\"x\":%.3f,\"y\":%.3f,\"z\":%.3f,"
                     "\"vx\":%.2f,\"vy\":%.2f,\"vz\":%.2f,"
                     "\"tof\":%.3f,\"battery_v\":%.2f,\"max_height_m\":%.2f,"
                     "\"heartbeat_age_ms\":%" PRIu32 ",\"heartbeat_ok\":%s}",
                     (int)st.mode, bool_json(st.armed), bool_json(st.auto_land),
                     (int)st.land_reason, bool_json(st.text_api_killed),
                     bool_json(st.text_api_session_active), bool_json(st.flying),
                     bool_json(st.ready), bool_json(st.wifi_connected),
                     bool_json(st.tof_valid), bool_json(st.flow_valid),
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
                     (double)finite_or_zero(st.battery_v),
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
        if (flight_mode_text_api_session_active()) {
            /* Tello SDK owns control while its session is active. */
            if (state_rate_allow(httpd_req_to_sockfd(req))) {
                return ws_send_state(req);
            }
            return ESP_OK;
        }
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
        if (flight_mode_text_api_session_active()) {
            return ack_and_state(req, "mode", false, "text_api_active");
        }
        const char *reason = NULL;
        bool ok = flight_mode_set_mode(mode, &reason);
        ESP_LOGI(TAG, "mode %s -> %s%s%s", tokens[1], ok ? "ok" : "rejected",
                 ok ? "" : ": ", ok ? "" : reason);
        return ack_and_state(req, "mode", ok, reason);
    }

    if (strcmp(cmd, "arm") == 0) {
        if (ntok != 1) {
            return ws_send_ack(req, "arm", false, "bad_command");
        }
        if (flight_mode_text_api_session_active()) {
            return ack_and_state(req, "arm", false, "text_api_active");
        }
        const char *reason = NULL;
        bool ok = flight_mode_arm(&reason);
        ESP_LOGI(TAG, "arm -> %s%s%s", ok ? "ok" : "rejected",
                 ok ? "" : ": ", ok ? "" : reason);
        return ack_and_state(req, "arm", ok, reason);
    }

    if (strcmp(cmd, "disarm") == 0) {
        if (ntok != 1) {
            return ws_send_ack(req, "disarm", false, "bad_command");
        }
        flight_mode_disarm();
        ESP_LOGI(TAG, "disarm -> ok");
        return ack_and_state(req, "disarm", true, "");
    }

    if (strcmp(cmd, "text_api_btn") == 0) {
        if (ntok != 1) {
            return ws_send_ack(req, "text_api_btn", false, "bad_command");
        }
        const char *reason = NULL;
        bool ok = flight_mode_text_api_button(&reason);
        ESP_LOGI(TAG, "text_api_btn -> %s%s%s", ok ? "ok" : "rejected",
                 ok ? "" : ": ", ok ? "" : reason);
        return ack_and_state(req, "text_api_btn", ok, reason);
    }

    if (strcmp(cmd, "ping") == 0) {
        if (ntok != 1) {
            return ws_send_ack(req, "ping", false, "bad_command");
        }
        return ack_and_state(req, "ping", true, "");
    }

    return ws_send_ack(req, cmd, false, "bad_command");
}

static bool ws_fd_is_client(int fd)
{
    return s_server != NULL && fd >= 0 &&
           httpd_ws_get_fd_info(s_server, fd) == HTTPD_WS_CLIENT_WEBSOCKET;
}

/* Keeper-task check (does not touch httpd state from another task). */
static void ws_release_owner_if_gone(void)
{
    int owner = s_ws_owner_fd;
    if (owner < 0) {
        return;
    }
    TickType_t now = xTaskGetTickCount();
    if ((now - s_ws_owner_last_frame) > pdMS_TO_TICKS(WEB_UI_OWNER_GONE_MS)) {
        s_ws_owner_fd = -1;
        ESP_LOGI(TAG, "WS owner fd %d left (idle)", owner);
        flight_mode_web_owner_left();
    }
}

static esp_err_t ws_send_hint(httpd_req_t *req)
{
    static const char hint[] = "{\"type\":\"hint\",\"reason\":\"another_controller\"}";
    httpd_ws_frame_t frame;
    memset(&frame, 0, sizeof(frame));
    frame.type = HTTPD_WS_TYPE_TEXT;
    frame.payload = (uint8_t *)hint;
    frame.len = sizeof(hint) - 1;
    return httpd_ws_send_frame(req, &frame);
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

    /* Only the first WebSocket visitor gets control; others get a hint.
     * A reconnecting owner (dead fd or quiet > 600 ms) is replaced instead
     * of being locked out by its own stale session. This runs in the httpd
     * task, so httpd_ws_get_fd_info() is safe here. */
    int fd = httpd_req_to_sockfd(req);
    TickType_t now_tick = xTaskGetTickCount();
    if (s_ws_owner_fd >= 0 && s_ws_owner_fd != fd) {
        int old = s_ws_owner_fd;
        bool alive = ws_fd_is_client(old);
        bool stale = (now_tick - s_ws_owner_last_frame) > pdMS_TO_TICKS(WEB_UI_OWNER_STALE_MS);
        if (!alive || stale) {
            s_ws_owner_fd = -1;
            ESP_LOGI(TAG, "WS owner fd %d released (%s); handing to fd %d",
                     old, alive ? "stale" : "closed", fd);
            if (!alive) {
                flight_mode_web_owner_left();
            }
        }
    }
    if (s_ws_owner_fd < 0) {
        s_ws_owner_fd = fd;
        s_ws_owner_last_frame = now_tick;
        ESP_LOGI(TAG, "WS control owner is fd %d", fd);
    }
    if (fd != s_ws_owner_fd) {
        ws_send_hint(req);
        ESP_LOGI(TAG, "WS visitor fd %d rejected with hint (owner fd %d)", fd, s_ws_owner_fd);
        return ESP_FAIL;
    }
    s_ws_owner_last_frame = now_tick;
    /* Any frame from the owner page proves the control link is alive. */
    flight_mode_web_heartbeat();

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
    /* Without LRU purge httpd stops accepting new connections once stale
     * (vanished Wi-Fi clients) fill max_open_sockets, even though TCP
     * connects still succeed - the page then just hangs forever. */
    config.lru_purge_enable = true;
    config.keep_alive_enable = true;
    config.keep_alive_idle = WEB_UI_KEEPALIVE_IDLE_S;
    config.keep_alive_interval = WEB_UI_KEEPALIVE_INTERVAL_S;
    config.keep_alive_count = WEB_UI_KEEPALIVE_COUNT;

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

    /* Keep watching the control WebSocket owner so its departure is noticed
     * even when no new frames arrive. */
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(250));
        ws_release_owner_if_gone();
    }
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
