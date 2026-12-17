/*
 * Drone-hosted HTTP + WebSocket bridge for the M4 control UI.
 *
 * www/index.html in this component is the only client; it owns the user-facing
 * protocol details. Flight semantics live in flight_mode.c.
 *
 * All WebSocket frames are sent from the esp_http_server task: acks are sent
 * inline from the frame handler, while telemetry and close requests are queued
 * through httpd_queue_work(). This keeps frames from different producers from
 * interleaving on one socket and matches the documented async-send pattern.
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
#include <unistd.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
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
#define WEB_UI_MAX_CLIENTS           6
#define WEB_UI_TASK_STACK_SIZE       4096
#define WEB_UI_TASK_PRIORITY         3
#define WEB_UI_TELEMETRY_PERIOD_MS   100
#define WEB_UI_NETIF_RETRY_MS        200
#define WEB_UI_SEND_TIMEOUT_S        2
#define WEB_UI_WS_MAX_FRAME_LEN      255
#define WEB_UI_MAX_TOKENS            5
#define WEB_UI_STATE_JSON_MAX        640
#define WEB_UI_ACK_JSON_MAX          384

static const char *TAG = "WEB_UI";

extern const char index_html_start[] asm("_binary_index_html_start");
extern const char index_html_end[] asm("_binary_index_html_end");

static httpd_handle_t s_server;
static SemaphoreHandle_t s_lock;
static bool s_started;

/* WebSocket clients that have sent at least one frame since connecting. */
static int s_clients[WEB_UI_MAX_CLIENTS];
static size_t s_client_count;

/* Client fds whose telemetry send failed; closed from the telemetry task. */
static int s_pending_close[WEB_UI_MAX_CLIENTS];
static size_t s_pending_close_count;

typedef struct {
    size_t count;
    size_t len;
    int fds[WEB_UI_MAX_CLIENTS];
    char payload[];
} state_msg_t;

static void client_forget(int fd)
{
    if (s_lock == NULL || xSemaphoreTake(s_lock, portMAX_DELAY) != pdTRUE) {
        return;
    }
    for (size_t i = 0; i < s_client_count; i++) {
        if (s_clients[i] == fd) {
            s_clients[i] = s_clients[--s_client_count];
            break;
        }
    }
    for (size_t i = 0; i < s_pending_close_count; i++) {
        if (s_pending_close[i] == fd) {
            s_pending_close[i] = s_pending_close[--s_pending_close_count];
            break;
        }
    }
    xSemaphoreGive(s_lock);
}

static bool client_add(int fd)
{
    bool added = false;
    if (s_lock == NULL || xSemaphoreTake(s_lock, portMAX_DELAY) != pdTRUE) {
        return false;
    }
    bool found = false;
    for (size_t i = 0; i < s_client_count; i++) {
        if (s_clients[i] == fd) {
            found = true;
            break;
        }
    }
    if (!found && s_client_count < WEB_UI_MAX_CLIENTS) {
        s_clients[s_client_count++] = fd;
        added = true;
    }
    for (size_t i = 0; i < s_pending_close_count; i++) {
        if (s_pending_close[i] == fd) {
            s_pending_close[i] = s_pending_close[--s_pending_close_count];
            break;
        }
    }
    xSemaphoreGive(s_lock);
    return added;
}

static void pending_close_add(int fd)
{
    if (s_lock == NULL || xSemaphoreTake(s_lock, portMAX_DELAY) != pdTRUE) {
        return;
    }
    bool found = false;
    for (size_t i = 0; i < s_pending_close_count; i++) {
        if (s_pending_close[i] == fd) {
            found = true;
            break;
        }
    }
    if (!found && s_pending_close_count < WEB_UI_MAX_CLIENTS) {
        s_pending_close[s_pending_close_count++] = fd;
    }
    xSemaphoreGive(s_lock);
}

static void pending_close_flush(void)
{
    int fds[WEB_UI_MAX_CLIENTS];
    size_t count = 0;

    if (s_server == NULL || s_lock == NULL || xSemaphoreTake(s_lock, portMAX_DELAY) != pdTRUE) {
        return;
    }
    count = s_pending_close_count;
    if (count > WEB_UI_MAX_CLIENTS) {
        count = WEB_UI_MAX_CLIENTS;
    }
    if (count > 0) {
        memcpy(fds, s_pending_close, count * sizeof(fds[0]));
    }
    s_pending_close_count = 0;
    xSemaphoreGive(s_lock);

    for (size_t i = 0; i < count; i++) {
        if (httpd_sess_trigger_close(s_server, fds[i]) == ESP_FAIL) {
            pending_close_add(fds[i]);
        }
    }
}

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
                     "\"roll\":%.2f,\"pitch\":%.2f,\"yaw\":%.2f,"
                     "\"x\":%.3f,\"y\":%.3f,\"z\":%.3f,"
                     "\"vx\":%.2f,\"vy\":%.2f,\"vz\":%.2f,"
                     "\"tof\":%.3f,\"max_height_m\":%.2f,"
                     "\"heartbeat_age_ms\":%" PRIu32 ",\"heartbeat_ok\":%s}",
                     (int)st.mode, bool_json(st.armed), bool_json(st.auto_land),
                     (int)st.land_reason, bool_json(st.text_api_killed),
                     bool_json(st.text_api_session_active), bool_json(st.flying),
                     bool_json(st.ready), bool_json(st.tof_valid), bool_json(st.flow_valid),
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

static void state_send_work(void *arg)
{
    state_msg_t *msg = (state_msg_t *)arg;
    httpd_ws_frame_t frame;
    memset(&frame, 0, sizeof(frame));
    frame.type = HTTPD_WS_TYPE_TEXT;
    frame.payload = (uint8_t *)msg->payload;
    frame.len = msg->len;

    for (size_t i = 0; i < msg->count; i++) {
        int fd = msg->fds[i];
        /* The fd may have been closed and reused for an HTTP session between
         * queueing and execution; only send to live WebSocket sessions. */
        if (httpd_ws_get_fd_info(s_server, fd) != HTTPD_WS_CLIENT_WEBSOCKET) {
            client_forget(fd);
            continue;
        }
        if (httpd_ws_send_frame_async(s_server, fd, &frame) != ESP_OK) {
            client_forget(fd);
            pending_close_add(fd);
        }
    }
    free(msg);
}

/* single_fd >= 0 sends one state frame to that fd; -1 broadcasts to all. */
static void queue_state(int single_fd)
{
    int fds[WEB_UI_MAX_CLIENTS];
    size_t count = 0;

    if (s_server == NULL || s_lock == NULL) {
        return;
    }

    if (single_fd >= 0) {
        fds[0] = single_fd;
        count = 1;
    } else {
        if (xSemaphoreTake(s_lock, portMAX_DELAY) != pdTRUE) {
            return;
        }
        count = s_client_count;
        if (count > WEB_UI_MAX_CLIENTS) {
            count = WEB_UI_MAX_CLIENTS;
        }
        if (count > 0) {
            memcpy(fds, s_clients, count * sizeof(fds[0]));
        }
        xSemaphoreGive(s_lock);
        if (count == 0) {
            return;
        }
    }

    char json[WEB_UI_STATE_JSON_MAX];
    int len = format_state_json(json, sizeof(json));
    if (len <= 0) {
        ESP_LOGW(TAG, "state JSON formatting failed");
        return;
    }

    state_msg_t *msg = malloc(sizeof(*msg) + (size_t)len + 1);
    if (msg == NULL) {
        return;
    }
    msg->count = count;
    msg->len = (size_t)len;
    memcpy(msg->fds, fds, count * sizeof(fds[0]));
    memcpy(msg->payload, json, (size_t)len + 1);

    if (httpd_queue_work(s_server, state_send_work, msg) != ESP_OK) {
        free(msg);
    }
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

static esp_err_t handle_ws_command(httpd_req_t *req, char *line, bool *state_queued)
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
        return ESP_OK;
    }

    if (strcmp(cmd, "mode") == 0) {
        flight_mode_id_t mode;
        if (ntok != 2 || !parse_mode(tokens[1], &mode)) {
            return ws_send_ack(req, "mode", false, "bad_command");
        }
        const char *reason = NULL;
        bool ok = flight_mode_set_mode(mode, &reason);
        esp_err_t ret = ws_send_ack(req, "mode", ok, reason);
        if (ret == ESP_OK && ok) {
            queue_state(-1);
            *state_queued = true;
        }
        return ret;
    }

    if (strcmp(cmd, "unlock") == 0) {
        if (ntok != 1) {
            return ws_send_ack(req, "unlock", false, "bad_command");
        }
        const char *reason = NULL;
        bool ok = flight_mode_unlock(&reason);
        esp_err_t ret = ws_send_ack(req, "unlock", ok, reason);
        if (ret == ESP_OK && ok) {
            queue_state(-1);
            *state_queued = true;
        }
        return ret;
    }

    if (strcmp(cmd, "lock") == 0) {
        if (ntok != 1) {
            return ws_send_ack(req, "lock", false, "bad_command");
        }
        flight_mode_lock();
        esp_err_t ret = ws_send_ack(req, "lock", true, "");
        if (ret == ESP_OK) {
            queue_state(-1);
            *state_queued = true;
        }
        return ret;
    }

    if (strcmp(cmd, "takeover") == 0) {
        if (ntok != 1) {
            return ws_send_ack(req, "takeover", false, "bad_command");
        }
        flight_mode_take_over();
        esp_err_t ret = ws_send_ack(req, "takeover", true, "");
        if (ret == ESP_OK) {
            queue_state(-1);
            *state_queued = true;
        }
        return ret;
    }

    if (strcmp(cmd, "restart_api") == 0) {
        if (ntok != 1) {
            return ws_send_ack(req, "restart_api", false, "bad_command");
        }
        flight_mode_restart_text_api();
        esp_err_t ret = ws_send_ack(req, "restart_api", true, "");
        if (ret == ESP_OK) {
            queue_state(-1);
            *state_queued = true;
        }
        return ret;
    }

    if (strcmp(cmd, "ping") == 0) {
        if (ntok != 1) {
            return ws_send_ack(req, "ping", false, "bad_command");
        }
        return ws_send_ack(req, "ping", true, "");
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

    int fd = httpd_req_to_sockfd(req);
    bool is_new = client_add(fd);

    bool state_queued = false;
    esp_err_t ret = handle_ws_command(req, buf, &state_queued);
    if (is_new && !state_queued && ret == ESP_OK) {
        queue_state(fd);
    }
    return ret;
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

static void ws_close_session(httpd_handle_t hd, int sockfd)
{
    (void)hd;
    client_forget(sockfd);
    /* A custom close_fn replaces esp_http_server's default close(). */
    close(sockfd);
}

static esp_err_t start_http_server(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = WEB_UI_HTTP_PORT;
    config.max_open_sockets = WEB_UI_MAX_SOCKETS;
    config.send_wait_timeout = WEB_UI_SEND_TIMEOUT_S;
    config.close_fn = ws_close_session;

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
     * read, so it is safe to poll before esp_netif_init()/the AP netif exist.
     * esp_netif_get_handle_from_ifkey() would IPC to lwIP and must not be used
     * before the stack is initialized. */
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

    for (;;) {
        pending_close_flush();
        queue_state(-1);
        vTaskDelay(pdMS_TO_TICKS(WEB_UI_TELEMETRY_PERIOD_MS));
    }
}

void web_ui_start(void)
{
    if (s_started) {
        return;
    }
    s_started = true;

    s_lock = xSemaphoreCreateMutex();
    if (s_lock == NULL) {
        ESP_LOGE(TAG, "failed to create client mutex");
        s_started = false;
        return;
    }

    if (xTaskCreate(web_ui_task, "WEB_UI", WEB_UI_TASK_STACK_SIZE, NULL,
                    WEB_UI_TASK_PRIORITY, NULL) != pdPASS) {
        ESP_LOGE(TAG, "failed to create task");
        vSemaphoreDelete(s_lock);
        s_lock = NULL;
        s_started = false;
    }
}
