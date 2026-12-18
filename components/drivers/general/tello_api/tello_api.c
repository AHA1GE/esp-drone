/*
 * Tello text-SDK UDP server.
 *
 * Control: UDP 8889 (commands in, single-line replies to the sender).
 * State:   UDP 8890 (10 Hz state packet, sent from local port 8890).
 *
 * Flight semantics live in flight_mode.c. This layer only parses the Tello
 * command subset, drives the flight_mode Tello API and reports completion in
 * Tello semantics ("ok" when a command finishes, "error ..." otherwise).
 */

#include "tello_api.h"

#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "lwip/sockets.h"
#include "sdkconfig.h"

#include "flight_mode.h"
#include "pm_esplane.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

#define TELLO_CONTROL_PORT 8889
#define TELLO_STATE_PORT 8890
#define TELLO_BROADCAST_ADDR "192.168.10.255"

#define TELLO_TASK_PERIOD_MS 20
#define TELLO_TASK_STACK_SIZE 4096
#define TELLO_TASK_PRIORITY 3
#define TELLO_STATE_INTERVAL_MS 100
#define TELLO_CMD_TIMEOUT_MS 15000

#define TELLO_TAKEOFF_HEIGHT_M 1.0f
#define TELLO_DEFAULT_SPEED_MPS 1.0f
#define TELLO_CMD_TIMEOUT_TAKEOFF_MS 12000
#define TELLO_CMD_TIMEOUT_LAND_MS 20000
#define TELLO_CMD_TIMEOUT_YAW_MS 12000
#define TELLO_POS_TOL_M 0.08f
#define TELLO_YAW_TOL_DEG 6.0f
#define TELLO_SETTLE_TICKS 2

#define TELLO_MAX_CLIENTS 4
#define TELLO_MAX_TOKENS 6

static const char *TAG = "TELLO_API";

static bool s_started;
static int s_ctrl_sock = -1;
static int s_state_sock = -1;

static uint32_t s_client_ips[TELLO_MAX_CLIENTS];
static int s_client_count;
static int s_client_next;

typedef enum {
    TC_NONE = 0,
    TC_TAKEOFF,
    TC_LAND,
    TC_MOVE,
} tello_cmd_t;

static bool s_sdk_mode;
static uint32_t s_last_cmd_ms;
static tello_cmd_t s_active_cmd;
static struct sockaddr_in s_active_reply;
static uint32_t s_active_start_ms;
static uint32_t s_active_timeout_ms;
static int s_active_settle;
static float s_tello_speed_mps = TELLO_DEFAULT_SPEED_MPS;
static uint32_t s_motor_time_ms;

static uint32_t now_ms(void)
{
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

static float wrap_deg(float a)
{
    float r = fmodf(a + 180.0f, 360.0f);
    if (r < 0.0f) {
        r += 360.0f;
    }
    return r - 180.0f;
}

static void remember_client(uint32_t ip)
{
    if (ip == 0) {
        return;
    }
    for (int i = 0; i < s_client_count; i++) {
        if (s_client_ips[i] == ip) {
            return;
        }
    }
    if (s_client_count < TELLO_MAX_CLIENTS) {
        s_client_ips[s_client_count++] = ip;
    } else {
        s_client_ips[s_client_next % TELLO_MAX_CLIENTS] = ip;
        s_client_next++;
    }
}

static void send_reply(const struct sockaddr_in *to, const char *text)
{
    if (s_ctrl_sock < 0 || to == NULL || text == NULL) {
        return;
    }
    sendto(s_ctrl_sock, text, strlen(text), 0, (const struct sockaddr *)to, sizeof(*to));
}

static int battery_percent(void)
{
    static const float volts[] = {
        3.00f, 3.78f, 3.83f, 3.87f, 3.89f,
        3.92f, 3.96f, 4.00f, 4.04f, 4.10f, 4.20f
    };
    float v = pmGetBatteryVoltage();
    if (!isfinite(v) || v <= volts[0]) {
        return 0;
    }
    if (v >= volts[10]) {
        return 100;
    }
    for (int i = 1; i < 11; i++) {
        if (v < volts[i]) {
            float t = (v - volts[i - 1]) / (volts[i] - volts[i - 1]);
            float pct = (float)(i - 1) * 10.0f + t * 10.0f;
            return (int)lroundf(pct);
        }
    }
    return 100;
}

static int tello_pitch_deg(const flight_mode_status_t *st)
{
    /* stabilizer state uses the legacy CF2 body frame (pitch inverted). */
    return (int)lroundf(-st->pitch_deg);
}

static int build_state(char *buf, size_t size)
{
    flight_mode_status_t st;
    flight_mode_get_status(&st);

    int x_cm = (int)lroundf(st.tello_x_m * 100.0f);
    int y_cm = (int)lroundf(st.tello_y_m * 100.0f);
    int z_cm = (int)lroundf(st.tello_z_m * 100.0f);
    int pitch = tello_pitch_deg(&st);
    int roll = (int)lroundf(st.roll_deg);
    int yaw = (int)lroundf(st.yaw_deg);
    int vgx = (int)lroundf(st.vx_mps * 100.0f);
    int vgy = (int)lroundf(st.vy_mps * 100.0f);
    int vgz = (int)lroundf(st.vz_mps * 100.0f);
    int tof_cm = st.tof_valid ? (int)lroundf(st.tof_m * 100.0f) : 0;
    float h_m = st.tello_z_m > 0.0f ? st.tello_z_m : 0.0f;
    int h_cm = (int)lroundf(h_m * 100.0f);
    int bat = battery_percent();
    uint32_t motor_s = s_motor_time_ms / 1000u;
    float agx = st.ax_g * 1000.0f;
    float agy = st.ay_g * 1000.0f;
    float agz = st.az_g * 1000.0f;

    int n = snprintf(buf, size,
                     "mid:-1;x:%d;y:%d;z:%d;mpry:0,0,0;pitch:%d;roll:%d;yaw:%d;"
                     "vgx:%d;vgy:%d;vgz:%d;templ:0;temph:0;tof:%d;h:%d;bat:%d;"
                     "baro:0.00;time:%u;agx:%.2f;agy:%.2f;agz:%.2f;\r\n",
                     x_cm, y_cm, z_cm, pitch, roll, yaw,
                     vgx, vgy, vgz, tof_cm, h_cm, bat,
                     (unsigned)motor_s, (double)agx, (double)agy, (double)agz);
    if (n < 0 || (size_t)n >= size) {
        return -1;
    }
    return n;
}

static void send_state_packet(void)
{
    if (s_state_sock < 0) {
        return;
    }
    char buf[320];
    int len = build_state(buf, sizeof(buf));
    if (len <= 0) {
        return;
    }
    struct sockaddr_in dst;
    memset(&dst, 0, sizeof(dst));
    dst.sin_family = AF_INET;
    dst.sin_port = htons(TELLO_STATE_PORT);
    if (s_client_count > 0) {
        for (int i = 0; i < s_client_count; i++) {
            dst.sin_addr.s_addr = s_client_ips[i];
            sendto(s_state_sock, buf, (size_t)len, 0,
                   (const struct sockaddr *)&dst, sizeof(dst));
        }
    } else {
        dst.sin_addr.s_addr = inet_addr(TELLO_BROADCAST_ADDR);
        sendto(s_state_sock, buf, (size_t)len, 0,
               (const struct sockaddr *)&dst, sizeof(dst));
    }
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

static bool parse_int(const char *s, int *out)
{
    char *end = NULL;
    errno = 0;
    long v = strtol(s, &end, 10);
    if (end == s || end == NULL || *end != '\0' || errno == ERANGE ||
        v < -100000 || v > 100000) {
        return false;
    }
    *out = (int)v;
    return true;
}

static void reply_error(const struct sockaddr_in *to, const char *detail)
{
    char msg[96];
    if (detail != NULL && detail[0] != '\0') {
        snprintf(msg, sizeof(msg), "error %s", detail);
    } else {
        snprintf(msg, sizeof(msg), "error");
    }
    send_reply(to, msg);
}

static void cancel_active_command(const char *reply_text)
{
    if (s_active_cmd != TC_NONE) {
        send_reply(&s_active_reply, reply_text);
        s_active_cmd = TC_NONE;
        s_active_settle = 0;
    }
}

static void start_active_command(tello_cmd_t cmd, const struct sockaddr_in *from,
                                 uint32_t now, uint32_t timeout_ms)
{
    s_active_cmd = cmd;
    s_active_reply = *from;
    s_active_start_ms = now;
    s_active_timeout_ms = timeout_ms;
    s_active_settle = 0;
}

static void handle_move_command(const struct sockaddr_in *from, uint32_t now,
                                float forward_m, float right_m, float up_m,
                                float yaw_cw_deg, float timeout_dist_m,
                                bool is_yaw)
{
    if (s_active_cmd != TC_NONE) {
        send_reply(from, "error busy");
        return;
    }
    const char *why = "";
    float speed = s_tello_speed_mps;
    if (!flight_mode_tello_move(forward_m, right_m, up_m, yaw_cw_deg, speed, &why)) {
        reply_error(from, why);
        return;
    }
    uint32_t timeout_ms;
    if (is_yaw) {
        timeout_ms = TELLO_CMD_TIMEOUT_YAW_MS;
    } else {
        float path_m = sqrtf(forward_m * forward_m + right_m * right_m + up_m * up_m);
        (void)timeout_dist_m;
        float eff_speed = speed < 0.15f ? 0.15f : speed;
        timeout_ms = 5000u + (uint32_t)((path_m / eff_speed) * 1000.0f);
        if (timeout_ms > 25000u) timeout_ms = 25000u;
    }
    start_active_command(TC_MOVE, from, now, timeout_ms);
}

static void handle_control_datagram(char *buf, int len, const struct sockaddr_in *from)
{
    if (len <= 0) {
        return;
    }
    if (len > 255) {
        len = 255;
    }
    buf[len] = '\0';
    while (len > 0 && (buf[len - 1] == '\r' || buf[len - 1] == '\n' ||
                       isspace((unsigned char)buf[len - 1]))) {
        buf[--len] = '\0';
    }
    char *p = buf;
    while (*p != '\0' && isspace((unsigned char)*p)) {
        p++;
    }
    if (*p == '\0') {
        return;
    }

    /* API stopped: no replies, no state (handled by task loop). */
    if (!flight_mode_text_api_enabled()) {
        return;
    }

    char *tok[TELLO_MAX_TOKENS];
    int nt = split_tokens(p, tok, TELLO_MAX_TOKENS);
    if (nt <= 0 || nt > TELLO_MAX_TOKENS) {
        reply_error(from, NULL);
        return;
    }
    const char *cmd = tok[0];
    uint32_t now = now_ms();

    if (!s_sdk_mode) {
        if (strcmp(cmd, "command") == 0 && nt == 1) {
            const char *why = "";
            if (flight_mode_text_api_session_begin(&why)) {
                s_sdk_mode = true;
                s_last_cmd_ms = now;
                s_active_cmd = TC_NONE;
                send_reply(from, "ok");
                ESP_LOGI(TAG, "SDK mode entered");
            } else {
                reply_error(from, why);
            }
        } else {
            send_reply(from, "error Not in SDK mode");
        }
        return;
    }

    if (!flight_mode_text_api_session_active()) {
        s_sdk_mode = false;
        cancel_active_command("error interrupted");
        send_reply(from, "error Not in SDK mode");
        return;
    }

    /* Any valid command resets the Tello 15 s no-command auto-land timer. */
    s_last_cmd_ms = now;

    if (strcmp(cmd, "command") == 0) {
        if (nt != 1) { reply_error(from, NULL); return; }
        send_reply(from, "ok");
        return;
    }
    if (strcmp(cmd, "keepalive") == 0) {
        if (nt != 1) { reply_error(from, NULL); return; }
        send_reply(from, "ok");
        return;
    }
    if (strcmp(cmd, "takeoff") == 0) {
        if (nt != 1) { reply_error(from, NULL); return; }
        if (s_active_cmd != TC_NONE) { send_reply(from, "error busy"); return; }
        const char *why = "";
        if (!flight_mode_tello_takeoff(TELLO_TAKEOFF_HEIGHT_M, &why)) {
            reply_error(from, why);
            return;
        }
        start_active_command(TC_TAKEOFF, from, now, TELLO_CMD_TIMEOUT_TAKEOFF_MS);
        return;
    }
    if (strcmp(cmd, "land") == 0) {
        if (nt != 1) { reply_error(from, NULL); return; }
        if (s_active_cmd != TC_NONE) { send_reply(from, "error busy"); return; }
        const char *why = "";
        if (!flight_mode_tello_land(&why)) {
            reply_error(from, why);
            return;
        }
        start_active_command(TC_LAND, from, now, TELLO_CMD_TIMEOUT_LAND_MS);
        return;
    }
    if (strcmp(cmd, "stop") == 0) {
        if (nt != 1) { reply_error(from, NULL); return; }
        cancel_active_command("error interrupted");
        flight_mode_tello_stop();
        send_reply(from, "ok");
        return;
    }
    if (strcmp(cmd, "emergency") == 0) {
        if (nt != 1) { reply_error(from, NULL); return; }
        cancel_active_command("error interrupted");
        flight_mode_tello_emergency();
        send_reply(from, "ok");
        return;
    }
    if (strcmp(cmd, "speed") == 0) {
        int v = 0;
        if (nt != 2 || !parse_int(tok[1], &v) || v < 10 || v > 100) {
            reply_error(from, NULL);
            return;
        }
        s_tello_speed_mps = (float)v / 100.0f;
        send_reply(from, "ok");
        return;
    }
    if (strcmp(cmd, "speed?") == 0) {
        if (nt != 1) { reply_error(from, NULL); return; }
        char msg[16];
        snprintf(msg, sizeof(msg), "%d", (int)lroundf(s_tello_speed_mps * 100.0f));
        send_reply(from, msg);
        return;
    }
    if (strcmp(cmd, "rc") == 0) {
        int a = 0, b = 0, c = 0, d = 0;
        if (nt != 5 || !parse_int(tok[1], &a) || !parse_int(tok[2], &b) ||
            !parse_int(tok[3], &c) || !parse_int(tok[4], &d) ||
            a < -100 || a > 100 || b < -100 || b > 100 ||
            c < -100 || c > 100 || d < -100 || d > 100) {
            reply_error(from, NULL);
            return;
        }
        flight_mode_tello_rc((float)a / 100.0f, (float)b / 100.0f,
                             (float)c / 100.0f, (float)d / 100.0f,
                             s_tello_speed_mps);
        send_reply(from, "ok");
        return;
    }
    if (strcmp(cmd, "up") == 0 || strcmp(cmd, "down") == 0 ||
        strcmp(cmd, "left") == 0 || strcmp(cmd, "right") == 0 ||
        strcmp(cmd, "forward") == 0 || strcmp(cmd, "back") == 0) {
        int v = 0;
        if (nt != 2 || !parse_int(tok[1], &v) || v < 20 || v > 500) {
            reply_error(from, NULL);
            return;
        }
        float m = (float)v / 100.0f;
        if (strcmp(cmd, "forward") == 0) {
            handle_move_command(from, now, m, 0.0f, 0.0f, 0.0f, m, false);
        } else if (strcmp(cmd, "back") == 0) {
            handle_move_command(from, now, -m, 0.0f, 0.0f, 0.0f, m, false);
        } else if (strcmp(cmd, "right") == 0) {
            handle_move_command(from, now, 0.0f, m, 0.0f, 0.0f, m, false);
        } else if (strcmp(cmd, "left") == 0) {
            handle_move_command(from, now, 0.0f, -m, 0.0f, 0.0f, m, false);
        } else if (strcmp(cmd, "up") == 0) {
            handle_move_command(from, now, 0.0f, 0.0f, m, 0.0f, m, false);
        } else { /* down */
            handle_move_command(from, now, 0.0f, 0.0f, -m, 0.0f, m, false);
        }
        return;
    }
    if (strcmp(cmd, "cw") == 0 || strcmp(cmd, "ccw") == 0) {
        int v = 0;
        if (nt != 2 || !parse_int(tok[1], &v) || v < 1 || v > 360) {
            reply_error(from, NULL);
            return;
        }
        float yaw_cw = (strcmp(cmd, "cw") == 0) ? (float)v : -(float)v;
        handle_move_command(from, now, 0.0f, 0.0f, 0.0f, yaw_cw, 0.0f, true);
        return;
    }
    if (strcmp(cmd, "battery?") == 0) {
        char msg[16];
        snprintf(msg, sizeof(msg), "%d", battery_percent());
        send_reply(from, msg);
        return;
    }
    if (strcmp(cmd, "height?") == 0) {
        flight_mode_status_t st;
        flight_mode_get_status(&st);
        float h = st.tello_z_m > 0.0f ? st.tello_z_m : 0.0f;
        char msg[16];
        snprintf(msg, sizeof(msg), "%d", (int)lroundf(h * 100.0f));
        send_reply(from, msg);
        return;
    }
    if (strcmp(cmd, "tof?") == 0) {
        flight_mode_status_t st;
        flight_mode_get_status(&st);
        char msg[16];
        snprintf(msg, sizeof(msg), "%d",
                 st.tof_valid ? (int)lroundf(st.tof_m * 100.0f) : 0);
        send_reply(from, msg);
        return;
    }
    if (strcmp(cmd, "time?") == 0) {
        char msg[16];
        snprintf(msg, sizeof(msg), "%u", (unsigned)(s_motor_time_ms / 1000u));
        send_reply(from, msg);
        return;
    }
    if (strcmp(cmd, "attitude?") == 0) {
        flight_mode_status_t st;
        flight_mode_get_status(&st);
        char msg[48];
        snprintf(msg, sizeof(msg), "pitch:%d;roll:%d;yaw:%d",
                 tello_pitch_deg(&st), (int)lroundf(st.roll_deg),
                 (int)lroundf(st.yaw_deg));
        send_reply(from, msg);
        return;
    }
    if (strcmp(cmd, "sdk?") == 0) {
        send_reply(from, "20");
        return;
    }
    if (strcmp(cmd, "sn?") == 0) {
        uint8_t mac[6] = {0};
        char msg[16];
        if (esp_read_mac(mac, ESP_MAC_WIFI_STA) == ESP_OK) {
            snprintf(msg, sizeof(msg), "%02X%02X%02X%02X%02X%02X",
                     mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
        } else {
            snprintf(msg, sizeof(msg), "000000000000");
        }
        send_reply(from, msg);
        return;
    }
    if (strcmp(cmd, "wifi?") == 0) {
        send_reply(from, "90");
        return;
    }

    /* Everything else (flip, curve, go, jump, mon/moff, mission pads, video,
     * unknown commands) is explicitly unsupported. */
    reply_error(from, "not supported");
}

static void poll_active_command(uint32_t now, const flight_mode_status_t *st)
{
    if (s_active_cmd == TC_NONE) {
        return;
    }
    if (!flight_mode_text_api_enabled() || !flight_mode_text_api_session_active()) {
        cancel_active_command("error interrupted");
        return;
    }

    switch (s_active_cmd) {
    case TC_TAKEOFF:
    case TC_MOVE: {
        if (!st->armed && !st->auto_land) {
            cancel_active_command("error disarmed");
            return;
        }
        float tx = 0.0f, ty = 0.0f, tz = 0.0f, tyaw = 0.0f;
        flight_mode_get_targets(&tx, &ty, &tz, &tyaw);
        float yaw_err = fabsf(wrap_deg(tyaw - st->yaw_deg));
        bool reached = !st->tello_moving &&
                       fabsf(st->x_m - tx) <= TELLO_POS_TOL_M &&
                       fabsf(st->y_m - ty) <= TELLO_POS_TOL_M &&
                       fabsf(st->z_m - tz) <= TELLO_POS_TOL_M &&
                       yaw_err <= TELLO_YAW_TOL_DEG;
        if (reached) {
            s_active_settle++;
            if (s_active_settle >= TELLO_SETTLE_TICKS) {
                send_reply(&s_active_reply, "ok");
                s_active_cmd = TC_NONE;
                s_active_settle = 0;
                return;
            }
        } else {
            s_active_settle = 0;
        }
        break;
    }
    case TC_LAND:
        if (!st->armed) {
            send_reply(&s_active_reply, "ok");
            s_active_cmd = TC_NONE;
            s_active_settle = 0;
            return;
        }
        break;
    default:
        break;
    }

    if (s_active_cmd != TC_NONE && (now - s_active_start_ms) >= s_active_timeout_ms) {
        send_reply(&s_active_reply, "error timeout");
        s_active_cmd = TC_NONE;
        s_active_settle = 0;
    }
}

static void check_command_timeout(uint32_t now, const flight_mode_status_t *st)
{
    if (!s_sdk_mode || !flight_mode_text_api_enabled()) {
        return;
    }
    if (!st->armed) {
        return;
    }
    if ((now - s_last_cmd_ms) < TELLO_CMD_TIMEOUT_MS) {
        return;
    }
    ESP_LOGW(TAG, "No command for %u ms; auto-land", (unsigned)TELLO_CMD_TIMEOUT_MS);
    cancel_active_command("error timeout");
    const char *why = "";
    flight_mode_tello_land(&why);
    s_last_cmd_ms = now;
}

static esp_err_t open_sockets(void)
{
    int ctrl = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (ctrl < 0) {
        return ESP_FAIL;
    }
    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(TELLO_CONTROL_PORT);
    if (bind(ctrl, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        ESP_LOGW(TAG, "control bind 8889 failed: errno %d", errno);
        close(ctrl);
        return ESP_FAIL;
    }
    int flags = fcntl(ctrl, F_GETFL, 0);
    if (flags >= 0) {
        fcntl(ctrl, F_SETFL, flags | O_NONBLOCK);
    }

    int state = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (state < 0) {
        close(ctrl);
        return ESP_FAIL;
    }
    addr.sin_port = htons(TELLO_STATE_PORT);
    if (bind(state, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        ESP_LOGW(TAG, "state bind 8890 failed: errno %d", errno);
        close(ctrl);
        close(state);
        return ESP_FAIL;
    }
    int one = 1;
    setsockopt(state, SOL_SOCKET, SO_BROADCAST, &one, sizeof(one));

    s_ctrl_sock = ctrl;
    s_state_sock = state;
    return ESP_OK;
}

static void tello_task(void *arg)
{
    (void)arg;

    while (esp_netif_get_nr_of_ifs() == 0) {
        vTaskDelay(pdMS_TO_TICKS(200));
    }
    while (open_sockets() != ESP_OK) {
        vTaskDelay(pdMS_TO_TICKS(200));
    }
    ESP_LOGI(TAG, "Tello text API listening: control UDP %d, state UDP %d",
             TELLO_CONTROL_PORT, TELLO_STATE_PORT);

    uint32_t last_state_ms = 0;
    uint32_t last_tick_ms = now_ms();

    while (1) {
        uint32_t now = now_ms();
        uint32_t dt_ms = now - last_tick_ms;
        last_tick_ms = now;
        if (dt_ms > 200) {
            dt_ms = 200;
        }

        char buf[256];
        struct sockaddr_in from;
        while (s_ctrl_sock >= 0) {
            socklen_t fromlen = sizeof(from);
            memset(&from, 0, sizeof(from));
            int n = recvfrom(s_ctrl_sock, buf, sizeof(buf) - 1, 0,
                             (struct sockaddr *)&from, &fromlen);
            if (n <= 0) {
                break;
            }
            if (from.sin_family == AF_INET) {
                remember_client(from.sin_addr.s_addr);
            }
            handle_control_datagram(buf, n, &from);
        }

        bool enabled = flight_mode_text_api_enabled();
        flight_mode_status_t st;
        flight_mode_get_status(&st);

        if (st.armed) {
            s_motor_time_ms += dt_ms;
        } else {
            s_motor_time_ms = 0;
        }

        if (!enabled) {
            s_sdk_mode = false;
            s_active_cmd = TC_NONE;
            s_active_settle = 0;
        } else {
            if (s_sdk_mode && !flight_mode_text_api_session_active()) {
                s_sdk_mode = false;
                cancel_active_command("error interrupted");
            }
            if (s_sdk_mode) {
                flight_mode_text_api_heartbeat();
                poll_active_command(now, &st);
                check_command_timeout(now, &st);
            }
            if ((now - last_state_ms) >= TELLO_STATE_INTERVAL_MS) {
                last_state_ms = now;
                send_state_packet();
            }
        }

        vTaskDelay(pdMS_TO_TICKS(TELLO_TASK_PERIOD_MS));
    }
}

void tello_api_start(void)
{
    if (s_started) {
        return;
    }
    s_started = true;
    if (xTaskCreate(tello_task, "TELLO_API", TELLO_TASK_STACK_SIZE, NULL,
                    TELLO_TASK_PRIORITY, NULL) != pdPASS) {
        ESP_LOGE(TAG, "failed to create task");
        s_started = false;
    }
}
