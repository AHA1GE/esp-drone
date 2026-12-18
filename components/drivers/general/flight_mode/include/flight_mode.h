#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    FLIGHT_MODE_ANGLE = 0,
    FLIGHT_MODE_HEIGHT = 1,
    FLIGHT_MODE_POSITION = 2,
} flight_mode_id_t;

typedef enum {
    FLIGHT_LAND_REASON_NONE = 0,
    FLIGHT_LAND_REASON_SENSOR = 1,
    FLIGHT_LAND_REASON_LINK = 2,
    FLIGHT_LAND_REASON_WIFI = 3,
    FLIGHT_LAND_REASON_TAKEOVER = 4,
    FLIGHT_LAND_REASON_TELLO = 5,
    FLIGHT_LAND_REASON_API_START = 6,
} flight_land_reason_t;

typedef struct {
    float thr;     /* [-1, 1]: -1 low/center-detent bottom, +1 high */
    float yaw;     /* [-1, 1] */
    float pitch;   /* [-1, 1] */
    float roll;    /* [-1, 1] */
} flight_sticks_t;

typedef struct {
    flight_mode_id_t mode;
    bool armed;
    bool auto_land;
    flight_land_reason_t land_reason;
    bool text_api_killed;
    bool text_api_session_active;
    bool flying;
    bool ready;
    bool wifi_connected;
    bool tof_valid;
    bool flow_valid;
    bool tof_present;
    bool flow_present;
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    float x_m;
    float y_m;
    float z_m;
    float vx_mps;
    float vy_mps;
    float vz_mps;
    float tof_m;
    float battery_v;
    float max_height_m;
    float ax_g;
    float ay_g;
    float az_g;
    float tello_x_m;
    float tello_y_m;
    float tello_z_m;
    bool tello_moving;
    uint32_t heartbeat_age_ms;
    bool heartbeat_ok;
} flight_mode_status_t;

void flight_mode_init(void);
bool flight_mode_set_mode(flight_mode_id_t mode, const char **reason);
bool flight_mode_arm(const char **reason);
void flight_mode_disarm(void);
void flight_mode_set_sticks(const flight_sticks_t *sticks);

/* Single context-sensitive text-API button:
 *   stopped                    -> start API (lands first if needed)
 *   running, no SDK session    -> kill text API
 *   running, SDK session active-> take over: stop API and land
 */
bool flight_mode_text_api_button(const char **reason);
bool flight_mode_text_api_enabled(void);
bool flight_mode_text_api_session_begin(const char **reason);
void flight_mode_text_api_session_end(void);
bool flight_mode_text_api_session_active(void);
void flight_mode_text_api_heartbeat(void);
void flight_mode_web_heartbeat(void);
void flight_mode_web_owner_left(void);

void flight_mode_get_status(flight_mode_status_t *out);
bool flight_mode_is_armed(void);
bool flight_mode_is_locked(void);
const char *flight_mode_id_name(flight_mode_id_t mode);

/* Tello text SDK motion API (Absolute Position only) */
bool flight_mode_tello_takeoff(float height_m, const char **reason);
bool flight_mode_tello_land(const char **reason);
bool flight_mode_tello_move(float forward_m, float right_m, float up_m,
                            float yaw_cw_deg, float speed_mps,
                            const char **reason);
void flight_mode_tello_rc(float left_right, float forward_back,
                          float up_down, float yaw_cw, float speed_mps);
void flight_mode_tello_stop(void);
void flight_mode_tello_emergency(void);
void flight_mode_get_targets(float *x_m, float *y_m, float *z_m, float *yaw_deg);

#ifdef __cplusplus
}
#endif
