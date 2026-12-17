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
    float max_height_m;
    uint32_t heartbeat_age_ms;
    bool heartbeat_ok;
} flight_mode_status_t;

void flight_mode_init(void);
bool flight_mode_set_mode(flight_mode_id_t mode, const char **reason);
bool flight_mode_unlock(const char **reason);
void flight_mode_lock(void);
void flight_mode_set_sticks(const flight_sticks_t *sticks);
void flight_mode_take_over(void);
void flight_mode_restart_text_api(void);
bool flight_mode_text_api_killed(void);
void flight_mode_notify_text_api_session(bool active);
void flight_mode_get_status(flight_mode_status_t *out);
bool flight_mode_is_armed(void);
bool flight_mode_is_locked(void);
const char *flight_mode_id_name(flight_mode_id_t mode);

#ifdef __cplusplus
}
#endif
