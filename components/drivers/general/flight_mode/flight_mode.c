#include "flight_mode.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_log.h"

#include "commander.h"
#include "flowdeck_v1v2.h"
#include "position_controller.h"
#include "stabilizer.h"
#include "stabilizer_types.h"
#include "system.h"
#include "zranger2.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

#define FM_TASK_PERIOD_MS 10
#define FM_TASK_STACK_SIZE 4096
#define FM_TASK_PRIORITY 4

#define FM_STICK_DEADBAND 0.08f
#define FM_ARM_DEADBAND 0.15f
#define FM_ANGLE_ARM_THR_MAX (-0.70f)

#define FM_GROUND_TOF_M 0.04f
#define FM_GROUND_Z_M 0.06f
#define FM_TOUCHDOWN_TARGET_M 0.03f
#define FM_TOUCHDOWN_DEBOUNCE_MS 250
#define FM_HEIGHT_MAX_M ((float)CONFIG_FLIGHT_MODE_MAX_HEIGHT_CM / 100.0f)
#define FM_XY_RADIUS_M ((float)CONFIG_FLIGHT_MODE_MAX_XY_RADIUS_CM / 100.0f)
#define FM_MAX_ANGLE_DEG ((float)CONFIG_FLIGHT_MODE_MAX_ANGLE_DEG)
#define FM_MAX_YAW_RATE_DPS ((float)CONFIG_FLIGHT_MODE_MAX_YAW_RATE_DPS)
#define FM_MAX_XY_SPEED_MPS ((float)CONFIG_FLIGHT_MODE_MAX_XY_SPEED_CMS / 100.0f)
#define FM_MAX_Z_SPEED_MPS ((float)CONFIG_FLIGHT_MODE_MAX_Z_SPEED_CMS / 100.0f)
#define FM_AUTO_LAND_SPEED_MPS ((float)CONFIG_FLIGHT_MODE_AUTO_LAND_SPEED_CMS / 100.0f)
#define FM_LINK_TIMEOUT_MS ((uint32_t)CONFIG_FLIGHT_MODE_LINK_LOSS_TIMEOUT_MS)
#define FM_SENSOR_TIMEOUT_MS ((uint32_t)CONFIG_FLIGHT_MODE_SENSOR_LOSS_TIMEOUT_MS)
#define FM_TAKEOFF_GRACE_MS ((uint32_t)CONFIG_FLIGHT_MODE_TAKEOFF_GRACE_MS)
#define FM_OPEN_LOOP_TIMEOUT_MS ((uint32_t)CONFIG_FLIGHT_MODE_AUTO_LAND_OPEN_LOOP_MS)

static const char *TAG = "FLIGHT_MODE";

typedef struct {
    flight_mode_id_t mode;
    bool armed;
    bool locked;
    bool auto_land;
    flight_land_reason_t land_reason;
    bool text_api_killed;
    bool text_api_session_active;
    bool ready;
    bool state_valid;
    bool sticks_received;
    bool flying;
    bool assisted_active;
    bool sensor_bad;
    uint32_t sensor_bad_since_ms;
    uint32_t sensor_grace_until_ms;
    uint32_t last_stick_ms;
    flight_sticks_t sticks;
    state_t last_state;
    bool tof_valid;
    float tof_m;
    bool flow_valid;
    bool tof_present;
    bool flow_present;
    float x_target;
    float y_target;
    float z_target;
    float yaw_target_deg;
    float origin_x;
    float origin_y;
    uint32_t auto_land_start_ms;
    float auto_land_thrust_start;
    float auto_land_z_target;
    bool auto_land_tof_mode;
    bool auto_land_open_loop;
    bool touchdown_tracking;
    uint32_t touchdown_since_ms;
} flight_mode_state_t;

static flight_mode_state_t s_fm;
static SemaphoreHandle_t s_mutex;
static bool s_initialized;

static uint32_t now_ms(void)
{
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

static void fm_lock(void)
{
    if (s_mutex != NULL) {
        xSemaphoreTake(s_mutex, portMAX_DELAY);
    }
}

static void fm_unlock(void)
{
    if (s_mutex != NULL) {
        xSemaphoreGive(s_mutex);
    }
}

static float clampf(float v, float lo, float hi)
{
    if (!isfinite(v)) {
        return lo;
    }
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static float wrap_deg(float a)
{
    float r = fmodf(a + 180.0f, 360.0f);
    if (r < 0.0f) {
        r += 360.0f;
    }
    return r - 180.0f;
}

static float deadband(float v)
{
    v = clampf(v, -1.0f, 1.0f);
    return (fabsf(v) < FM_STICK_DEADBAND) ? 0.0f : v;
}

static bool sticks_valid_for_arm(flight_mode_id_t mode, const flight_sticks_t *s)
{
    if (mode == FLIGHT_MODE_ANGLE) {
        return s->thr <= FM_ANGLE_ARM_THR_MAX &&
               fabsf(s->roll) <= FM_ARM_DEADBAND &&
               fabsf(s->pitch) <= FM_ARM_DEADBAND &&
               fabsf(s->yaw) <= FM_ARM_DEADBAND;
    }
    return fabsf(s->thr) <= FM_ARM_DEADBAND &&
           fabsf(s->roll) <= FM_ARM_DEADBAND &&
           fabsf(s->pitch) <= FM_ARM_DEADBAND &&
           fabsf(s->yaw) <= FM_ARM_DEADBAND;
}

static bool sensors_present_for_mode_locked(flight_mode_id_t mode)
{
    if (mode == FLIGHT_MODE_ANGLE) {
        return true;
    }
    if (!s_fm.tof_present) {
        return false;
    }
    if (mode == FLIGHT_MODE_POSITION && !s_fm.flow_present) {
        return false;
    }
    return true;
}

static const char *sensor_absent_reason_locked(flight_mode_id_t mode)
{
    if (mode == FLIGHT_MODE_HEIGHT) {
        return s_fm.tof_present ? "" : "tof_not_detected";
    }
    if (mode == FLIGHT_MODE_POSITION) {
        if (!s_fm.tof_present) return "tof_not_detected";
        if (!s_fm.flow_present) return "flow_not_detected";
    }
    return "";
}

static bool sensors_valid_for_mode_locked(flight_mode_id_t mode)
{
    if (mode == FLIGHT_MODE_ANGLE) {
        return true;
    }
    if (!s_fm.tof_valid) {
        return false;
    }
    if (mode == FLIGHT_MODE_POSITION && !s_fm.flow_valid) {
        return false;
    }
    return true;
}

static uint32_t takeoff_grace_until(uint32_t now)
{
    return now + FM_TAKEOFF_GRACE_MS;
}

static void start_auto_land_locked(flight_land_reason_t reason, uint32_t now)
{
    if (s_fm.auto_land) {
        return;
    }
    s_fm.auto_land = true;
    s_fm.land_reason = reason;
    s_fm.auto_land_start_ms = now;
    s_fm.auto_land_thrust_start = stabilizerGetLastThrust();
    s_fm.auto_land_z_target = clampf(s_fm.last_state.position.z, 0.0f, FM_HEIGHT_MAX_M);
    s_fm.auto_land_tof_mode = false;
    s_fm.auto_land_open_loop = false;
    s_fm.touchdown_tracking = false;
    s_fm.touchdown_since_ms = 0;
    s_fm.sensor_bad = false;
    s_fm.sensor_grace_until_ms = 0;
    s_fm.yaw_target_deg = wrap_deg(s_fm.last_state.attitude.yaw);
    ESP_LOGW(TAG, "Auto-land started (reason=%d)", (int)reason);
}

static void complete_auto_land_locked(void)
{
    s_fm.armed = false;
    s_fm.locked = true;
    systemSetArmed(false);
    s_fm.auto_land = false;
    s_fm.assisted_active = false;
    s_fm.flying = false;
    s_fm.touchdown_tracking = false;
    s_fm.sensor_bad = false;
    s_fm.sensor_grace_until_ms = 0;
    s_fm.z_target = clampf(s_fm.last_state.position.z, 0.0f, FM_HEIGHT_MAX_M);
    ESP_LOGW(TAG, "Auto-land complete; motors locked");
}

static void sp_zero(setpoint_t *sp)
{
    memset(sp, 0, sizeof(*sp));
    sp->mode.x = modeDisable;
    sp->mode.y = modeDisable;
    sp->mode.z = modeDisable;
    sp->mode.roll = modeDisable;
    sp->mode.pitch = modeDisable;
    sp->mode.yaw = modeDisable;
    sp->mode.quat = modeDisable;
    sp->velocity_body = false;
}

static float angle_thrust_from_stick(float thr)
{
    thr = clampf(thr, -1.0f, 1.0f);
    float base = (float)positionControllerGetThrustBase();
    if (base < 1000.0f || base > 60000.0f) {
        base = 32767.0f;
    }
    if (thr <= 0.0f) {
        float t = thr + 1.0f;
        if (t < 0.02f) {
            return 0.0f;
        }
        return t * base;
    }
    return base + thr * (65535.0f - base);
}

static void update_targets_locked(const flight_sticks_t *in, float dt)
{
    flight_sticks_t sticks = *in;
    float sth = deadband(sticks.thr);
    float syaw = deadband(sticks.yaw);
    float spitch = deadband(sticks.pitch);
    float sroll = deadband(sticks.roll);
    state_t st = s_fm.last_state;

    if (s_fm.mode == FLIGHT_MODE_ANGLE) {
        s_fm.assisted_active = false;
        return;
    }

    if (!s_fm.assisted_active) {
        if (sth > 0.0f) {
            s_fm.assisted_active = true;
            s_fm.z_target = clampf(st.position.z, 0.0f, FM_HEIGHT_MAX_M);
        } else {
            s_fm.z_target = clampf(st.position.z, 0.0f, FM_HEIGHT_MAX_M);
        }
    }

    if (!s_fm.assisted_active) {
        return;
    }

    s_fm.z_target = clampf(s_fm.z_target + sth * FM_MAX_Z_SPEED_MPS * dt,
                           0.0f, FM_HEIGHT_MAX_M);

    if (fabsf(syaw) > 0.0f) {
        s_fm.yaw_target_deg = wrap_deg(s_fm.yaw_target_deg - syaw * FM_MAX_YAW_RATE_DPS * dt);
    }

    if (s_fm.mode == FLIGHT_MODE_POSITION) {
        float yaw_rad = st.attitude.yaw * (float)M_PI / 180.0f;
        float vxb = spitch * FM_MAX_XY_SPEED_MPS;
        float vyb = -sroll * FM_MAX_XY_SPEED_MPS;
        if (fabsf(spitch) > 0.0f || fabsf(sroll) > 0.0f) {
            float dx = (vxb * cosf(yaw_rad) - vyb * sinf(yaw_rad)) * dt;
            float dy = (vyb * cosf(yaw_rad) + vxb * sinf(yaw_rad)) * dt;
            s_fm.x_target = clampf(s_fm.x_target + dx,
                                   s_fm.origin_x - FM_XY_RADIUS_M,
                                   s_fm.origin_x + FM_XY_RADIUS_M);
            s_fm.y_target = clampf(s_fm.y_target + dy,
                                   s_fm.origin_y - FM_XY_RADIUS_M,
                                   s_fm.origin_y + FM_XY_RADIUS_M);
        }
    }

    if (s_fm.tof_valid && s_fm.tof_m <= FM_GROUND_TOF_M &&
        s_fm.z_target <= FM_TOUCHDOWN_TARGET_M && sth <= 0.0f) {
        if (!s_fm.touchdown_tracking) {
            s_fm.touchdown_tracking = true;
            s_fm.touchdown_since_ms = now_ms();
        } else if ((now_ms() - s_fm.touchdown_since_ms) >= FM_TOUCHDOWN_DEBOUNCE_MS) {
            s_fm.assisted_active = false;
            s_fm.touchdown_tracking = false;
            s_fm.z_target = clampf(st.position.z, 0.0f, FM_HEIGHT_MAX_M);
            ESP_LOGI(TAG, "Touchdown detected");
        }
    } else {
        s_fm.touchdown_tracking = false;
    }
}

static void build_normal_setpoint_locked(setpoint_t *sp, const flight_sticks_t *in)
{
    flight_sticks_t sticks = *in;
    float sth = deadband(sticks.thr);
    float syaw = deadband(sticks.yaw);
    float spitch = deadband(sticks.pitch);
    float sroll = deadband(sticks.roll);

    if (s_fm.mode == FLIGHT_MODE_ANGLE) {
        sp->mode.x = modeDisable;
        sp->mode.y = modeDisable;
        sp->mode.z = modeDisable;
        sp->thrust = angle_thrust_from_stick(sth);
        sp->mode.roll = modeAbs;
        sp->attitude.roll = sroll * FM_MAX_ANGLE_DEG;
        sp->mode.pitch = modeAbs;
        sp->attitude.pitch = -spitch * FM_MAX_ANGLE_DEG;
        sp->mode.yaw = modeVelocity;
        sp->attitudeRate.yaw = -syaw * FM_MAX_YAW_RATE_DPS;
        return;
    }

    if (s_fm.mode == FLIGHT_MODE_HEIGHT) {
        sp->mode.x = modeDisable;
        sp->mode.y = modeDisable;
        sp->mode.roll = modeAbs;
        sp->attitude.roll = sroll * FM_MAX_ANGLE_DEG;
        sp->mode.pitch = modeAbs;
        sp->attitude.pitch = -spitch * FM_MAX_ANGLE_DEG;
        sp->mode.yaw = modeAbs;
        sp->attitude.yaw = wrap_deg(s_fm.yaw_target_deg);
        if (s_fm.assisted_active) {
            sp->mode.z = modeAbs;
            sp->position.z = clampf(s_fm.z_target, 0.0f, FM_HEIGHT_MAX_M);
        } else {
            sp->mode.z = modeDisable;
            sp->thrust = 0.0f;
        }
        return;
    }

    if (s_fm.mode == FLIGHT_MODE_POSITION) {
        if (s_fm.assisted_active) {
            sp->mode.x = modeAbs;
            sp->position.x = s_fm.x_target;
            sp->mode.y = modeAbs;
            sp->position.y = s_fm.y_target;
            sp->mode.z = modeAbs;
            sp->position.z = clampf(s_fm.z_target, 0.0f, FM_HEIGHT_MAX_M);
            sp->mode.yaw = modeAbs;
            sp->attitude.yaw = wrap_deg(s_fm.yaw_target_deg);
            sp->mode.roll = modeDisable;
            sp->mode.pitch = modeDisable;
        } else {
            sp->mode.x = modeDisable;
            sp->mode.y = modeDisable;
            sp->mode.z = modeDisable;
            sp->mode.roll = modeDisable;
            sp->mode.pitch = modeDisable;
            sp->mode.yaw = modeDisable;
            sp->thrust = 0.0f;
        }
        return;
    }
}

static void build_auto_land_setpoint_locked(setpoint_t *sp, uint32_t now, float dt)
{
    if (!s_fm.flying && s_fm.last_state.position.z <= FM_GROUND_Z_M) {
        complete_auto_land_locked();
        sp_zero(sp);
        return;
    }

    if (s_fm.tof_valid) {
        if (!s_fm.auto_land_tof_mode) {
            s_fm.auto_land_tof_mode = true;
            s_fm.auto_land_open_loop = false;
            s_fm.auto_land_z_target = clampf(s_fm.last_state.position.z, 0.0f, FM_HEIGHT_MAX_M);
            s_fm.touchdown_tracking = false;
        }
        s_fm.auto_land_z_target = clampf(s_fm.auto_land_z_target - FM_AUTO_LAND_SPEED_MPS * dt,
                                         0.0f, FM_HEIGHT_MAX_M);
        sp->mode.x = modeDisable;
        sp->mode.y = modeDisable;
        sp->mode.roll = modeAbs;
        sp->attitude.roll = 0.0f;
        sp->mode.pitch = modeAbs;
        sp->attitude.pitch = 0.0f;
        sp->mode.yaw = modeAbs;
        sp->attitude.yaw = wrap_deg(s_fm.yaw_target_deg);
        sp->mode.z = modeAbs;
        sp->position.z = s_fm.auto_land_z_target;

        if (s_fm.tof_m <= FM_GROUND_TOF_M) {
            if (!s_fm.touchdown_tracking) {
                s_fm.touchdown_tracking = true;
                s_fm.touchdown_since_ms = now;
            } else if ((now - s_fm.touchdown_since_ms) >= FM_TOUCHDOWN_DEBOUNCE_MS) {
                complete_auto_land_locked();
                sp_zero(sp);
            }
        } else {
            s_fm.touchdown_tracking = false;
        }
        return;
    }

    if (!s_fm.auto_land_open_loop) {
        s_fm.auto_land_open_loop = true;
        s_fm.auto_land_tof_mode = false;
        s_fm.auto_land_start_ms = now;
        s_fm.auto_land_thrust_start = stabilizerGetLastThrust();
        s_fm.touchdown_tracking = false;
    }
    uint32_t elapsed = now - s_fm.auto_land_start_ms;
    if (elapsed >= FM_OPEN_LOOP_TIMEOUT_MS) {
        complete_auto_land_locked();
        sp_zero(sp);
        return;
    }
    float frac = 1.0f - (float)elapsed / (float)FM_OPEN_LOOP_TIMEOUT_MS;
    float thrust = s_fm.auto_land_thrust_start * frac;
    thrust = clampf(thrust, 0.0f, 65535.0f);

    sp->mode.x = modeDisable;
    sp->mode.y = modeDisable;
    sp->mode.roll = modeAbs;
    sp->attitude.roll = 0.0f;
    sp->mode.pitch = modeAbs;
    sp->attitude.pitch = 0.0f;
    sp->mode.yaw = modeAbs;
    sp->attitude.yaw = wrap_deg(s_fm.yaw_target_deg);
    sp->mode.z = modeDisable;
    sp->thrust = thrust;
}

static void flight_mode_task(void *arg)
{
    (void)arg;
    systemWaitStart();
    systemSetArmed(false);

    TickType_t last_wake = xTaskGetTickCount();
    uint32_t last_loop_ms = now_ms();
    bool logged_ready = false;
    bool last_tof_valid = false;
    bool last_flow_valid = false;

    while (1) {
        state_t st;
        bool st_valid = stabilizerGetState(&st);
        bool tof_present = zRanger2IsPresent();
        bool tof_valid = zRanger2IsValid();
        float tof_m = zRanger2GetRangeM();
        bool flow_present = flowdeck2IsPresent();
        bool flow_valid = flowdeck2IsValid();
        uint32_t now = now_ms();
        uint32_t dt_ms = now - last_loop_ms;
        last_loop_ms = now;
        if (dt_ms == 0) dt_ms = FM_TASK_PERIOD_MS;
        if (dt_ms > 50) dt_ms = 50;
        float dt = (float)dt_ms / 1000.0f;

        setpoint_t sp;
        sp_zero(&sp);
        bool send_setpoint;
        bool ready_now;

        fm_lock();
        if (st_valid) {
            s_fm.last_state = st;
            s_fm.state_valid = true;
        }
        s_fm.ready = s_fm.state_valid;
        s_fm.tof_present = tof_present;
        s_fm.tof_valid = tof_valid;
        s_fm.tof_m = tof_m;
        s_fm.flow_present = flow_present;
        s_fm.flow_valid = flow_valid;

        if (!s_fm.armed) {
            s_fm.auto_land = false;
            s_fm.assisted_active = false;
            s_fm.flying = false;
            s_fm.sensor_bad = false;
            s_fm.sensor_grace_until_ms = 0;
            sp_zero(&sp);
        } else {
            uint32_t hb_age = now - s_fm.last_stick_ms;
            if (!s_fm.auto_land && hb_age >= FM_LINK_TIMEOUT_MS) {
                start_auto_land_locked(FLIGHT_LAND_REASON_LINK, now);
            }

            if (!s_fm.auto_land) {
                if (s_fm.mode != FLIGHT_MODE_ANGLE) {
                    bool sensor_valid = sensors_valid_for_mode_locked(s_fm.mode);
                    if (sensor_valid) {
                        s_fm.sensor_bad = false;
                        if (s_fm.sensor_grace_until_ms != 0 &&
                            (int32_t)(now - s_fm.sensor_grace_until_ms) >= 0) {
                            s_fm.sensor_grace_until_ms = 0;
                        }
                    } else if (s_fm.sensor_grace_until_ms != 0) {
                        s_fm.sensor_bad = false;
                        if ((int32_t)(now - s_fm.sensor_grace_until_ms) >= 0) {
                            s_fm.sensor_grace_until_ms = 0;
                            ESP_LOGW(TAG, "Takeoff grace expired; sensor still invalid");
                            start_auto_land_locked(FLIGHT_LAND_REASON_SENSOR, now);
                        }
                    } else {
                        if (!s_fm.sensor_bad) {
                            s_fm.sensor_bad = true;
                            s_fm.sensor_bad_since_ms = now;
                        } else if ((now - s_fm.sensor_bad_since_ms) >= FM_SENSOR_TIMEOUT_MS) {
                            start_auto_land_locked(FLIGHT_LAND_REASON_SENSOR, now);
                        }
                    }
                } else {
                    s_fm.sensor_bad = false;
                    s_fm.sensor_grace_until_ms = 0;
                }
            }

            if (s_fm.auto_land) {
                build_auto_land_setpoint_locked(&sp, now, dt);
            } else {
                update_targets_locked(&s_fm.sticks, dt);
                build_normal_setpoint_locked(&sp, &s_fm.sticks);
            }

            if (!s_fm.armed) {
                s_fm.flying = false;
            } else {
                s_fm.flying = s_fm.last_state.position.z > FM_GROUND_Z_M;
            }
        }
        send_setpoint = s_fm.armed;
        ready_now = s_fm.ready;
        fm_unlock();

        if (ready_now && !logged_ready) {
            ESP_LOGI(TAG, "Ready: tof_present=%d tof_valid=%d flow_present=%d flow_valid=%d tof=%.3f m state_z=%.3f m",
                     (int)tof_present, (int)tof_valid, (int)flow_present, (int)flow_valid, tof_m,
                     (double)st.position.z);
            logged_ready = true;
        }
        if (tof_valid != last_tof_valid) {
            ESP_LOGI(TAG, "ToF valid -> %d (range=%.3f m)", (int)tof_valid, tof_m);
            last_tof_valid = tof_valid;
        }
        if (flow_valid != last_flow_valid) {
            ESP_LOGI(TAG, "Flow valid -> %d", (int)flow_valid);
            last_flow_valid = flow_valid;
        }

        if (send_setpoint) {
            commanderSetSetpoint(&sp, COMMANDER_PRIORITY_EXTRX);
        }
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(FM_TASK_PERIOD_MS));
    }
}

void flight_mode_init(void)
{
    if (s_initialized) {
        return;
    }
    s_mutex = xSemaphoreCreateMutex();
    memset(&s_fm, 0, sizeof(s_fm));
    s_fm.mode = FLIGHT_MODE_ANGLE;
    s_fm.locked = true;
    s_fm.land_reason = FLIGHT_LAND_REASON_NONE;
    s_fm.z_target = 0.0f;
    s_initialized = true;
    xTaskCreate(flight_mode_task, "FLIGHTMODE", FM_TASK_STACK_SIZE, NULL, FM_TASK_PRIORITY, NULL);
}

bool flight_mode_set_mode(flight_mode_id_t mode, const char **reason)
{
    const char *why = "";
    bool ok = true;
    if (reason != NULL) *reason = "";
    if (!s_initialized || mode > FLIGHT_MODE_POSITION) {
        if (reason) *reason = "bad_mode";
        return false;
    }
    fm_lock();
    if (s_fm.auto_land) {
        why = "auto_land";
        ok = false;
    } else if (mode == s_fm.mode) {
        ok = true;
    } else if (!sensors_present_for_mode_locked(mode)) {
        why = sensor_absent_reason_locked(mode);
        ok = false;
    } else {
        bool was_angle = (s_fm.mode == FLIGHT_MODE_ANGLE);
        bool was_assisted = (!was_angle && s_fm.assisted_active);
        state_t st = s_fm.last_state;
        bool airborne = s_fm.armed && (s_fm.flying || st.position.z > FM_GROUND_Z_M);
        s_fm.mode = mode;
        s_fm.sensor_bad = false;
        s_fm.touchdown_tracking = false;
        if (mode == FLIGHT_MODE_ANGLE) {
            s_fm.assisted_active = false;
            s_fm.sensor_grace_until_ms = 0;
        } else {
            if (!was_assisted) {
                s_fm.x_target = clampf(st.position.x,
                                       s_fm.origin_x - FM_XY_RADIUS_M,
                                       s_fm.origin_x + FM_XY_RADIUS_M);
                s_fm.y_target = clampf(st.position.y,
                                       s_fm.origin_y - FM_XY_RADIUS_M,
                                       s_fm.origin_y + FM_XY_RADIUS_M);
                s_fm.z_target = clampf(st.position.z, 0.0f, FM_HEIGHT_MAX_M);
                s_fm.yaw_target_deg = wrap_deg(st.attitude.yaw);
                s_fm.assisted_active = airborne;
            } else {
                if (mode == FLIGHT_MODE_POSITION) {
                    s_fm.x_target = clampf(st.position.x,
                                           s_fm.origin_x - FM_XY_RADIUS_M,
                                           s_fm.origin_x + FM_XY_RADIUS_M);
                    s_fm.y_target = clampf(st.position.y,
                                           s_fm.origin_y - FM_XY_RADIUS_M,
                                           s_fm.origin_y + FM_XY_RADIUS_M);
                }
                s_fm.z_target = clampf(s_fm.z_target, 0.0f, FM_HEIGHT_MAX_M);
                s_fm.assisted_active = true;
            }
            if (s_fm.armed) {
                s_fm.sensor_grace_until_ms = takeoff_grace_until(now_ms());
                ESP_LOGI(TAG, "Takeoff grace %u ms", (unsigned)FM_TAKEOFF_GRACE_MS);
            } else {
                s_fm.sensor_grace_until_ms = 0;
            }
        }
        ESP_LOGI(TAG, "Mode -> %s", flight_mode_id_name(mode));
    }
    fm_unlock();
    if (reason != NULL) *reason = why;
    return ok;
}

bool flight_mode_unlock(const char **reason)
{
    const char *why = "";
    bool ok = true;
    if (reason != NULL) *reason = "";
    if (!s_initialized) {
        if (reason) *reason = "not_ready";
        return false;
    }
    fm_lock();
    if (!s_fm.ready) {
        why = "not_ready";
        ok = false;
    } else if (s_fm.auto_land) {
        why = "auto_land";
        ok = false;
    } else if (!s_fm.armed) {
        if (!sensors_present_for_mode_locked(s_fm.mode)) {
            why = sensor_absent_reason_locked(s_fm.mode);
            ok = false;
        } else if (!s_fm.sticks_received) {
            why = "no_stick_input";
            ok = false;
        } else if (!sticks_valid_for_arm(s_fm.mode, &s_fm.sticks)) {
            why = (s_fm.mode == FLIGHT_MODE_ANGLE) ? "throttle_low_and_sticks_center" : "sticks_center";
            ok = false;
        } else {
            s_fm.armed = true;
            s_fm.locked = false;
            systemSetArmed(true);
            s_fm.auto_land = false;
            s_fm.land_reason = FLIGHT_LAND_REASON_NONE;
            s_fm.assisted_active = false;
            s_fm.flying = false;
            s_fm.sensor_bad = false;
            s_fm.touchdown_tracking = false;
            s_fm.sensor_grace_until_ms = 0;
            s_fm.z_target = clampf(s_fm.last_state.position.z, 0.0f, FM_HEIGHT_MAX_M);
            s_fm.x_target = s_fm.last_state.position.x;
            s_fm.y_target = s_fm.last_state.position.y;
            s_fm.origin_x = s_fm.last_state.position.x;
            s_fm.origin_y = s_fm.last_state.position.y;
            s_fm.yaw_target_deg = wrap_deg(s_fm.last_state.attitude.yaw);
            uint32_t now = now_ms();
            s_fm.last_stick_ms = now;
            if (s_fm.mode != FLIGHT_MODE_ANGLE) {
                s_fm.sensor_grace_until_ms = takeoff_grace_until(now);
                ESP_LOGI(TAG, "Takeoff grace %u ms",
                         (unsigned)FM_TAKEOFF_GRACE_MS);
            }
            ESP_LOGI(TAG, "Unlocked (mode=%s)", flight_mode_id_name(s_fm.mode));
        }
    }
    fm_unlock();
    if (reason != NULL) *reason = why;
    return ok;
}

void flight_mode_lock(void)
{
    if (!s_initialized) {
        return;
    }
    fm_lock();
    s_fm.armed = false;
    s_fm.locked = true;
    systemSetArmed(false);
    s_fm.auto_land = false;
    s_fm.assisted_active = false;
    s_fm.flying = false;
    s_fm.sensor_bad = false;
    s_fm.sensor_grace_until_ms = 0;
    s_fm.touchdown_tracking = false;
    s_fm.land_reason = FLIGHT_LAND_REASON_NONE;
    s_fm.z_target = clampf(s_fm.last_state.position.z, 0.0f, FM_HEIGHT_MAX_M);
    ESP_LOGW(TAG, "Locked");
    fm_unlock();
}

void flight_mode_set_sticks(const flight_sticks_t *sticks)
{
    if (!s_initialized || sticks == NULL) {
        return;
    }
    fm_lock();
    s_fm.sticks.thr = clampf(sticks->thr, -1.0f, 1.0f);
    s_fm.sticks.yaw = clampf(sticks->yaw, -1.0f, 1.0f);
    s_fm.sticks.pitch = clampf(sticks->pitch, -1.0f, 1.0f);
    s_fm.sticks.roll = clampf(sticks->roll, -1.0f, 1.0f);
    s_fm.sticks_received = true;
    s_fm.last_stick_ms = now_ms();
    fm_unlock();
}

void flight_mode_take_over(void)
{
    if (!s_initialized) {
        return;
    }
    fm_lock();
    s_fm.text_api_killed = true;
    if (s_fm.text_api_session_active) {
        s_fm.text_api_session_active = false;
        if (s_fm.armed) {
            if (s_fm.tof_valid && s_fm.flow_valid) {
                s_fm.mode = FLIGHT_MODE_POSITION;
                s_fm.x_target = s_fm.last_state.position.x;
                s_fm.y_target = s_fm.last_state.position.y;
                s_fm.z_target = clampf(s_fm.last_state.position.z, 0.0f, FM_HEIGHT_MAX_M);
                s_fm.yaw_target_deg = wrap_deg(s_fm.last_state.attitude.yaw);
                s_fm.assisted_active = s_fm.flying || s_fm.last_state.position.z > FM_GROUND_Z_M;
                s_fm.sensor_bad = false;
            } else {
                start_auto_land_locked(FLIGHT_LAND_REASON_SENSOR, now_ms());
            }
        }
    }
    ESP_LOGI(TAG, "Text API killed");
    fm_unlock();
}

void flight_mode_restart_text_api(void)
{
    if (!s_initialized) {
        return;
    }
    fm_lock();
    s_fm.text_api_killed = false;
    s_fm.text_api_session_active = false;
    ESP_LOGI(TAG, "Text API restarted (awaiting command handshake)");
    fm_unlock();
}

bool flight_mode_text_api_killed(void)
{
    bool killed = false;
    if (s_initialized) {
        fm_lock();
        killed = s_fm.text_api_killed;
        fm_unlock();
    }
    return killed;
}

void flight_mode_notify_text_api_session(bool active)
{
    if (!s_initialized) {
        return;
    }
    fm_lock();
    s_fm.text_api_session_active = active && !s_fm.text_api_killed;
    fm_unlock();
}

void flight_mode_get_status(flight_mode_status_t *out)
{
    if (out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));
    if (!s_initialized) {
        out->mode = FLIGHT_MODE_ANGLE;
        out->max_height_m = FM_HEIGHT_MAX_M;
        out->heartbeat_age_ms = UINT32_MAX;
        return;
    }
    fm_lock();
    out->mode = s_fm.mode;
    out->armed = s_fm.armed;
    out->auto_land = s_fm.auto_land;
    out->land_reason = s_fm.land_reason;
    out->text_api_killed = s_fm.text_api_killed;
    out->text_api_session_active = s_fm.text_api_session_active;
    out->flying = s_fm.flying;
    out->ready = s_fm.ready;
    out->tof_valid = s_fm.tof_valid;
    out->flow_valid = s_fm.flow_valid;
    out->tof_present = s_fm.tof_present;
    out->flow_present = s_fm.flow_present;
    out->roll_deg = s_fm.last_state.attitude.roll;
    out->pitch_deg = s_fm.last_state.attitude.pitch;
    out->yaw_deg = s_fm.last_state.attitude.yaw;
    out->x_m = s_fm.last_state.position.x;
    out->y_m = s_fm.last_state.position.y;
    out->z_m = s_fm.last_state.position.z;
    out->vx_mps = s_fm.last_state.velocity.x;
    out->vy_mps = s_fm.last_state.velocity.y;
    out->vz_mps = s_fm.last_state.velocity.z;
    out->tof_m = s_fm.tof_valid ? s_fm.tof_m : 0.0f;
    out->max_height_m = FM_HEIGHT_MAX_M;
    if (s_fm.sticks_received) {
        uint32_t age = now_ms() - s_fm.last_stick_ms;
        out->heartbeat_age_ms = age;
        out->heartbeat_ok = age <= FM_LINK_TIMEOUT_MS;
    } else {
        out->heartbeat_age_ms = UINT32_MAX;
        out->heartbeat_ok = false;
    }
    fm_unlock();
}

bool flight_mode_is_armed(void)
{
    bool armed = false;
    if (s_initialized) {
        fm_lock();
        armed = s_fm.armed;
        fm_unlock();
    }
    return armed;
}

bool flight_mode_is_locked(void)
{
    bool locked = true;
    if (s_initialized) {
        fm_lock();
        locked = s_fm.locked;
        fm_unlock();
    }
    return locked;
}

const char *flight_mode_id_name(flight_mode_id_t mode)
{
    switch (mode) {
    case FLIGHT_MODE_ANGLE: return "angle";
    case FLIGHT_MODE_HEIGHT: return "height";
    case FLIGHT_MODE_POSITION: return "position";
    default: return "unknown";
    }
}
