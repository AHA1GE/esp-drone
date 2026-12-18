#pragma once

#include <stdint.h>

#define FLASHLOG_MAGIC          0x31474C45u  /* "ELG1" */
#define FLASHLOG_RECORD_MAGIC   0x31474F4Cu  /* "LOG1" */
#define FLASHLOG_SAMPLE_HZ      10
#define FLASHLOG_DURATION_S     60
#define FLASHLOG_MAX_RECORDS    (FLASHLOG_SAMPLE_HZ * FLASHLOG_DURATION_S)

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t version;
    uint16_t rec_size;
    uint32_t status;      /* 1 = in progress, 2 = done */
    uint32_t count;
    uint32_t sample_hz;
    uint32_t bytes;
} flashlog_hdr_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint32_t tick_ms;
    float px, py, pz;
    float vx, vy, vz;
    float sp_vx, sp_vy, sp_vz;
    float roll, pitch, yaw;
    float thrust;
    float acc_x, acc_y, acc_z;
    float gyro_x, gyro_y, gyro_z;
    int16_t ctrl_roll, ctrl_pitch, ctrl_yaw;
    int16_t flow_dx, flow_dy;
    uint16_t flow_shutter;
    uint16_t range_mm;
    uint8_t flow_motion, flow_outlier, flow_squal;
    uint8_t reserved[3];
} flashlog_record_t;

/* Call early in app_main: dumps any stored log over UART0. The stored log is
 * kept intact until flashLogStart() begins a new capture session. */
void flashLogInit(void);

/* Request a new 60 s capture on the next arm. Set by flight_mode when arming;
 * the stabilizer calls flashLogStart() once setpoints start. Requesting does
 * not erase the previous log until the new capture actually starts. */
void flashLogRequestCapture(void);

/* Start a requested capture session (erases the previous log). Safe to call
 * repeatedly; only an active session or a pending request is honoured. */
void flashLogStart(void);

/* Enqueue one record (non-blocking). Records are accepted until
 * FLASHLOG_MAX_RECORDS have been stored. */
void flashLogRecord(const flashlog_record_t *rec);

/* Diagnostic bytes copied into flashlog_record_t.reserved[3] of each sample:
 *   [0] bits 0-3: last auto-land reason (0 none, 1 sensor, 2 link, 3 Wi-Fi,
 *                 4 take over, 5 Tello, 6 API start); bits 4-5: flight mode
 *   [1] flags: b0 armed, b1 auto_land, b2 tof_valid, b3 flow_valid,
 *              b4 sensor_bad, b5 link heartbeat ok, b6 text API session,
 *              b7 text API killed
 *   [2] link heartbeat age / 40 ms (saturates at 255 = ~10.2 s)
 */
void flashLogSetDiag(uint8_t d0, uint8_t d1, uint8_t d2);
void flashLogFillReserved(uint8_t out[3]);
