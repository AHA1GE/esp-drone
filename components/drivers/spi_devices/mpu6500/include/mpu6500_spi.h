#pragma once

#include <stdbool.h>
#include <stdint.h>

/** Initialize SPI bus/device and configure the MPU6500 (accel +-16g, gyro +-2000dps, DLPF ~98Hz, 1kHz ODR). */
bool mpu6500SpiInit(void);

/** Return true if the IMU is reachable and reports a valid WHO_AM_I. */
bool mpu6500SpiSelfTest(void);

/** Read accelerometer and gyroscope raw counts in one 14-byte burst. */
bool mpu6500SpiReadMotion(int16_t *ax, int16_t *ay, int16_t *az,
                          int16_t *gx, int16_t *gy, int16_t *gz);

/** Last read WHO_AM_I value (0 when not initialized). */
uint8_t mpu6500SpiWhoAmI(void);
