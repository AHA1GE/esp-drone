/*
 * Minimal MPU6500 SPI driver for the E1 Mini flight controller.
 *
 * The E1 Mini routes the MPU6500 to SPI (SCK=18, MISO=19, MOSI=23, CS=5) and
 * does not connect the IMU INT line, so sampling is timer driven in the
 * sensors task. The PMW3901 optical flow sensor shares the same SPI bus on
 * a separate chip-select (CONFIG_SPI_PIN_CS0).
 */
#include "mpu6500_spi.h"

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "deck_spi.h"

#include "sdkconfig.h"

#define MPU6500_REG_SMPLRT_DIV      0x19
#define MPU6500_REG_CONFIG          0x1A
#define MPU6500_REG_GYRO_CONFIG     0x1B
#define MPU6500_REG_ACCEL_CONFIG    0x1C
#define MPU6500_REG_ACCEL_CONFIG2   0x1D
#define MPU6500_REG_ACCEL_XOUT_H    0x3B
#define MPU6500_REG_USER_CTRL       0x6A
#define MPU6500_REG_PWR_MGMT_1      0x6B
#define MPU6500_REG_PWR_MGMT_2      0x6C
#define MPU6500_REG_WHO_AM_I        0x75

#define MPU6500_WHO_AM_I_6500       0x70
#define MPU6500_WHO_AM_I_9250       0x71
#define MPU6500_WHO_AM_I_9255       0x73

#if defined(CONFIG_TARGET_E1_MINI)
#define MPU6500_SPI_HOST            SPI3_HOST
#else
#define MPU6500_SPI_HOST            SPI2_HOST
#endif
#define MPU6500_SPI_CLOCK_HZ        (1 * 1000 * 1000)

static spi_device_handle_t s_dev;
static bool s_init = false;
static uint8_t s_who_am_i = 0;

static void mpu6500WriteReg(uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = { (uint8_t)(reg & 0x7F), value };
    spi_transaction_t t;
    memset(&t, 0, sizeof(t));
    t.length = sizeof(tx) * 8;
    t.tx_buffer = tx;
    /* Serialize with the PMW3901 which shares this bus and uses manual CS. */
    spiBeginTransaction(0);
    gpio_set_level(CONFIG_MPU_SPI_CS, 0);
    esp_err_t err = spi_device_polling_transmit(s_dev, &t);
    gpio_set_level(CONFIG_MPU_SPI_CS, 1);
    spiEndTransaction();
    if (err != ESP_OK) {
        ESP_LOGE("MPU6500", "write reg 0x%02X failed: %s", reg, esp_err_to_name(err));
    }
}

static void mpu6500ReadRegs(uint8_t reg, uint8_t *data, size_t len)
{
    uint8_t tx[16] = { 0 };
    uint8_t rx[16] = { 0 };
    if (len > sizeof(tx) - 1) {
        len = sizeof(tx) - 1;
    }
    tx[0] = (uint8_t)(reg | 0x80);
    spi_transaction_t t;
    memset(&t, 0, sizeof(t));
    t.length = (len + 1) * 8;
    t.tx_buffer = tx;
    t.rx_buffer = rx;
    spiBeginTransaction(0);
    gpio_set_level(CONFIG_MPU_SPI_CS, 0);
    esp_err_t err = spi_device_polling_transmit(s_dev, &t);
    gpio_set_level(CONFIG_MPU_SPI_CS, 1);
    spiEndTransaction();
    if (err != ESP_OK) {
        ESP_LOGE("MPU6500", "read reg 0x%02X failed: %s", reg, esp_err_to_name(err));
    }
    memcpy(data, rx + 1, len);
}

static uint8_t mpu6500ReadReg(uint8_t reg)
{
    uint8_t value = 0;
    mpu6500ReadRegs(reg, &value, 1);
    return value;
}

bool mpu6500SpiInit(void)
{
    if (s_init) {
        return true;
    }

    /* Deselect the PMW3901 (shared SPI bus) before touching the bus. */
    gpio_config_t pmw_cs_conf = {
        .pin_bit_mask = (1ULL << CONFIG_SPI_PIN_CS0),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = 1,
        .pull_down_en = 0,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&pmw_cs_conf);
    gpio_set_level(CONFIG_SPI_PIN_CS0, 1);

    /* Initializes the shared SPI bus and its mutex (also adds the PMW3901 device). */
    spiBegin();

    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = MPU6500_SPI_CLOCK_HZ,
        .mode = 3,
        .spics_io_num = -1,
        .queue_size = 1,
    };
    esp_err_t err = spi_bus_add_device(MPU6500_SPI_HOST, &devcfg, &s_dev);
    if (err != ESP_OK) {
        ESP_LOGE("MPU6500", "SPI device add failed: %s", esp_err_to_name(err));
        return false;
    }

    gpio_config_t cs_conf = {
        .pin_bit_mask = (1ULL << CONFIG_MPU_SPI_CS),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = 0,
        .pull_down_en = 0,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&cs_conf);
    gpio_set_level(CONFIG_MPU_SPI_CS, 1);

    vTaskDelay(pdMS_TO_TICKS(10));
    /* CS strobe to lock the Invensense device into SPI mode */
    gpio_set_level(CONFIG_MPU_SPI_CS, 0);
    vTaskDelay(pdMS_TO_TICKS(1));
    gpio_set_level(CONFIG_MPU_SPI_CS, 1);
    vTaskDelay(pdMS_TO_TICKS(1));

    /* Reset device */
    mpu6500WriteReg(MPU6500_REG_PWR_MGMT_1, 0x80);
    vTaskDelay(pdMS_TO_TICKS(100));

    s_who_am_i = mpu6500ReadReg(MPU6500_REG_WHO_AM_I);
    if (s_who_am_i != MPU6500_WHO_AM_I_6500 &&
        s_who_am_i != MPU6500_WHO_AM_I_9250 &&
        s_who_am_i != MPU6500_WHO_AM_I_9255) {
        ESP_LOGE("MPU6500", "unexpected WHO_AM_I: 0x%02X", s_who_am_i);
        spi_bus_remove_device(s_dev);
        s_dev = NULL;
        return false;
    }

    /* Wake up, PLL clock from X gyro */
    mpu6500WriteReg(MPU6500_REG_PWR_MGMT_1, 0x01);
    vTaskDelay(pdMS_TO_TICKS(10));
    mpu6500WriteReg(MPU6500_REG_PWR_MGMT_2, 0x00);
    /* Disable I2C interface when using SPI */
    mpu6500WriteReg(MPU6500_REG_USER_CTRL, 0x10);
    /* DLPF ~98Hz (gyro), 1kHz output rate */
    mpu6500WriteReg(MPU6500_REG_CONFIG, 0x02);
    mpu6500WriteReg(MPU6500_REG_SMPLRT_DIV, 0x00);
    /* Gyro +-2000 dps, Accel +-16 g */
    mpu6500WriteReg(MPU6500_REG_GYRO_CONFIG, 0x18);
    mpu6500WriteReg(MPU6500_REG_ACCEL_CONFIG, 0x18);
    mpu6500WriteReg(MPU6500_REG_ACCEL_CONFIG2, 0x02);
    vTaskDelay(pdMS_TO_TICKS(20));

    s_init = true;
    return true;
}

bool mpu6500SpiSelfTest(void)
{
    if (!s_init || s_dev == NULL) {
        return false;
    }
    uint8_t id = mpu6500ReadReg(MPU6500_REG_WHO_AM_I);
    return (id == MPU6500_WHO_AM_I_6500 ||
            id == MPU6500_WHO_AM_I_9250 ||
            id == MPU6500_WHO_AM_I_9255);
}

bool mpu6500SpiReadMotion(int16_t *ax, int16_t *ay, int16_t *az,
                          int16_t *gx, int16_t *gy, int16_t *gz)
{
    if (!s_init || s_dev == NULL) {
        return false;
    }
    uint8_t buf[14];
    mpu6500ReadRegs(MPU6500_REG_ACCEL_XOUT_H, buf, sizeof(buf));

    *ax = (int16_t)(((uint16_t)buf[0] << 8) | buf[1]);
    *ay = (int16_t)(((uint16_t)buf[2] << 8) | buf[3]);
    *az = (int16_t)(((uint16_t)buf[4] << 8) | buf[5]);
    *gx = (int16_t)(((uint16_t)buf[8] << 8) | buf[9]);
    *gy = (int16_t)(((uint16_t)buf[10] << 8) | buf[11]);
    *gz = (int16_t)(((uint16_t)buf[12] << 8) | buf[13]);
    return true;
}

uint8_t mpu6500SpiWhoAmI(void)
{
    return s_who_am_i;
}
