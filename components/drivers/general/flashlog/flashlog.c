#include "flashlog.h"

#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_partition.h"
#include "esp_log.h"
#include "esp_rom_serial_output.h"

static const char *TAG = "FLASHLOG";

#define FLASHLOG_PART_LABEL      "log"
#define FLASHLOG_PART_SUBTYPE    ((esp_partition_subtype_t)0x40)
#define FLASHLOG_HEADER_OFFSET   0
#define FLASHLOG_HEADER_SECTOR   0x1000
#define FLASHLOG_RECORDS_OFFSET  FLASHLOG_HEADER_SECTOR
#define FLASHLOG_REGION_SIZE     0x12000
#define FLASHLOG_QUEUE_LEN       32
#define FLASHLOG_BUF_SIZE        2048

static const esp_partition_t *s_part;
static QueueHandle_t s_queue;
static volatile bool s_ready;
static volatile bool s_capture_requested;
static volatile uint8_t s_diag[3];

void flashLogRequestCapture(void)
{
    s_capture_requested = true;
}

void flashLogSetDiag(uint8_t d0, uint8_t d1, uint8_t d2)
{
    s_diag[0] = d0;
    s_diag[1] = d1;
    s_diag[2] = d2;
}

void flashLogFillReserved(uint8_t out[3])
{
    out[0] = s_diag[0];
    out[1] = s_diag[1];
    out[2] = s_diag[2];
}

static void rawTx(const uint8_t *data, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        esp_rom_output_tx_one_char(data[i]);
        if ((i & 0xFF) == 0xFF) {
            /* Let the IDLE task run so the task watchdog does not fire mid-dump. */
            vTaskDelay(1);
        }
    }
}

static void rawTxStr(const char *s)
{
    rawTx((const uint8_t *)s, strlen(s));
}

static void flashLogWriterTask(void *arg)
{
    uint8_t buf[FLASHLOG_BUF_SIZE];
    size_t buf_len = 0;
    size_t flash_off = FLASHLOG_RECORDS_OFFSET;
    uint32_t count = 0;
    TickType_t last_flush = xTaskGetTickCount();
    flashlog_record_t rec;

    if (esp_partition_erase_range(s_part, 0, FLASHLOG_REGION_SIZE) != ESP_OK) {
        ESP_LOGE(TAG, "erase failed");
        s_ready = false;
        vTaskDelete(NULL);
        return;
    }
    flashlog_hdr_t hdr = {0};
    hdr.magic = FLASHLOG_MAGIC;
    hdr.version = 1;
    hdr.rec_size = sizeof(flashlog_record_t);
    hdr.status = 1;
    hdr.count = 0;
    hdr.sample_hz = FLASHLOG_SAMPLE_HZ;
    hdr.bytes = 0;
    esp_partition_write(s_part, FLASHLOG_HEADER_OFFSET, &hdr, sizeof(hdr));
    ESP_LOGI(TAG, "capture started (%d Hz, %d s)", FLASHLOG_SAMPLE_HZ, FLASHLOG_DURATION_S);

    while (count < FLASHLOG_MAX_RECORDS) {
        bool got = false;
        if (xQueueReceive(s_queue, &rec, pdMS_TO_TICKS(100)) == pdTRUE) {
            got = true;
            if (buf_len + sizeof(rec) > sizeof(buf)) {
                esp_err_t err = esp_partition_write(s_part, flash_off, buf, buf_len);
                if (err != ESP_OK) {
                    ESP_LOGE(TAG, "write failed at 0x%x: %s", (unsigned)flash_off, esp_err_to_name(err));
                    s_ready = false;
                    vTaskDelete(NULL);
                    return;
                }
                flash_off += buf_len;
                buf_len = 0;
                last_flush = xTaskGetTickCount();
            }
            memcpy(buf + buf_len, &rec, sizeof(rec));
            buf_len += sizeof(rec);
            count++;
        }

        if (buf_len > 0 && !got &&
            (xTaskGetTickCount() - last_flush) >= pdMS_TO_TICKS(500)) {
            esp_err_t err = esp_partition_write(s_part, flash_off, buf, buf_len);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "write failed at 0x%x: %s", (unsigned)flash_off, esp_err_to_name(err));
                s_ready = false;
                vTaskDelete(NULL);
                return;
            }
            flash_off += buf_len;
            buf_len = 0;
            last_flush = xTaskGetTickCount();
        }
    }

    if (buf_len > 0) {
        esp_partition_write(s_part, flash_off, buf, buf_len);
    }

    hdr = (flashlog_hdr_t){0};
    hdr.magic = FLASHLOG_MAGIC;
    hdr.version = 1;
    hdr.rec_size = sizeof(flashlog_record_t);
    hdr.status = 2;
    hdr.count = count;
    hdr.sample_hz = FLASHLOG_SAMPLE_HZ;
    hdr.bytes = count * sizeof(flashlog_record_t);

    esp_partition_erase_range(s_part, FLASHLOG_HEADER_OFFSET, FLASHLOG_HEADER_SECTOR);
    esp_partition_write(s_part, FLASHLOG_HEADER_OFFSET, &hdr, sizeof(hdr));
    ESP_LOGI(TAG, "capture done: %u records, %u bytes", (unsigned)count, (unsigned)hdr.bytes);
    s_ready = false;
    vTaskDelete(NULL);
}

void flashLogInit(void)
{
    if (s_ready) {
        return;
    }

    s_part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, FLASHLOG_PART_SUBTYPE, FLASHLOG_PART_LABEL);
    if (s_part == NULL) {
        ESP_LOGE(TAG, "log partition not found");
        return;
    }

    flashlog_hdr_t hdr;
    memset(&hdr, 0, sizeof(hdr));
    esp_err_t err = esp_partition_read(s_part, FLASHLOG_HEADER_OFFSET, &hdr, sizeof(hdr));
    if (err == ESP_OK && hdr.magic == FLASHLOG_MAGIC &&
        hdr.rec_size == sizeof(flashlog_record_t)) {
        uint32_t count = (hdr.status == 2 && hdr.count <= FLASHLOG_MAX_RECORDS)
                             ? hdr.count
                             : FLASHLOG_MAX_RECORDS;
        char line[96];
        int n = snprintf(line, sizeof(line), "\n#FLASHLOG_BEGIN %u %u %u\n",
                         (unsigned)count, (unsigned)sizeof(flashlog_record_t),
                         (unsigned)hdr.sample_hz);
        if (n > 0) {
            rawTx((const uint8_t *)line, (size_t)n);
        }
        uint8_t chunk[256];
        size_t total = (size_t)count * sizeof(flashlog_record_t);
        size_t off = 0;
        while (off < total) {
            size_t len = total - off;
            if (len > sizeof(chunk)) {
                len = sizeof(chunk);
            }
            if (esp_partition_read(s_part, FLASHLOG_RECORDS_OFFSET + off, chunk, len) != ESP_OK) {
                break;
            }
            rawTx(chunk, len);
            off += len;
        }
        rawTxStr("\n#FLASHLOG_END\n");
    }
}

void flashLogStart(void)
{
    if (s_ready || s_part == NULL) {
        return;
    }
    if (!s_capture_requested) {
        return;
    }
    s_capture_requested = false;
    s_queue = xQueueCreate(FLASHLOG_QUEUE_LEN, sizeof(flashlog_record_t));
    if (s_queue == NULL) {
        ESP_LOGE(TAG, "queue alloc failed");
        return;
    }
    if (xTaskCreate(flashLogWriterTask, "FLASHLOG", 8192, NULL, 2, NULL) != pdPASS) {
        ESP_LOGE(TAG, "task create failed");
        return;
    }
    s_ready = true;
}

void flashLogRecord(const flashlog_record_t *rec)
{
    if (!s_ready || rec == NULL) {
        return;
    }
    flashlog_record_t copy = *rec;
    copy.magic = FLASHLOG_RECORD_MAGIC;
    xQueueSend(s_queue, &copy, 0);
}
