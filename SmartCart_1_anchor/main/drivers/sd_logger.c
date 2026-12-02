#include <stdbool.h>
#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "driver/sdspi_host.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "board_config.h"
#include "sd_logger.h"
#include "spi_bus_manager.h"

#define SD_MOUNT_POINT "/sdcard"
#define SD_LOG_PATH SD_MOUNT_POINT "/smartcrt.csv"
#define SD_QUEUE_LENGTH 32
#define SD_EVENT_TEXT_MAX 128
#define SD_WRITER_STACK 4096
#define SD_WRITER_PRIORITY 3
#define SD_SPI_MAX_TRANSFER 4096

static const char *TAG = "sd_logger";
static QueueHandle_t event_queue;
static sdmmc_card_t *card;
static bool ready;

typedef struct {
    uint64_t uptime_ms;
    char type[16];
    char name[24];
    char value[SD_EVENT_TEXT_MAX];
} sd_event_t;

static void csv_write_text(FILE *file, const char *text)
{
    fputc('"', file);
    for (const char *p = text; *p; ++p) {
        if (*p == '"') fputc('"', file);
        fputc(*p, file);
    }
    fputc('"', file);
}

static void write_event(FILE *file, const sd_event_t *event)
{
    fprintf(file, "%llu,", (unsigned long long)event->uptime_ms);
    csv_write_text(file, event->type);
    fputc(',', file);
    csv_write_text(file, event->name);
    fputc(',', file);
    csv_write_text(file, event->value);
    fputc('\n', file);
}

static void sd_writer_task(void *arg)
{
    (void)arg;
    sd_event_t event;
    FILE *file = fopen(SD_LOG_PATH, "a");
    TickType_t last_flush = xTaskGetTickCount();
    if (file == NULL) {
        ESP_LOGE(TAG, "could not open %s for append at writer startup", SD_LOG_PATH);
    }

    for (;;) {
        if (xQueueReceive(event_queue, &event, pdMS_TO_TICKS(250)) == pdTRUE) {
            if (file == NULL) {
                file = fopen(SD_LOG_PATH, "a");
                if (file == NULL) {
                    ESP_LOGE(TAG, "could not open %s for append", SD_LOG_PATH);
                    vTaskDelay(pdMS_TO_TICKS(1000));
                    continue;
                }
                last_flush = xTaskGetTickCount();
            }

            write_event(file, &event);
            while (xQueueReceive(event_queue, &event, 0) == pdTRUE) {
                write_event(file, &event);
            }
        }

        if (file != NULL &&
            (TickType_t)(xTaskGetTickCount() - last_flush) >= pdMS_TO_TICKS(1000)) {
            if (fflush(file) != 0) {
                ESP_LOGE(TAG, "flush failed for %s; reopening on next event", SD_LOG_PATH);
                (void)fclose(file);
                file = NULL;
            }
            last_flush = xTaskGetTickCount();
        }
    }
}

static esp_err_t prepare_log_file(void)
{
    FILE *file = fopen(SD_LOG_PATH, "a+");
    if (file == NULL) {
        const int saved_errno = errno;
        ESP_LOGE(TAG, "fopen(%s, a+) failed: errno=%d (%s)", SD_LOG_PATH, saved_errno, strerror(saved_errno));
        return ESP_FAIL;
    }

    esp_err_t result = ESP_OK;
    if (fseek(file, 0, SEEK_END) != 0) {
        const int saved_errno = errno;
        ESP_LOGE(TAG, "fseek(%s) failed: errno=%d (%s)", SD_LOG_PATH, saved_errno, strerror(saved_errno));
        result = ESP_FAIL;
    } else {
        const long end_position = ftell(file);
        if (end_position < 0) {
            const int saved_errno = errno;
            ESP_LOGE(TAG, "ftell(%s) failed: errno=%d (%s)", SD_LOG_PATH, saved_errno, strerror(saved_errno));
            result = ESP_FAIL;
        } else if (end_position == 0) {
            if (fputs("uptime_ms,event,name,value\n", file) < 0 || fflush(file) != 0) {
                const int saved_errno = errno;
                ESP_LOGE(TAG, "writing CSV header failed: errno=%d (%s)", saved_errno, strerror(saved_errno));
                result = ESP_FAIL;
            }
        }
    }
    if (fclose(file) != 0) {
        const int saved_errno = errno;
        ESP_LOGE(TAG, "fclose(%s) failed: errno=%d (%s)", SD_LOG_PATH, saved_errno, strerror(saved_errno));
        result = ESP_FAIL;
    }
    return result;
}
static void cleanup_mount(void)
{
    if (card != NULL) {
        (void)esp_vfs_fat_sdcard_unmount(SD_MOUNT_POINT, card);
        card = NULL;
    }
}

esp_err_t sd_logger_init(void)
{
    if (ready) return ESP_OK;

    const gpio_config_t cs_cfg = {
        .pin_bit_mask = 1ULL << SD_CS_PIN,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&cs_cfg);
    if (err != ESP_OK) return err;
    err = gpio_set_level(SD_CS_PIN, 1);
    if (err != ESP_OK) return err;

    esp_err_t bus_err = spi_bus_manager_init();
    if (bus_err != ESP_OK) return bus_err;

    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    host.slot = SMARTCART_SPI_HOST;
    host.max_freq_khz = SDMMC_FREQ_PROBING;
    sdspi_device_config_t slot_cfg = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot_cfg.gpio_cs = SD_CS_PIN;
    slot_cfg.host_id = host.slot;
    const esp_vfs_fat_mount_config_t mount_cfg = {
        .format_if_mount_failed = false,
        .max_files = 4,
        .allocation_unit_size = 16 * 1024,
    };
    err = esp_vfs_fat_sdspi_mount(SD_MOUNT_POINT, &host, &slot_cfg, &mount_cfg, &card);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "SD card mount failed (%s); card was not formatted", esp_err_to_name(err));
        return err;
    }
    sdmmc_card_print_info(stdout, card);

    err = prepare_log_file();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "could not prepare %s", SD_LOG_PATH);
        cleanup_mount();
        return err;
    }

    event_queue = xQueueCreate(SD_QUEUE_LENGTH, sizeof(sd_event_t));
    if (event_queue == NULL) {
        cleanup_mount();
        return ESP_ERR_NO_MEM;
    }
    if (xTaskCreate(sd_writer_task, "sd_logger", SD_WRITER_STACK, NULL,
                    SD_WRITER_PRIORITY, NULL) != pdPASS) {
        vQueueDelete(event_queue);
        event_queue = NULL;
        cleanup_mount();
        return ESP_ERR_NO_MEM;
    }

    ready = true;
    ESP_LOGI(TAG, "mounted; appending CSV events to %s", SD_LOG_PATH);
    return ESP_OK;
}

bool sd_logger_is_ready(void)
{
    return ready;
}

static esp_err_t enqueue_event(const char *type, const char *name, const char *value)
{
    if (!ready || event_queue == NULL) return ESP_ERR_INVALID_STATE;
    sd_event_t event = { .uptime_ms = (uint64_t)(esp_timer_get_time() / 1000) };
    (void)snprintf(event.type, sizeof(event.type), "%s", type);
    (void)snprintf(event.name, sizeof(event.name), "%s", name);
    (void)snprintf(event.value, sizeof(event.value), "%s", value);
    return xQueueSend(event_queue, &event, 0) == pdTRUE ? ESP_OK : ESP_ERR_TIMEOUT;
}

esp_err_t sd_logger_log_sensor(const char *sensor_name, esp_err_t result, uint32_t distance_cm)
{
    if (sensor_name == NULL) return ESP_ERR_INVALID_ARG;
    char value[SD_EVENT_TEXT_MAX];
    if (result == ESP_OK) {
        (void)snprintf(value, sizeof(value), "%lu cm", (unsigned long)distance_cm);
        return enqueue_event("sensor", sensor_name, value);
    }
    (void)snprintf(value, sizeof(value), "%s", esp_err_to_name(result));
    return enqueue_event("sensor_error", sensor_name, value);
}

esp_err_t sd_logger_log_barcode(const char *barcode)
{
    if (barcode == NULL) return ESP_ERR_INVALID_ARG;
    return enqueue_event("barcode", "GM65", barcode);
}



esp_err_t sd_logger_log_text(const char *type, const char *value)
{
    if (type == NULL || value == NULL) return ESP_ERR_INVALID_ARG;
    return enqueue_event(type, "cart", value);
}

esp_err_t sd_logger_log_uwb_round(uint32_t cart_cm, uint16_t sequence, bool pose_valid,
                                  uint32_t phone_cm, int16_t azimuth_ddeg, int16_t elevation_ddeg,
                                  uint16_t heading_ddeg, uint8_t heading_accuracy, uint8_t flags,
                                  uint32_t pose_age_ms)
{
    char value[SD_EVENT_TEXT_MAX];
    if (!pose_valid) {
        (void)snprintf(value, sizeof(value), "seq=%u cart_cm=%lu pose=none",
                       (unsigned)sequence, (unsigned long)cart_cm);
    } else {
        /* Integer 0.1-degree values keep the line short; 32767 / 65535 mean "not available". */
        (void)snprintf(value, sizeof(value),
                       "seq=%u cart_cm=%lu phone_cm=%lu az_dd=%d el_dd=%d head_dd=%u acc=%u fl=%u age_ms=%lu",
                       (unsigned)sequence, (unsigned long)cart_cm, (unsigned long)phone_cm,
                       (int)azimuth_ddeg, (int)elevation_ddeg, (unsigned)heading_ddeg,
                       (unsigned)heading_accuracy, (unsigned)flags, (unsigned long)pose_age_ms);
    }
    return enqueue_event("uwb_round", "BU03", value);
}

esp_err_t sd_logger_log_uwb_distance(uint32_t distance_cm, uint32_t session_id, uint16_t sequence)
{
    char value[SD_EVENT_TEXT_MAX];
    (void)snprintf(value, sizeof(value), "session=0x%08lX seq=%u distance=%lu cm",
                   (unsigned long)session_id, (unsigned)sequence, (unsigned long)distance_cm);
    return enqueue_event("uwb_range", "BU03", value);
}
