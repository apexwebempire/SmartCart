
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <errno.h>

#include "sd_card.h"
#include "pin_config.h"
#include "spi_bus_manager.h"

#include "driver/gpio.h"
#include "driver/spi_common.h"
#include "driver/sdspi_host.h"

#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define SD_MOUNT_POINT       "/sdcard"
#define SD_MAX_FILES         5
#define SD_ALLOCATION_UNIT   (16 * 1024)
#define SD_MOUNT_ATTEMPTS    3

static const char *TAG = "SD_CARD";

static sdmmc_card_t *card = NULL;
static bool mounted = false;

bool sd_card_is_mounted(void)
{
    return mounted;
}

static esp_err_t ensure_products_directory(void)
{
    const char *path = SD_MOUNT_POINT "/products";

    if (mkdir(path, 0775) != 0 && errno != EEXIST) {
        ESP_LOGE(TAG, "Failed to create products directory: %d", errno);
        return ESP_FAIL;
    }

    struct stat path_stat;
    if (stat(path, &path_stat) != 0 || !S_ISDIR(path_stat.st_mode)) {
        ESP_LOGE(TAG, "Product catalogue path is not a directory");
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Product directory ready.");
    return ESP_OK;
}

esp_err_t sd_card_init(void)
{
    if (mounted) {
        return ensure_products_directory();
    }

    /*
     * Keep both BU03 modules inactive before
     * initializing the SD card.
     */
    gpio_config_t cs_config = {
        .pin_bit_mask =
            (1ULL << PIN_UWB1_CS) |
            (1ULL << PIN_UWB2_CS),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    ESP_ERROR_CHECK(gpio_config(&cs_config));
    ESP_ERROR_CHECK(gpio_set_level(PIN_UWB1_CS, 1));
    ESP_ERROR_CHECK(gpio_set_level(PIN_UWB2_CS, 1));

    /*
     * Configure the MicroSD CS as inactive.
     */
    gpio_config_t sd_cs_config = {
        .pin_bit_mask = (1ULL << PIN_SD_CS),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    ESP_ERROR_CHECK(gpio_config(&sd_cs_config));
    ESP_ERROR_CHECK(gpio_set_level(PIN_SD_CS, 1));

    /* Request the centralized SPI2 bus for the SD card. */
    esp_err_t err = spi_bus_manager_init();
    if (err != ESP_OK) return err;


    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    host.slot = SPI2_HOST;
    host.max_freq_khz = 1000;

    sdspi_device_config_t slot_config =
        SDSPI_DEVICE_CONFIG_DEFAULT();

    slot_config.host_id = SPI2_HOST;
    slot_config.gpio_cs = PIN_SD_CS;

    esp_vfs_fat_mount_config_t mount_config = {
        .format_if_mount_failed = false,
        .max_files = SD_MAX_FILES,
        .allocation_unit_size = SD_ALLOCATION_UNIT
    };

    for (int attempt = 1; attempt <= SD_MOUNT_ATTEMPTS; ++attempt) {
        err = esp_vfs_fat_sdspi_mount(
            SD_MOUNT_POINT,
            &host,
            &slot_config,
            &mount_config,
            &card
        );

        if (err == ESP_OK) break;

        ESP_LOGW(TAG, "MicroSD mount attempt %d/%d failed: %s",
                 attempt, SD_MOUNT_ATTEMPTS, esp_err_to_name(err));
        if (attempt < SD_MOUNT_ATTEMPTS) {
            vTaskDelay(pdMS_TO_TICKS(500));
        }
    }

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "MicroSD mount failed after %d attempts",
                 SD_MOUNT_ATTEMPTS);
        return err;
    }

    mounted = true;

    err = ensure_products_directory();
    if (err != ESP_OK) {
        esp_err_t unmount_err = esp_vfs_fat_sdcard_unmount(
            SD_MOUNT_POINT, card
        );

        if (unmount_err == ESP_OK) {
            card = NULL;
            mounted = false;
        } else {
            ESP_LOGE(TAG, "Failed to unmount after catalogue directory error: %s",
                     esp_err_to_name(unmount_err));
        }

        return err;
    }

    ESP_LOGI(TAG, "MicroSD mounted successfully");
    sdmmc_card_print_info(stdout, card);

    return ESP_OK;
}

esp_err_t sd_card_write_text(const char *path,
                             const char *text)
{
    if (!mounted || path == NULL || text == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    FILE *file = fopen(path, "w");

    if (file == NULL) {
        ESP_LOGE(TAG, "Cannot open file for writing: %s", path);
        return ESP_FAIL;
    }

    size_t length = strlen(text);
    size_t written = fwrite(text, 1, length, file);
    int close_result = fclose(file);

    if (written != length) {
        ESP_LOGE(TAG, "Incomplete file write");
        return ESP_FAIL;
    }

    if (close_result != 0) {
        ESP_LOGE(TAG, "Failed to close file after writing: %s", path);
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "File written: %s", path);
    return ESP_OK;
}

esp_err_t sd_card_read_text(const char *path,
                            char *buffer,
                            size_t buffer_size)
{
    if (!mounted || path == NULL ||
        buffer == NULL || buffer_size == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    FILE *file = fopen(path, "r");

    if (file == NULL) {
        ESP_LOGE(TAG, "Cannot open file: %s", path);
        return ESP_FAIL;
    }

    size_t count = fread(buffer, 1, buffer_size - 1, file);
    buffer[count] = 0;

    int read_error = ferror(file);
    int truncated = 0;

    if (!read_error && count == buffer_size - 1) {
        int next_character = fgetc(file);
        if (next_character != EOF) {
            truncated = 1;
        } else if (ferror(file)) {
            read_error = 1;
        }
    }

    int close_result = fclose(file);

    if (read_error) {
        ESP_LOGE(TAG, "Failed while reading file: %s", path);
        return ESP_FAIL;
    }

    if (truncated) {
        ESP_LOGE(TAG, "File is larger than the read buffer: %s", path);
        return ESP_ERR_INVALID_SIZE;
    }

    if (close_result != 0) {
        ESP_LOGE(TAG, "Failed to close file after reading: %s", path);
        return ESP_FAIL;
    }

    return ESP_OK;
}
