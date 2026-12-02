
#include "barcode_handler.h"
#include "barcode_processor.h"
#include "gm65_uart.h"
#include "cart_manager.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"
#include <string.h>

static const char *TAG = "BARCODE_HANDLER";

/* GM65 continuous mode can emit the same scan more than once. */
#define GM65_DUPLICATE_COOLDOWN_US (1500LL * 1000LL)
static char last_barcode[BARCODE_MAX_LENGTH + 1];
static int64_t last_barcode_time_us = 0;

/* Process a scanned barcode using the shared shopping cart. */
void barcode_handler_process(const char *barcode)
{
    if (barcode == NULL || barcode[0] == '\0') {
        ESP_LOGW(TAG, "Invalid barcode received");
        return;
    }

    ESP_LOGI(TAG, "Barcode received: %s", barcode);

    esp_err_t err = cart_add_barcode(barcode);

    if (err == ESP_OK) {

        cart_summary_t summary;

        if (cart_get_summary(&summary) == ESP_OK) {

            ESP_LOGI(TAG, "Product added successfully");

            ESP_LOGI(TAG, "Cart items: %u",
                     (unsigned int)summary.item_count);

            ESP_LOGI(TAG, "Cart total: %llu.%02llu",
                     (unsigned long long)(summary.total_cents / 100U),
                     (unsigned long long)(summary.total_cents % 100U));
        }

    } else if (err == ESP_ERR_NOT_FOUND) {

        ESP_LOGW(TAG, "Product not found: %s", barcode);

    } else {

        ESP_LOGE(TAG, "Could not add product: %s",
                 esp_err_to_name(err));
    }
}

/* Barcode processor callback. */
static void barcode_callback(const char *barcode)
{
    int64_t now_us = esp_timer_get_time();
    if (strcmp(barcode, last_barcode) == 0 &&
        now_us - last_barcode_time_us < GM65_DUPLICATE_COOLDOWN_US) {
        ESP_LOGI(TAG, "Ignoring repeated scan during cooldown");
        return;
    }

    strlcpy(last_barcode, barcode, sizeof(last_barcode));
    last_barcode_time_us = now_us;
    barcode_handler_process(barcode);
}

/* GM65 UART receiving task. */
static void gm65_receive_task(void *pvParameters)
{
    uint8_t buffer[128];

    while (1) {

        int bytes_read = gm65_uart_read(
            buffer,
            sizeof(buffer),
            100
        );

        if (bytes_read > 0) {

            barcode_processor_feed(
                buffer,
                (size_t)bytes_read
            );
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/* Initialize barcode processing and GM65 UART. */
void barcode_handler_init(void)
{
    esp_err_t processor_err =
        barcode_processor_init(barcode_callback);

    if (processor_err != ESP_OK) {
        ESP_LOGE(TAG, "Barcode processor initialization failed: %s",
                 esp_err_to_name(processor_err));
        return;
    }

    /*
     * Provisional baud rate: 9600.
     * Verify against the actual GM65 configuration.
     */
    if (gm65_uart_init(GM65_DEFAULT_BAUD) != ESP_OK) {

        ESP_LOGE(TAG, "GM65 UART initialization failed");
        return;
    }

    if (xTaskCreate(
        gm65_receive_task,
        "gm65_receive",
        4096,
        NULL,
        5,
        NULL
    ) != pdPASS) {

        ESP_LOGE(TAG, "Could not create GM65 receive task");
    }
}
