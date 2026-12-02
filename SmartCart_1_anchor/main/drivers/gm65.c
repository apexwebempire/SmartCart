#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "esp_log.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "board_config.h"
#include "gm65.h"
#include "sd_logger.h"
#include "product_catalog.h"

#define GM65_LINE_MAX 128
#define GM65_TASK_STACK 3072
#define GM65_TASK_PRIORITY 4

static const char *TAG = "gm65";
static bool initialized;
static bool reader_started;

static void log_barcode_line(const uint8_t *line, size_t length)
{
    if (length == 0) return;
    char printable[GM65_LINE_MAX];
    const size_t count = length < sizeof(printable) - 1 ? length : sizeof(printable) - 1;
    for (size_t i = 0; i < count; ++i) {
        const uint8_t ch = line[i];
        printable[i] = (ch >= 0x20 && ch <= 0x7E) ? (char)ch : '.';
    }
    printable[count] = '\0';
    ESP_LOGI(TAG, "barcode data (%u bytes): %s", (unsigned)count, printable);
    (void)sd_logger_log_barcode(printable);
    char description[112];
    const esp_err_t result = product_catalog_add_scan(printable, description, sizeof(description));
    if (result == ESP_OK) ESP_LOGI(TAG, "cart item: %s", description);
    else if (result == ESP_ERR_NOT_FOUND) ESP_LOGW(TAG, "unknown barcode %s; not added to cart", printable);
    else if (result == ESP_ERR_INVALID_STATE) ESP_LOGW(TAG, "catalogue unavailable; barcode %s was not added", printable);
    else ESP_LOGW(TAG, "barcode %s not added to cart: %s", printable, esp_err_to_name(result));
}

static void gm65_reader_task(void *arg)
{
    (void)arg;
    uint8_t incoming[32];
    uint8_t line[GM65_LINE_MAX];
    size_t used = 0;

    for (;;) {
        const int received = uart_read_bytes(GM65_UART_NUM, incoming, sizeof(incoming), pdMS_TO_TICKS(250));
        if (received <= 0) continue;
        for (int i = 0; i < received; ++i) {
            const uint8_t ch = incoming[i];
            if (ch == '\r' || ch == '\n') {
                log_barcode_line(line, used);
                used = 0;
            } else if (used < sizeof(line)) {
                line[used++] = ch;
            } else {
                ESP_LOGW(TAG, "barcode line exceeded %u bytes; discarding partial line", (unsigned)sizeof(line));
                used = 0;
            }
        }
    }
}

esp_err_t gm65_init(void)
{
    if (initialized) return ESP_OK;
    const uart_config_t config = {
        .baud_rate = GM65_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t err = uart_param_config(GM65_UART_NUM, &config);
    if (err != ESP_OK) return err;
    err = uart_set_pin(GM65_UART_NUM, GM65_TX_PIN, GM65_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) return err;
    err = uart_driver_install(GM65_UART_NUM, 512, 0, 0, NULL, 0);
    if (err != ESP_OK) return err;
    uart_flush_input(GM65_UART_NUM);
    initialized = true;
    ESP_LOGI(TAG, "UART%u ready at %u baud (RX GPIO%d, TX GPIO%d)",
             (unsigned)GM65_UART_NUM, GM65_BAUD_RATE, (int)GM65_RX_PIN, (int)GM65_TX_PIN);
    return ESP_OK;
}

esp_err_t gm65_start_reader(void)
{
    if (!initialized) return ESP_ERR_INVALID_STATE;
    if (reader_started) return ESP_OK;
    if (xTaskCreate(gm65_reader_task, "gm65_reader", GM65_TASK_STACK, NULL,
                    GM65_TASK_PRIORITY, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    reader_started = true;
    return ESP_OK;
}

