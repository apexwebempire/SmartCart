
#include "gm65_uart.h"
#include "pin_config.h"

#include "driver/uart.h"
#include "esp_log.h"

static const char *TAG = "GM65_UART";

static bool uart_initialized = false;

esp_err_t gm65_uart_init(uint32_t baud_rate)
{
    if (uart_initialized) {
        return ESP_OK;
    }

    if (baud_rate == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    const uart_config_t uart_config = {
        .baud_rate = baud_rate,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT
    };

    esp_err_t err = uart_driver_install(
        GM65_UART_PORT,
        GM65_RX_BUFFER_SIZE,
        0,
        0,
        NULL,
        0
    );

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "UART driver installation failed: %s",
                 esp_err_to_name(err));
        return err;
    }

    err = uart_param_config(GM65_UART_PORT, &uart_config);

    if (err != ESP_OK) {
        uart_driver_delete(GM65_UART_PORT);
        return err;
    }

    err = uart_set_pin(
        GM65_UART_PORT,
        PIN_GM65_TX,
        PIN_GM65_RX,
        UART_PIN_NO_CHANGE,
        UART_PIN_NO_CHANGE
    );

    if (err != ESP_OK) {
        uart_driver_delete(GM65_UART_PORT);
        return err;
    }

    uart_initialized = true;

    ESP_LOGI(TAG, "GM65 UART initialized");
    ESP_LOGI(TAG, "UART port: %d", GM65_UART_PORT);
    ESP_LOGI(TAG, "Baud rate: %lu",
             (unsigned long)baud_rate);

    return ESP_OK;
}

int gm65_uart_read(uint8_t *buffer,
                   size_t buffer_size,
                   uint32_t timeout_ms)
{
    if (!uart_initialized ||
        buffer == NULL ||
        buffer_size == 0) {
        return -1;
    }

    int bytes_read = uart_read_bytes(
        GM65_UART_PORT,
        buffer,
        buffer_size,
        pdMS_TO_TICKS(timeout_ms)
    );

    return bytes_read;
}

esp_err_t gm65_uart_write(const uint8_t *data,
                          size_t length)
{
    if (!uart_initialized ||
        data == NULL ||
        length == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    int written = uart_write_bytes(
        GM65_UART_PORT,
        (const char *)data,
        length
    );

    if (written < 0 || (size_t)written != length) {
        return ESP_FAIL;
    }

    return ESP_OK;
}

void gm65_uart_flush(void)
{
    if (uart_initialized) {
        uart_flush_input(GM65_UART_PORT);
    }
}
