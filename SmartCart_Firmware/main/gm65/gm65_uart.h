
#ifndef GM65_UART_H
#define GM65_UART_H

#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"

#define GM65_UART_PORT       UART_NUM_2
#define GM65_RX_BUFFER_SIZE  1024

/*
 * Provisional baud rate.
 * Confirm against the actual scanner documentation
 * before hardware testing.
 */
#define GM65_DEFAULT_BAUD    9600

esp_err_t gm65_uart_init(uint32_t baud_rate);

int gm65_uart_read(uint8_t *buffer,
                   size_t buffer_size,
                   uint32_t timeout_ms);

esp_err_t gm65_uart_write(const uint8_t *data,
                          size_t length);

void gm65_uart_flush(void);

#endif
