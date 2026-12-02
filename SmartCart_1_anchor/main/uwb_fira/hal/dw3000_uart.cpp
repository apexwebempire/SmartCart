/*
 * dw3000_uart.cpp (ESP-IDF): stdout-backed console helpers used by the DW3000 driver.
 */

#include "dw3000_uart.h"
#include <stdio.h>

void UART_init(void)
{
    /* Console UART is initialised by ESP-IDF startup (CONFIG_ESP_CONSOLE_UART_*). */
}

void UART_putc(char data)
{
    (void)putchar(data);
}

void UART_puts(const char *s)
{
    if (s != NULL) {
        (void)fputs(s, stdout);
    }
}

void test_run_info(const unsigned char *s)
{
    UART_puts((const char *)s);
    UART_puts("\r\n");
}
