/*
 * dw3000_uart.h (ESP-IDF replacement for the Arduino Serial wrapper)
 *
 * dw3000_device_api.cpp calls UART_puts() for PLL-lock / PGF-cal messages. Output goes to the
 * ESP-IDF console (UART0, 115200 by sdkconfig) through stdout. Parameters are const so string
 * literals in the driver bind without -Wwrite-strings warnings; char* callers still work.
 */

#ifndef UART_H_
#define UART_H_

void UART_init(void);
void UART_putc(char data);
void UART_puts(const char *s);
void test_run_info(const unsigned char *s);

#endif /* UART_H_ */
