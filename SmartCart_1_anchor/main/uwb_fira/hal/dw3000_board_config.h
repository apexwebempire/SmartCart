/*
 * dw3000_board_config.h
 *
 * Board wiring: ESP32 (WROOM-32, classic Xtensa dual-core) <-> Ai-Thinker BU03 (Qorvo DW3000).
 * Native ESP-IDF v5.x types (gpio_num_t / spi_host_device_t). No Arduino.
 */

#ifndef DW3000_BOARD_CONFIG_H_
#define DW3000_BOARD_CONFIG_H_

#include "driver/gpio.h"
#include "driver/spi_common.h"

/* ---------------- SPI bus ---------------- */
/* SmartCart owns SPI2 through spi_bus_manager; SD and BU03 share this bus. */
#define DW3000_SPI_HOST        SPI2_HOST
#define DW3000_PIN_MOSI        GPIO_NUM_23
#define DW3000_PIN_MISO        GPIO_NUM_19
#define DW3000_PIN_SCK         GPIO_NUM_18

/* CS is driven manually as a plain GPIO (not by the SPI peripheral) so that:
 *  - one DW3000 transaction (header + body) is held under a single CS-low window,
 *  - wakeup_device_with_io() can pulse CS low for the SPI-CS wake-up. */
#define DW3000_PIN_CS          GPIO_NUM_21

/* Other devices on the same SPI bus (user's PCB). UWB2 is disconnected; only UWB1 (CS 21) is fitted.
 * The SD-card slot's CS (GPIO 15) shares MOSI/MISO/SCK and must be held HIGH (deselected),
 * otherwise a card can drive MISO. GPIO 15 is also the MTDO strap; HIGH is its default level. */
#define DW3000_PIN_SD_CS       GPIO_NUM_15

/* ---------------- Control lines ---------------- */
/* IRQ: GPIO 34 is input-only and has no internal pull resistors. DW3000 drives it push-pull. */
#define DW3000_PIN_IRQ         GPIO_NUM_34

/* RESET control: GPIO 12 = UWB_RESET_CTRL drives the gate of an N-MOSFET (Q1, 2N7002, 1k series,
 * 100k gate pull-down) whose drain is UWB_RSTN and source GND. So the reset is ACTIVE-HIGH at the
 * ESP32 pin:
 *   GPIO 12 = 1 -> Q1 ON  -> UWB_RSTN pulled to GND (reset asserted)
 *   GPIO 12 = 0 -> Q1 OFF -> UWB_RSTN released, BU03 pull-up takes it HIGH (running)
 * The pin is a push-pull GPIO_MODE_OUTPUT and idles at DW3000_RST_RELEASE_LEVEL (LOW).
 *
 * Strapping: GPIO 12 is MTDI (flash-voltage strap). The 100k gate pull-down holds it LOW at boot
 * (3.3 V flash, correct), and with this polarity the firmware also idles it LOW. */
#define DW3000_RST_ACTIVE_LEVEL   1                                  /* level that ASSERTS reset */
#define DW3000_RST_ASSERT_LEVEL   (DW3000_RST_ACTIVE_LEVEL)
#define DW3000_RST_RELEASE_LEVEL  (DW3000_RST_ACTIVE_LEVEL ? 0 : 1)
#define DW3000_PIN_RST         GPIO_NUM_12

/* WAKEUP: tied to GND on this board. Wake from sleep (if ever used) goes via SPI CS. */
#define DW3000_PIN_WAKEUP      GPIO_NUM_NC

/* ---------------- Timing ---------------- */
#define DW3000_SPI_SLOW_HZ     (2  * 1000 * 1000)  /* bring-up / INIT_RC rate (DW3000 limit in INIT_RC: 7 MHz) */
#define DW3000_SPI_FAST_HZ     (20 * 1000 * 1000)  /* after IDLE_RC is reached */
#define DW3000_SPI_MAX_HZ      (20 * 1000 * 1000)  /* hard cap applied by dw3000_port_set_spi_rate() */

#define DW3000_RST_LOW_US      5000u   /* hold reset asserted (UWB_RSTN LOW) 5 ms */
#define DW3000_RST_RECOVERY_US 5000u   /* after releasing reset, wait 5 ms before any SPI access */
#define DW3000_IDLE_RC_TIMEOUT_US     10000u  /* wait for SYS_STATUS.RCINIT after reset */
#define DW3000_DEVID_RETRY_MS  1000u  /* DEV_ID mismatch: retry reset + read every 1 s, forever */
/* "Strategy 4" boot (bring-up task only, never in a ranging round): after the 5 ms Q1 pulse wait
 * DW3000_BOOT_SETTLE_MS for the BU03 rail and oscillator, dwt_softreset(), wait
 * DW3000_SOFTRESET_SETTLE_MS, then poll IDLE_RC and read DEV_ID. Lets the BU03 come up after an
 * ESP32 reset or flash without a 3.3 V power cycle. */
#define DW3000_BOOT_SETTLE_MS       500u
#define DW3000_SOFTRESET_SETTLE_MS  500u
#define DW3000_CS_WAKE_LOW_US  2000u   /* CS low pulse for SPI-CS wake-up (>= 500 us per datasheet) */

#endif /* DW3000_BOARD_CONFIG_H_ */
