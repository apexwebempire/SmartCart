/*
 * dw3000_port.h
 *
 * ESP-IDF v5.x hardware abstraction for the Qorvo DW3000 driver (dw3000_device_api.cpp).
 * Replaces the Arduino SPI / GPIO port. The functions in the "Driver-facing API" block keep the
 * exact signatures the unmodified driver links against (see dw3000_device_api.h:2334-2484).
 *
 * The legacy DW1000 helpers of the Arduino port (readBytes, writeBytes, spiSelect, enableClock,
 * softReset, idle, manageLDE ...) are intentionally NOT ported: they program DW1000 register
 * addresses (e.g. PMSC 0x36, SYS_CTRL 0x0D) that do not exist on the DW3000, and nothing in
 * dw3000_device_api.cpp calls them.
 */

#ifndef DW3000_PORT_H_
#define DW3000_PORT_H_

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "dw3000_board_config.h"

#ifndef FALSE
#define FALSE 0
#endif
#ifndef TRUE
#define TRUE 1
#endif

/* ============================================================================================
 * Driver-facing API (signatures fixed by dw3000_device_api.h / the original port)
 * ============================================================================================ */

/* SPI transfers. Return 0 (DWT_SUCCESS) on success, -1 (DWT_ERROR) on failure.
 * NOTE: dw3000_device_api.cpp ignores these return values (dwt_xfer3000), so every failure
 * is also latched into a sticky esp_err_t; read it with dw3000_port_take_spi_error(). */
int writetospi(uint16_t headerLength, uint8_t *headerBuffer, uint16_t bodyLength, uint8_t *bodyBuffer);
int readfromspi(uint16_t headerLength, uint8_t *headerBuffer, uint16_t readLength, uint8_t *readBuffer);
int writetospiwithcrc(uint16_t headerLength, const uint8_t *headerBuffer, uint16_t bodylength,
                      const uint8_t *bodyBuffer, uint8_t crc8);

/* Busy-wait delays (esp_rom_delay_us). Deterministic, never yield, never vTaskDelay(). */
void deca_sleep(uint8_t time_ms);
void deca_usleep(uint8_t time_us);
void Sleep(uint32_t d);

/* Pulse SPI CS low to wake the DW3000 from SLEEP/DEEPSLEEP (WAKEUP pin is tied to GND). */
void wakeup_device_with_io(void);

/* IRQ gating used by decamutexon()/decamutexoff() (implemented in dw3000_port.cpp). */
uint32_t port_GetEXT_IRQStatus(void);   /* 1 if the DW3000 GPIO interrupt is enabled            */
uint32_t port_CheckEXT_IRQ(void);       /* current logic level of the IRQ pin                   */
void     port_DisableEXT_IRQ(void);
void     port_EnableEXT_IRQ(void);

/* Handler that the UWB task should run (in task context) after an IRQ notification,
 * normally dwt_isr. Stored here; never called from the hardware ISR. */
typedef void (*port_dwic_isr_t)(void);
void            port_set_dwic_isr(port_dwic_isr_t isr);
port_dwic_isr_t port_get_dwic_isr(void);

/* Decawave reference-port rate helpers (void, errors are latched; see sticky error below). */
void port_set_dw_ic_spi_slowrate(void);   /* -> DW3000_SPI_SLOW_HZ */
void port_set_dw_ic_spi_fastrate(void);   /* -> DW3000_SPI_FAST_HZ */

/* ============================================================================================
 * ESP-IDF bring-up API (new)
 * ============================================================================================ */

/* Configure CS + RSTn GPIOs, initialise SPI3_HOST and attach the DW3000 at DW3000_SPI_SLOW_HZ. */
esp_err_t dw3000_port_init(void);

/* Remove the device and free the bus. */
esp_err_t dw3000_port_deinit(void);

/* Re-attach the DW3000 at a new SCLK (1 kHz .. DW3000_SPI_MAX_HZ). Must not be called while
 * another task is mid-transaction. Only go above 7 MHz once the DW3000 is in IDLE_RC. */
esp_err_t dw3000_port_set_spi_rate(uint32_t hz);

/* Actual SCLK the ESP32 achieved (integer divider of 80 MHz), in Hz. */
uint32_t dw3000_port_get_spi_rate(void);

/* Hard reset via GPIO 12 -> Q1 (active-high, see dw3000_board_config.h), GPIO_MODE_OUTPUT push-pull:
 * drive DW3000_RST_ASSERT_LEVEL (HIGH) for DW3000_RST_LOW_US (5 ms), drive DW3000_RST_RELEASE_LEVEL
 * (LOW), wait DW3000_RST_RECOVERY_US (5 ms). Busy-waits; never call inside a ranging round. */
esp_err_t dw3000_port_hard_reset(void);

/* Decawave reference-port name for the same sequence (errors latched, see sticky error). */
void reset_DWIC(void);

/* Electrical bus diagnosis for a DW3000 that does not answer (DEV_ID 0x00000000 / 0xFFFFFFFF).
 *  - rst_level: GPIO 12 (Q1 gate) pad while driven to DW3000_RST_RELEASE_LEVEL (expect 0).
 *  - cs_level: CS pad while driven HIGH (expect 1). Input buffer enabled only for the read.
 *  - id_miso_pullup / id_miso_pulldown: DEV_ID read with the ESP32 internal pull-up, then pull-down,
 *    on MISO. If the two differ (e.g. 0xFFFFFFFF vs 0x00000000) nobody is driving MISO.
 *  - irq_level: DW3000 IRQ pin level (GPIO 34, no pulls). */
typedef struct {
    int      rst_level;
    int      cs_level;
    int      irq_level;
    uint32_t id_miso_pullup;
    uint32_t id_miso_pulldown;
} dw3000_bus_diag_t;
esp_err_t dw3000_port_bus_diag(dw3000_bus_diag_t *out);

/* Return and clear the first SPI error since the previous call (ESP_OK if none). */
esp_err_t dw3000_port_take_spi_error(void);

#endif /* DW3000_PORT_H_ */
