/*
 * dw3000_irq.h
 *
 * DW3000 IRQ line (GPIO 34) -> rising-edge GPIO interrupt -> xTaskNotifyFromISR() to the
 * UWB task pinned on Core 1. The ISR does nothing else: no SPI, no logging. All DW3000 work
 * (e.g. dwt_isr()) runs in the UWB task after it wakes on DW3000_NOTIFY_IRQ_BIT.
 */

#ifndef DW3000_IRQ_H_
#define DW3000_IRQ_H_

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* Task-notification bit set by the IRQ ISR (eSetBits). Later phases add gptimer bits next to it. */
#define DW3000_NOTIFY_IRQ_BIT   (1UL << 0)

/* The core that owns the UWB task and the GPIO ISR. */
#define DW3000_UWB_CORE         1

/* Configure GPIO 34 (input, no pulls, rising edge), install the GPIO ISR service and attach the
 * handler. MUST be called from a task running on DW3000_UWB_CORE: ESP-IDF allocates the GPIO
 * interrupt on the calling core, so this is what puts the ISR on Core 1.
 * The interrupt is left DISABLED; call dw3000_irq_enable(). */
esp_err_t dw3000_irq_init(TaskHandle_t uwb_task);

/* Detach the handler (the shared GPIO ISR service is left installed). */
esp_err_t dw3000_irq_deinit(void);

esp_err_t dw3000_irq_enable(void);
esp_err_t dw3000_irq_disable(void);
bool      dw3000_irq_is_enabled(void);

/* Logic level of the IRQ pin right now (0/1). */
int       dw3000_irq_level(void);

/* Number of rising edges the ISR has seen since init (diagnostics). */
uint32_t  dw3000_irq_get_count(void);

#endif /* DW3000_IRQ_H_ */
