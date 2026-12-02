/*
 * fira_scheduler.h  --  Phase 4: CONFIG_ID_1 ranging-round state machine on Core 1.
 *
 * Everything here runs in the UWB task (Core 1). Events arrive as task-notification bits:
 *   DW3000_NOTIFY_IRQ_BIT  (bit 0) : GPIO 34 rising edge -> dwt_isr() -> callbacks -> state machine
 *   FIRA_NOTIFY_TIMER_BIT  (bit 3) : gptimer alarm (watchdog / mock block tick / sniff mode rotation)
 * No vTaskDelay is used. Slot timing is done by the DW3000 itself with dwt_setdelayedtrxtime()
 * relative to the RCM timestamp, so the ESP32 only has to program each step before its slot.
 * UART logging is done once per round, after the receiver for the next RCM is already armed.
 *
 * Roles
 *   Responder (controlee)  : the real Phase 4 role, started by START_RANGING over BLE.
 *   Mock controller        : PHASE4_LOOPBACK_TEST, second BU03 playing the phone (controller +
 *                            initiator), same assumed frames, prints its own distance too.
 *   Sniffer                : PHASE4_LOOPBACK_TEST, receiver always on, rotating SP1 / SP0 / SP3,
 *                            prints raw headers + STS quality (to check the assumed layouts against
 *                            a real Samsung session).
 */

#ifndef FIRA_SCHEDULER_H_
#define FIRA_SCHEDULER_H_

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef PHASE4_LOOPBACK_TEST
#define PHASE4_LOOPBACK_TEST      1      /* 0 compiles out the mock controller and the sniffer */
#endif

#define FIRA_NOTIFY_TIMER_BIT     (1UL << 3)

typedef struct {
    uint32_t session_id;
    uint16_t my_addr;               /* our short address (value, not bytes)                    */
    uint16_t peer_addr;             /* responder: controller/initiator; mock: the responder     */
    uint8_t  vendor_id[2];          /* Android byte order, as received over BLE                */
    uint8_t  static_sts_iv[6];
    uint16_t interval_ms;           /* ranging block duration                                   */
} fira_session_t;

typedef struct {
    uint32_t session_id;
    uint16_t block_index;
    uint16_t seq;                   /* counts successful rounds                                 */
    uint16_t distance_cm;
    int16_t  sts_q_poll;
    int16_t  sts_q_final;
} fira_result_t;

typedef void (*fira_result_cb_t)(const fira_result_t *res);

/* Once, from the UWB task (Core 1), after uwb_radio_init(). Installs the dwt callbacks and creates
 * the gptimer (its interrupt is allocated on Core 1). */
esp_err_t fira_scheduler_init(TaskHandle_t uwb_task, fira_result_cb_t on_result);

esp_err_t fira_scheduler_start_responder(const fira_session_t *s);
#if PHASE4_LOOPBACK_TEST
esp_err_t fira_scheduler_start_mock_controller(const fira_session_t *s);
esp_err_t fira_scheduler_start_sniffer(const fira_session_t *s);
#endif

/* STOP_RANGING: receiver off, no more results. The radio returns to IDLE_PLL. */
void fira_scheduler_stop(void);
bool fira_scheduler_active(void);

/* Call from the UWB task loop with the notification bits it received. */
void fira_scheduler_handle(uint32_t notify_bits);

#ifdef __cplusplus
}
#endif

#endif /* FIRA_SCHEDULER_H_ */
