/*
 * gatt_uwb_oob.h  --  Phase 3: NimBLE GATT server for the UWB out-of-band (OOB) exchange.
 *
 * Threading model
 *   - NimBLE (controller + host) runs on Core 0 (sdkconfig: CONFIG_BTDM_CTRL_PINNED_TO_CORE_0,
 *     CONFIG_BT_NIMBLE_PINNED_TO_CORE_0). All GATT callbacks run in the NimBLE host task on Core 0.
 *   - A valid Session Config write is copied into a FreeRTOS queue and the UWB task (Core 1) is
 *     woken with xTaskNotify(..., notify_bit, eSetBits). The UWB task drains the queue with
 *     gatt_uwb_oob_receive(). Nothing on the BLE side ever touches SPI or the DW3000.
 *   - gatt_uwb_oob_set_status() may be called from any task (in practice the Core 1 UWB task). It
 *     only copies the 12-byte status under a spinlock and posts a NimBLE event; the notification
 *     itself is sent later by the host task on Core 0, so Core 1 never waits on the NimBLE lock.
 */

#ifndef GATT_UWB_OOB_H_
#define GATT_UWB_OOB_H_

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "uwb_oob_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

#define GATT_UWB_OOB_DEVICE_NAME   "SmartCart-UWB"   /* 13 chars, fits the scan response */
#define GATT_UWB_OOB_QUEUE_LEN     4

/* Start NimBLE and advertise. Call once, from Core 0 (app_main), after nvs_flash_init().
 *   uwb_task   : task to wake on a valid Session Config write (the Core 1 UWB task)
 *   notify_bit : bit set in that task's notification value (must not collide with its other bits) */
esp_err_t gatt_uwb_oob_init(TaskHandle_t uwb_task, uint32_t notify_bit);

/* Pop one validated Session Config. Non-blocking: returns false when the queue is empty. */
bool gatt_uwb_oob_receive(uwb_oob_session_config_t *out);

/* Publish a new Status value: readable at once, notified to a subscribed client from Core 0. */
void gatt_uwb_oob_set_status(const uwb_oob_status_t *st);

/* Our 2-byte short UWB address as published in Device Info (UwbAddress byte order). */
void gatt_uwb_oob_get_local_mac(uint8_t out[2]);

/* Latest Phone Pose written by the phone (SmartCart Step 2). Returns false if none has arrived
 * since the current BLE connection started. *age_ms = time since it arrived. Any task. */
bool gatt_uwb_oob_get_phone_pose(uwb_oob_phone_pose_t *out, uint32_t *age_ms);

#ifdef __cplusplus
}
#endif

#endif /* GATT_UWB_OOB_H_ */
