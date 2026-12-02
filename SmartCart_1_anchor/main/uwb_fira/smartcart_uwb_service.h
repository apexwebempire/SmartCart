#ifndef SMARTCART_UWB_SERVICE_H
#define SMARTCART_UWB_SERVICE_H
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#ifdef __cplusplus
extern "C" {
#endif
/* Starts the Core 1 FiRa responder task and, when start_ble is true, the BLE OOB GATT server
 * (service CD170001, same protocol as the reference firmware and the Bu03UwbTester app).
 * Call once from app_main (Core 0), after nvs_flash_init() and after the SD logger has
 * initialised the shared SPI bus. The phone's Session Config write is the start trigger. */
esp_err_t smartcart_uwb_service_start(bool start_ble);
bool smartcart_uwb_service_ble_ready(void);
bool smartcart_uwb_service_radio_ready(void);
bool smartcart_uwb_service_ranging(void);
bool smartcart_uwb_service_distance(uint32_t *distance_cm);
/* As above, plus how long ago (ms) that distance was measured. False if none is current. */
bool smartcart_uwb_service_distance_age(uint32_t *distance_cm, uint32_t *age_ms);
uint32_t smartcart_uwb_service_device_id(void);
#ifdef __cplusplus
}
#endif
#endif
