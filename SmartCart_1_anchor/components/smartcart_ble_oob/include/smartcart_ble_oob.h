#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    char phone_address[6]; /* UWB short address rendered as "AA:BB" */
    char anchor_address[5]; /* UWB short address rendered as four hex digits */
    uint8_t channel;
    uint8_t preamble_index;
    uint8_t config_type;
    uint32_t session_id;
    uint8_t session_key_info[8]; /* STATIC STS vendor ID + IV; never log these bytes */
    bool valid;
} smartcart_uwb_oob_config_t;

/* Starts the SmartCart BLE GATT service. Does not start UWB ranging. */
bool smartcart_ble_oob_start(void);

/* Returns false until a valid configuration has been received over BLE. */
bool smartcart_ble_oob_get_config(smartcart_uwb_oob_config_t *out);
uint32_t smartcart_ble_oob_get_generation(void);

#ifdef __cplusplus
}
#endif
