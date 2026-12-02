#ifndef SMARTCART_UWB_PROBE_H
#define SMARTCART_UWB_PROBE_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

/* Initializes the single BU03 through the Qorvo DW3000 driver only.
 * This function does not configure RX/TX, STS, or a ranging session. */
esp_err_t uwb_probe_init(uint32_t *device_id);
esp_err_t uwb_probe_read_device_id(uint32_t *device_id);
/* Configure channel/preamble only; STS and all RX/TX/ranging remain off. */
esp_err_t uwb_probe_configure_idle_phy(uint8_t channel, uint8_t preamble_index, uint32_t *channel_ctrl);
/* Explicit timed receive-only capture for protocol diagnostics; never transmits or ranges. */
esp_err_t uwb_probe_receive_only(uint32_t duration_seconds);
bool uwb_probe_is_connected(void);

#endif
