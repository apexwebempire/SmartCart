#ifndef GM65_H
#define GM65_H

#include "esp_err.h"

/* Initialize the barcode scanner UART using board_config.h pin assignments. */
esp_err_t gm65_init(void);

/* Start an optional task that logs complete scanner lines; does not block boot. */
esp_err_t gm65_start_reader(void);

#endif
