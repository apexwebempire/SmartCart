
#ifndef BARCODE_PROCESSOR_H
#define BARCODE_PROCESSOR_H

#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#define BARCODE_MAX_LENGTH 64

typedef void (*barcode_callback_t)(const char *barcode);

esp_err_t barcode_processor_init(
    barcode_callback_t callback
);

void barcode_processor_feed(
    const uint8_t *data,
    size_t length
);

void barcode_processor_reset(void);

#endif
