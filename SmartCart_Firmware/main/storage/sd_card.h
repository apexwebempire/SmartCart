
#ifndef SD_CARD_H
#define SD_CARD_H

#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"

esp_err_t sd_card_init(void);

esp_err_t sd_card_write_text(
    const char *path,
    const char *text
);

esp_err_t sd_card_read_text(
    const char *path,
    char *buffer,
    size_t buffer_size
);

bool sd_card_is_mounted(void);

#endif
