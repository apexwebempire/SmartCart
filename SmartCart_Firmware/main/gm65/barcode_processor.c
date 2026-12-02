
#include "barcode_processor.h"

#include <string.h>
#include <stdbool.h>

static char barcode_buffer[BARCODE_MAX_LENGTH + 1];
static size_t barcode_length = 0;
static bool discard_until_terminator = false;

static barcode_callback_t barcode_callback = NULL;

/*
 * Configurable message terminators.
 * CR and LF are accepted initially.
 * Confirm the actual GM65 output format later.
 */
static bool is_terminator(uint8_t character)
{
    return character == '\r' || character == '\n';
}

esp_err_t barcode_processor_init(
    barcode_callback_t callback
)
{
    if (callback == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    barcode_callback = callback;
    barcode_length = 0;
    discard_until_terminator = false;
    memset(barcode_buffer, 0, sizeof(barcode_buffer));

    return ESP_OK;
}

void barcode_processor_reset(void)
{
    barcode_length = 0;
    discard_until_terminator = false;
    memset(barcode_buffer, 0, sizeof(barcode_buffer));
}

void barcode_processor_feed(
    const uint8_t *data,
    size_t length
)
{
    if (data == NULL || barcode_callback == NULL) {
        return;
    }

    for (size_t i = 0; i < length; i++) {

        uint8_t character = data[i];

        if (is_terminator(character)) {

            if (discard_until_terminator) {
                barcode_processor_reset();
                continue;
            }

            if (barcode_length > 0) {

                barcode_buffer[barcode_length] = '\0';

                barcode_callback(barcode_buffer);

                barcode_processor_reset();
            }

            continue;
        }

        /* Ignore the rest of a malformed/oversized scan until its boundary. */
        if (discard_until_terminator) {
            continue;
        }

        /*
         * Accept printable ASCII barcode characters.
         */
        if (character < 32 || character > 126) {
            barcode_processor_reset();
            discard_until_terminator = true;
            continue;
        }

        if (barcode_length >= BARCODE_MAX_LENGTH) {
            barcode_processor_reset();
            discard_until_terminator = true;
            continue;
        }

        barcode_buffer[barcode_length++] = (char)character;
    }
}
