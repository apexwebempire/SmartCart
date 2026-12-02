
#include "product_catalog.h"
#include "sd_card.h"

#include <stdio.h>
#include <stdint.h>
#include <string.h>

#define PRODUCT_FILE "/sdcard/products/products.csv"
#define PRODUCT_LINE_SIZE 1024

/* Read one physical record and discard it if it exceeds the buffer. */
static bool read_product_line(FILE *file, char *line, size_t capacity)
{
    size_t length = 0;
    bool too_long = false;
    int character;

    while ((character = fgetc(file)) != EOF && character != '\n') {
        if (length + 1 < capacity) {
            line[length++] = (char)character;
        } else {
            too_long = true;
        }
    }

    if (length == 0 && character == EOF) return false;
    line[length] = '\0';
    return !too_long;
}

static bool parse_price_cents(const char *text, uint32_t *price_cents)
{
    while (*text == ' ' || *text == '\t') text++;
    if (*text < '0' || *text > '9') return false;

    uint64_t dollars = 0;
    while (*text >= '0' && *text <= '9') {
        uint64_t digit = (uint64_t)(*text++ - '0');
        if (dollars > ((UINT32_MAX / 100U) - digit) / 10U) {
            return false;
        }
        dollars = dollars * 10U + digit;
    }

    uint32_t fraction = 0;
    if (*text == '.') {
        text++;
        if (*text < '0' || *text > '9') return false;
        fraction = (uint32_t)(*text++ - '0') * 10U;
        if (*text >= '0' && *text <= '9') {
            fraction += (uint32_t)(*text++ - '0');
        }
        if (*text >= '0' && *text <= '9') return false;
    }

    while (*text == ' ' || *text == '\t') text++;
    if (*text != '\0') return false;

    uint64_t cents = dollars * 100U + fraction;
    if (cents > UINT32_MAX) return false;
    *price_cents = (uint32_t)cents;
    return true;
}

/* Parse one CSV line into a product structure. */
static bool parse_product_line(
    char *line,
    product_t *product
)
{
    if (line == NULL || product == NULL) {
        return false;
    }

    product_t item = {0};

    if (strlen(line) >= 3 && (uint8_t)line[0] == 0xEF && (uint8_t)line[1] == 0xBB &&
        (uint8_t)line[2] == 0xBF) {
        memmove(line, line + 3, strlen(line + 3) + 1);
    }

    char *fields[4];
    char *read = line;
    char *write = line;
    size_t field = 0;

    while (field < 4) {
        fields[field] = write;
        if (*read == '"') {
            read++;
            bool closed = false;
            while (*read != '\0') {
                if (*read == '"') {
                    if (read[1] == '"') {
                        *write++ = '"';
                        read += 2;
                    } else {
                        read++;
                        closed = true;
                        break;
                    }
                } else {
                    *write++ = *read++;
                }
            }
            if (!closed || (*read != ',' && *read != '\r' && *read != '\0')) {
                return false;
            }
        } else {
            while (*read != ',' && *read != '\r' && *read != '\n' &&
                   *read != '\0') {
                if (*read == '"') return false;
                *write++ = *read++;
            }
        }

        char delimiter = *read;
        *write++ = '\0';
        if (delimiter == ',') {
            if (field == 3) return false;
            read++;
            field++;
            continue;
        }
        while (*read == '\r' || *read == '\n') read++;
        if (*read != '\0' || field != 3) return false;
        field++;
        break;
    }
    if (field != 4) return false;

    char *field_barcode = fields[0];
    char *field_name = fields[1];
    char *field_category = fields[2];
    char *field_price = fields[3];

    /* Skip CSV header. */
    if (strcmp(field_barcode, "barcode") == 0) {
        return false;
    }

    /* Validate field lengths. */
    if (strlen(field_barcode) >= sizeof(item.barcode) ||
        strlen(field_name) >= sizeof(item.name) ||
        strlen(field_category) >= sizeof(item.category)) {
        return false;
    }

    uint32_t price_cents;
    if (!parse_price_cents(field_price, &price_cents)) return false;

    /* Copy validated product information. */
    strcpy(item.barcode, field_barcode);
    strcpy(item.name, field_name);
    strcpy(item.category, field_category);

    item.price_cents = price_cents;

    *product = item;

    return true;
}


/* =========================================================
   FIND PRODUCT USING BARCODE
   ========================================================= */

bool product_catalog_find(
    const char *barcode,
    product_t *product
)
{
    if (barcode == NULL ||
        product == NULL ||
        barcode[0] == '\0') {
        return false;
    }

    /* Check SD-card availability. */
    if (!sd_card_is_mounted()) {
        return false;
    }

    FILE *file = fopen(PRODUCT_FILE, "r");

    if (file == NULL) {
        return false;
    }

    char line[PRODUCT_LINE_SIZE];

    bool found = false;

    while (read_product_line(file, line, sizeof(line))) {

        product_t item = {0};

        if (!parse_product_line(line, &item)) {
            continue;
        }

        if (strcmp(item.barcode, barcode) == 0) {

            *product = item;

            found = true;

            break;
        }
    }

    fclose(file);

    return found;
}


/* =========================================================
   LOAD COMPLETE PRODUCT CATALOGUE
   ========================================================= */

esp_err_t product_catalog_list(
    product_t *products,
    size_t capacity,
    size_t *count
)
{
    if (products == NULL ||
        count == NULL ||
        capacity == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    *count = 0;

    /* Check SD-card availability. */
    if (!sd_card_is_mounted()) {
        return ESP_ERR_INVALID_STATE;
    }

    FILE *file = fopen(PRODUCT_FILE, "r");

    if (file == NULL) {
        return ESP_FAIL;
    }

    char line[PRODUCT_LINE_SIZE];

    while (read_product_line(file, line, sizeof(line))) {

        product_t item = {0};

        if (!parse_product_line(line, &item)) {
            continue;
        }

        if (*count >= capacity) {

            fclose(file);

            return ESP_ERR_INVALID_SIZE;
        }

        products[*count] = item;

        (*count)++;
    }

    fclose(file);

    return ESP_OK;
}

