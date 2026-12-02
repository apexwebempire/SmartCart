
#ifndef PRODUCT_CATALOG_H
#define PRODUCT_CATALOG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#define PRODUCT_BARCODE_LENGTH  32
#define PRODUCT_NAME_LENGTH     64
#define PRODUCT_CATEGORY_LENGTH 32

#define PRODUCT_CATALOG_MAX_ITEMS 100

typedef struct {
    char barcode[PRODUCT_BARCODE_LENGTH];
    char name[PRODUCT_NAME_LENGTH];
    char category[PRODUCT_CATEGORY_LENGTH];
    uint32_t price_cents;
} product_t;

/* Find a product using its barcode. */
bool product_catalog_find(
    const char *barcode,
    product_t *product
);

/* Load products from the CSV catalogue. */
esp_err_t product_catalog_list(
    product_t *products,
    size_t capacity,
    size_t *count
);

#endif
