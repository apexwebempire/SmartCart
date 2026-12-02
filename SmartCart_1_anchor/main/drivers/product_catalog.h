#ifndef SMARTCART_PRODUCT_CATALOG_H
#define SMARTCART_PRODUCT_CATALOG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#define PRODUCT_CATALOG_MAX_ITEMS 64
#define SHOPPING_CART_MAX_LINES 32

esp_err_t product_catalog_init(void);
bool product_catalog_is_ready(void);
size_t product_catalog_count(void);
esp_err_t product_catalog_add_scan(const char *barcode, char *description, size_t description_size);
esp_err_t product_catalog_remove(const char *barcode);
void product_catalog_clear(void);
esp_err_t product_catalog_format_cart_json(char *output, size_t output_size);
void product_catalog_print_cart(void);

void product_catalog_print_checkout_review(void);

#endif
