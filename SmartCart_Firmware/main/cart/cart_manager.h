
#ifndef CART_MANAGER_H
#define CART_MANAGER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "product_catalog.h"

#define CART_MAX_ITEMS 50

typedef struct {
    product_t product;
    unsigned int quantity;
} cart_item_t;

typedef struct {
    cart_item_t items[CART_MAX_ITEMS];
    size_t item_count;
    uint64_t total_cents;
} shopping_cart_t;

typedef struct {
    size_t item_count;
    uint64_t total_cents;
} cart_summary_t;

/* Initialize the shared shopping cart. */
esp_err_t cart_manager_init(void);

/* Add one product using its barcode. */
esp_err_t cart_add_barcode(const char *barcode);

/* Remove one quantity of a product. */
esp_err_t cart_remove_barcode(const char *barcode);

/* Clear all cart contents. */
esp_err_t cart_clear_all(void);

/* Obtain a consistent copy of the current cart. */
esp_err_t cart_get_snapshot(shopping_cart_t *snapshot);
esp_err_t cart_get_summary(cart_summary_t *summary);

#endif
