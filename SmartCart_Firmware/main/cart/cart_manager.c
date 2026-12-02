
#include "cart_manager.h"

#include <string.h>
#include <limits.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static shopping_cart_t shared_cart = {0};
static SemaphoreHandle_t cart_mutex = NULL;

static bool recalculate_total(void)
{
    uint64_t total_cents = 0;

    for (size_t i = 0; i < shared_cart.item_count; i++) {
        uint64_t price = shared_cart.items[i].product.price_cents;
        uint64_t quantity = shared_cart.items[i].quantity;
        if (quantity != 0 && price > (UINT64_MAX - total_cents) / quantity) {
            return false;
        }
        total_cents += price * quantity;
    }

    shared_cart.total_cents = total_cents;
    return true;
}

esp_err_t cart_manager_init(void)
{
    if (cart_mutex != NULL) {
        return ESP_OK;
    }

    cart_mutex = xSemaphoreCreateMutex();

    if (cart_mutex == NULL) {
        return ESP_ERR_NO_MEM;
    }

    memset(&shared_cart, 0, sizeof(shared_cart));

    return ESP_OK;
}

esp_err_t cart_add_barcode(const char *barcode)
{
    if (barcode == NULL || barcode[0] == '\0') {
        return ESP_ERR_INVALID_ARG;
    }
    if (cart_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    /*
     * Look up the product before locking the cart.
     * This avoids holding the cart mutex during SD access.
     */
    product_t product = {0};

    if (!product_catalog_find(barcode, &product)) {
        return ESP_ERR_NOT_FOUND;
    }

    if (xSemaphoreTake(cart_mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    /* Check whether the product is already in the cart. */
    for (size_t i = 0; i < shared_cart.item_count; i++) {
        if (strcmp(shared_cart.items[i].product.barcode,
                   barcode) == 0) {

            if (shared_cart.items[i].quantity == UINT_MAX) {
                xSemaphoreGive(cart_mutex);
                return ESP_ERR_INVALID_SIZE;
            }

            shared_cart.items[i].quantity++;
            if (!recalculate_total()) {
                shared_cart.items[i].quantity--;
                xSemaphoreGive(cart_mutex);
                return ESP_ERR_INVALID_SIZE;
            }

            xSemaphoreGive(cart_mutex);
            return ESP_OK;
        }
    }

    /* Check cart capacity. */
    if (shared_cart.item_count >= CART_MAX_ITEMS) {
        xSemaphoreGive(cart_mutex);
        return ESP_ERR_NO_MEM;
    }

    size_t index = shared_cart.item_count;

    shared_cart.items[index].product = product;
    shared_cart.items[index].quantity = 1;

    shared_cart.item_count++;

    if (!recalculate_total()) {
        shared_cart.item_count--;
        memset(&shared_cart.items[index], 0, sizeof(cart_item_t));
        xSemaphoreGive(cart_mutex);
        return ESP_ERR_INVALID_SIZE;
    }

    xSemaphoreGive(cart_mutex);

    return ESP_OK;
}

esp_err_t cart_remove_barcode(const char *barcode)
{
    if (barcode == NULL || barcode[0] == '\0') {
        return ESP_ERR_INVALID_ARG;
    }
    if (cart_mutex == NULL) return ESP_ERR_INVALID_STATE;

    if (xSemaphoreTake(cart_mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    for (size_t i = 0; i < shared_cart.item_count; i++) {
        if (strcmp(shared_cart.items[i].product.barcode,
                   barcode) == 0) {

            if (shared_cart.items[i].quantity > 1) {
                shared_cart.items[i].quantity--;
            } else {
                for (size_t j = i;
                     j + 1 < shared_cart.item_count;
                     j++) {
                    shared_cart.items[j] =
                        shared_cart.items[j + 1];
                }

                shared_cart.item_count--;

                memset(
                    &shared_cart.items[shared_cart.item_count],
                    0,
                    sizeof(cart_item_t)
                );
            }

            (void)recalculate_total();

            xSemaphoreGive(cart_mutex);
            return ESP_OK;
        }
    }

    xSemaphoreGive(cart_mutex);

    return ESP_ERR_NOT_FOUND;
}

esp_err_t cart_clear_all(void)
{
    if (cart_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    if (xSemaphoreTake(cart_mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    memset(&shared_cart, 0, sizeof(shared_cart));

    xSemaphoreGive(cart_mutex);

    return ESP_OK;
}

esp_err_t cart_get_snapshot(shopping_cart_t *snapshot)
{
    if (snapshot == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (cart_mutex == NULL) return ESP_ERR_INVALID_STATE;

    if (xSemaphoreTake(cart_mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    *snapshot = shared_cart;

    xSemaphoreGive(cart_mutex);

    return ESP_OK;
}

esp_err_t cart_get_summary(cart_summary_t *summary)
{
    if (summary == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (cart_mutex == NULL) return ESP_ERR_INVALID_STATE;

    if (xSemaphoreTake(cart_mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    summary->item_count = shared_cart.item_count;
    summary->total_cents = shared_cart.total_cents;

    xSemaphoreGive(cart_mutex);
    return ESP_OK;
}
