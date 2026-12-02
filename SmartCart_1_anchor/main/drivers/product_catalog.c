#include <ctype.h>
#include <errno.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "sd_logger.h"
#include "product_catalog.h"

#define CATALOG_PATH "/sdcard/products.csv"
#define BARCODE_MAX 32
#define PRODUCT_NAME_MAX 64
#define CATALOG_LINE_MAX 256
#define DESCRIPTION_MAX 112

static const char *TAG = "product_catalog";
typedef struct { char barcode[BARCODE_MAX]; char name[PRODUCT_NAME_MAX]; uint32_t price_minor; } product_t;
typedef struct { size_t product_index; uint16_t quantity; } cart_line_t;
static product_t catalog[PRODUCT_CATALOG_MAX_ITEMS];
static cart_line_t cart[SHOPPING_CART_MAX_LINES];
static size_t catalog_count;
static size_t cart_count;
static bool catalog_ready;
static SemaphoreHandle_t catalog_mutex;

static void trim_field(char *s)
{
    size_t n = strlen(s);
    while (n > 0 && isspace((unsigned char)s[n - 1])) s[--n] = '\0';
    size_t first = 0;
    while (s[first] && isspace((unsigned char)s[first])) ++first;
    if (first) memmove(s, s + first, strlen(s + first) + 1);
}

static bool parse_csv_row(char *line, char fields[3][PRODUCT_NAME_MAX])
{
    char *p = line;
    for (size_t f = 0; f < 3; ++f) {
        size_t used = 0;
        while (*p == ' ' || *p == '\t') ++p;
        if (*p == '"') {
            ++p;
            bool closed_quote = false;
            while (*p) {
                if (*p == '"') {
                    if (p[1] == '"') { if (used + 1 >= PRODUCT_NAME_MAX) return false; fields[f][used++] = '"'; p += 2; }
                    else { ++p; closed_quote = true; break; }
                } else {
                    if (used + 1 >= PRODUCT_NAME_MAX) return false;
                    fields[f][used++] = *p++;
                }
            }
            if (!closed_quote) return false;
            while (*p == ' ' || *p == '\t') ++p;
            if (*p && *p != ',') return false;
        } else {
            while (*p && *p != ',') {
                if (used + 1 >= PRODUCT_NAME_MAX) return false;
                fields[f][used++] = *p++;
            }
        }
        fields[f][used] = '\0';
        trim_field(fields[f]);
        if (f < 2) { if (*p != ',') return false; ++p; }
        else if (*p && *p != '\r' && *p != '\n') return false;
    }
    return true;
}

static bool parse_price_minor(const char *text, uint32_t *out)
{
    if (!text || !*text || !out) return false;
    uint64_t whole_units = 0;
    uint32_t fractional_minor = 0;
    size_t whole_digits = 0;
    while (isdigit((unsigned char)*text)) {
        whole_units = whole_units * 10 + (unsigned)(*text++ - '0');
        if (whole_units > UINT32_MAX / 100) return false;
        ++whole_digits;
    }
    if (whole_digits == 0) return false;
    if (*text == '.') {
        ++text;
        if (!isdigit((unsigned char)*text)) return false;
        fractional_minor = (unsigned)(*text++ - '0') * 10;
        if (isdigit((unsigned char)*text)) fractional_minor += (unsigned)(*text++ - '0');
    }
    if (*text != '\0') return false;
    *out = (uint32_t)(whole_units * 100 + fractional_minor);
    return true;
}

static bool barcode_valid(const char *barcode)
{
    if (!barcode || !*barcode || strlen(barcode) >= BARCODE_MAX) return false;
    for (const unsigned char *p = (const unsigned char *)barcode; *p; ++p) {
        if (!isalnum(*p) && *p != '-' && *p != '_') return false;
    }
    return true;
}

esp_err_t product_catalog_init(void)
{
    if (catalog_mutex == NULL) {
        catalog_mutex = xSemaphoreCreateMutex();
        if (catalog_mutex == NULL) return ESP_ERR_NO_MEM;
    }
    if (!sd_logger_is_ready()) return ESP_ERR_INVALID_STATE;
    FILE *file = fopen(CATALOG_PATH, "r");
    if (!file) {
        const int e = errno;
        ESP_LOGW(TAG, "catalogue %s unavailable: errno=%d (%s); scanned codes will not be added", CATALOG_PATH, e, strerror(e));
        return e == ENOENT ? ESP_ERR_NOT_FOUND : ESP_FAIL;
    }
    size_t loaded = 0, row_number = 0;
    char line[CATALOG_LINE_MAX];
    while (fgets(line, sizeof(line), file)) {
        ++row_number;
        if (!strchr(line, '\n') && !feof(file)) {
            ESP_LOGW(TAG, "catalogue row %u is too long; skipped", (unsigned)row_number);
            int ch; while ((ch = fgetc(file)) != '\n' && ch != EOF) {}
            continue;
        }
        trim_field(line);
        if (!line[0] || line[0] == '#') continue;
        char fields[3][PRODUCT_NAME_MAX] = {{0}};
        if (!parse_csv_row(line, fields)) {
            ESP_LOGW(TAG, "catalogue row %u is malformed; expected barcode,name,price", (unsigned)row_number);
            continue;
        }
        if (strcmp(fields[0], "barcode") == 0 && strcmp(fields[1], "name") == 0 && strcmp(fields[2], "price") == 0) continue;
        uint32_t price_minor;
        if (!barcode_valid(fields[0]) || !fields[1][0] || !parse_price_minor(fields[2], &price_minor)) {
            ESP_LOGW(TAG, "catalogue row %u has invalid barcode, name, or price; skipped", (unsigned)row_number);
            continue;
        }
        bool duplicate = false;
        for (size_t i = 0; i < loaded; ++i) if (strcmp(catalog[i].barcode, fields[0]) == 0) duplicate = true;
        if (duplicate || loaded >= PRODUCT_CATALOG_MAX_ITEMS) {
            ESP_LOGW(TAG, "catalogue row %u is duplicate or catalogue is full; skipped", (unsigned)row_number);
            continue;
        }
        memcpy(catalog[loaded].barcode, fields[0], strlen(fields[0]) + 1);
        snprintf(catalog[loaded].name, sizeof(catalog[loaded].name), "%s", fields[1]);
        catalog[loaded].price_minor = price_minor;
        ++loaded;
    }
    const int read_error = ferror(file);
    fclose(file);
    if (read_error) return ESP_FAIL;
    catalog_count = loaded;
    catalog_ready = loaded > 0;
    if (!catalog_ready) {
        ESP_LOGW(TAG, "no valid product records in %s; no scanned item will be added", CATALOG_PATH);
        return ESP_ERR_NOT_FOUND;
    }
    ESP_LOGI(TAG, "loaded %u products from %s", (unsigned)catalog_count, CATALOG_PATH);
    return ESP_OK;
}

bool product_catalog_is_ready(void) { return catalog_ready; }
size_t product_catalog_count(void) { return catalog_ready ? catalog_count : 0; }

esp_err_t product_catalog_add_scan(const char *barcode, char *description, size_t description_size)
{
    if (!barcode_valid(barcode)) return ESP_ERR_INVALID_ARG;
    if (description && description_size) description[0] = '\0';
    xSemaphoreTake(catalog_mutex, portMAX_DELAY);
    if (!catalog_ready) { xSemaphoreGive(catalog_mutex); return ESP_ERR_INVALID_STATE; }
    size_t product_index = catalog_count;
    for (size_t i = 0; i < catalog_count; ++i) if (strcmp(catalog[i].barcode, barcode) == 0) { product_index = i; break; }
    if (product_index == catalog_count) { xSemaphoreGive(catalog_mutex); return ESP_ERR_NOT_FOUND; }
    for (size_t i = 0; i < cart_count; ++i) {
        if (cart[i].product_index == product_index) {
            if (cart[i].quantity == UINT16_MAX) { xSemaphoreGive(catalog_mutex); return ESP_ERR_INVALID_SIZE; }
            ++cart[i].quantity;
            if (description && description_size) snprintf(description, description_size, "%s x%u", catalog[product_index].name, (unsigned)cart[i].quantity);
            xSemaphoreGive(catalog_mutex);
            return ESP_OK;
        }
    }
    if (cart_count >= SHOPPING_CART_MAX_LINES) { xSemaphoreGive(catalog_mutex); return ESP_ERR_NO_MEM; }
    cart[cart_count] = (cart_line_t){ .product_index = product_index, .quantity = 1 };
    if (description && description_size) snprintf(description, description_size, "%s x1", catalog[product_index].name);
    ++cart_count;
    xSemaphoreGive(catalog_mutex);
    return ESP_OK;
}

esp_err_t product_catalog_remove(const char *barcode)
{
    if (!barcode_valid(barcode)) return ESP_ERR_INVALID_ARG;
    xSemaphoreTake(catalog_mutex, portMAX_DELAY);
    size_t index = catalog_count;
    for (size_t i = 0; i < catalog_count; ++i) if (strcmp(catalog[i].barcode, barcode) == 0) { index = i; break; }
    if (index == catalog_count) { xSemaphoreGive(catalog_mutex); return ESP_ERR_NOT_FOUND; }
    for (size_t i = 0; i < cart_count; ++i) {
        if (cart[i].product_index == index) {
            if (cart[i].quantity > 1) --cart[i].quantity;
            else { memmove(&cart[i], &cart[i + 1], (cart_count - i - 1) * sizeof(cart[0])); --cart_count; }
            xSemaphoreGive(catalog_mutex);
            return ESP_OK;
        }
    }
    xSemaphoreGive(catalog_mutex);
    return ESP_ERR_NOT_FOUND;
}

void product_catalog_clear(void)
{
    xSemaphoreTake(catalog_mutex, portMAX_DELAY);
    cart_count = 0;
    xSemaphoreGive(catalog_mutex);
}

static bool append_json_text(char *out, size_t cap, size_t *used, const char *text)
{
    for (const unsigned char *p = (const unsigned char *)text; *p; ++p) {
        char encoded[7];
        const char *s = encoded;
        if (*p == '"' || *p == '\\') { encoded[0] = '\\'; encoded[1] = (char)*p; encoded[2] = '\0'; }
        else if (*p < 0x20) snprintf(encoded, sizeof(encoded), "\\u%04x", (unsigned)*p);
        else { encoded[0] = (char)*p; encoded[1] = '\0'; }
        size_t n = strlen(s);
        if (*used + n >= cap) return false;
        memcpy(out + *used, s, n); *used += n;
    }
    return true;
}

esp_err_t product_catalog_format_cart_json(char *out, size_t cap)
{
    if (!out || cap < 64) return ESP_ERR_INVALID_ARG;
    size_t used = (size_t)snprintf(out, cap, "{\"catalog_ready\":%s,\"products\":[", catalog_ready ? "true" : "false");
    if (used >= cap) return ESP_ERR_INVALID_SIZE;
    uint64_t total_minor = 0;
    xSemaphoreTake(catalog_mutex, portMAX_DELAY);
    for (size_t i = 0; i < cart_count; ++i) {
        const product_t *p = &catalog[cart[i].product_index];
        int n = snprintf(out + used, cap - used, "%s{\"barcode\":\"", i ? "," : "");
        if (n < 0 || (size_t)n >= cap - used) { xSemaphoreGive(catalog_mutex); return ESP_ERR_INVALID_SIZE; }
        used += (size_t)n;
        if (!append_json_text(out, cap, &used, p->barcode)) { xSemaphoreGive(catalog_mutex); return ESP_ERR_INVALID_SIZE; }
        n = snprintf(out + used, cap - used, "\",\"name\":\"");
        if (n < 0 || (size_t)n >= cap - used) { xSemaphoreGive(catalog_mutex); return ESP_ERR_INVALID_SIZE; }
        used += (size_t)n;
        if (!append_json_text(out, cap, &used, p->name)) { xSemaphoreGive(catalog_mutex); return ESP_ERR_INVALID_SIZE; }
        n = snprintf(out + used, cap - used, "\",\"price_minor\":%" PRIu32 ",\"quantity\":%u}", p->price_minor, (unsigned)cart[i].quantity);
        if (n < 0 || (size_t)n >= cap - used) { xSemaphoreGive(catalog_mutex); return ESP_ERR_INVALID_SIZE; }
        used += (size_t)n;
        total_minor += (uint64_t)p->price_minor * cart[i].quantity;
    }
    xSemaphoreGive(catalog_mutex);
    int n = snprintf(out + used, cap - used, "],\"total_minor\":%" PRIu64 "}", total_minor);
    if (n < 0 || (size_t)n >= cap - used) return ESP_ERR_INVALID_SIZE;
    return ESP_OK;
}

void product_catalog_print_cart(void)
{
    char json[2048];
    esp_err_t err = product_catalog_format_cart_json(json, sizeof(json));
    if (err == ESP_OK) printf("%s\n", json);
    else printf("Cart unavailable: %s\n", esp_err_to_name(err));
}







void product_catalog_print_checkout_review(void)
{
    if (catalog_mutex == NULL) {
        printf("Checkout review unavailable: catalogue not initialized.\n");
        return;
    }
    xSemaphoreTake(catalog_mutex, portMAX_DELAY);
    if (!catalog_ready) {
        printf("Checkout review unavailable: product catalogue is not loaded.\n");
        xSemaphoreGive(catalog_mutex);
        return;
    }

    printf("\nSMARTCART CHECKOUT REVIEW (not a payment; cart unchanged)\n");
    uint64_t total_minor = 0;
    if (cart_count == 0) printf("Cart is empty.\n");
    for (size_t i = 0; i < cart_count; ++i) {
        const product_t *product = &catalog[cart[i].product_index];
        const uint64_t line_minor = (uint64_t)product->price_minor * cart[i].quantity;
        total_minor += line_minor;
        printf("%-24s x%-4u $%lu.%02lu each  $%llu.%02llu\n",
               product->name, (unsigned)cart[i].quantity,
               (unsigned long)(product->price_minor / 100),
               (unsigned long)(product->price_minor % 100),
               (unsigned long long)(line_minor / 100),
               (unsigned long long)(line_minor % 100));
    }
    printf("TOTAL: $%llu.%02llu\n\n",
           (unsigned long long)(total_minor / 100),
           (unsigned long long)(total_minor % 100));
    xSemaphoreGive(catalog_mutex);
}