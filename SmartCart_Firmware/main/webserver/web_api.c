
#include "web_api.h"

#include "cart_manager.h"
#include "product_catalog.h"
#include "sd_card.h"
#include "hcsr04.h"
#include "uwb_manager.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <ctype.h>
#include <stdbool.h>
#include <inttypes.h>
#include "esp_timer.h"

#include "esp_log.h"

static const char *TAG = "SMARTCART_API";

#define API_RESPONSE_SIZE 32768
#define API_QUERY_SIZE    256

static int hex_value(char character)
{
    if (character >= '0' && character <= '9') return character - '0';
    if (character >= 'a' && character <= 'f') return character - 'a' + 10;
    if (character >= 'A' && character <= 'F') return character - 'A' + 10;
    return -1;
}

/* Decode application/x-www-form-urlencoded query values in place. */
static bool url_decode_query_value(char *value)
{
    char *read = value;
    char *write = value;

    while (*read != '\0') {
        if (*read == '+') {
            *write++ = ' ';
            read++;
        } else if (*read == '%') {
            int high = hex_value(read[1]);
            int low = read[1] != '\0' ? hex_value(read[2]) : -1;
            if (high < 0 || low < 0) return false;
            unsigned char decoded = (unsigned char)((high << 4) | low);
            if (decoded == 0 || decoded < 0x20 || decoded == 0x7F) {
                return false;
            }
            *write++ = (char)decoded;
            read += 3;
        } else {
            *write++ = *read++;
        }
    }

    *write = '\0';
    return true;
}


/* =========================================================
   JSON HELPER FUNCTIONS
   ========================================================= */

/* Append formatted text safely. */
static bool append_format(
    char *buffer,
    size_t capacity,
    size_t *used,
    const char *format,
    ...
)
{
    if (buffer == NULL || used == NULL ||
        format == NULL || *used >= capacity) {
        return false;
    }

    va_list args;
    va_start(args, format);

    int written = vsnprintf(
        buffer + *used,
        capacity - *used,
        format,
        args
    );

    va_end(args);

    if (written < 0 ||
        (size_t)written >= capacity - *used) {
        return false;
    }

    *used += (size_t)written;

    return true;
}


/* Append a JSON-escaped string. */
static bool append_json_string(
    char *buffer,
    size_t capacity,
    size_t *used,
    const char *value
)
{
    if (!append_format(buffer, capacity, used, "\"")) {
        return false;
    }

    if (value == NULL) {
        value = "";
    }

    for (const unsigned char *p =
             (const unsigned char *)value;
         *p != '\0'; p++) {

        switch (*p) {

            case '"':
                if (!append_format(
                        buffer, capacity, used, "\\\"")) {
                    return false;
                }
                break;

            case '\\':
                if (!append_format(
                        buffer, capacity, used, "\\\\")) {
                    return false;
                }
                break;

            case '\n':
                if (!append_format(
                        buffer, capacity, used, "\\n")) {
                    return false;
                }
                break;

            case '\r':
                if (!append_format(
                        buffer, capacity, used, "\\r")) {
                    return false;
                }
                break;

            case '\t':
                if (!append_format(
                        buffer, capacity, used, "\\t")) {
                    return false;
                }
                break;

            default:

                if (*p < 0x20) {
                    if (!append_format(
                            buffer,
                            capacity,
                            used,
                            "\\u%04x",
                            *p)) {
                        return false;
                    }
                } else {
                    if (!append_format(
                            buffer,
                            capacity,
                            used,
                            "%c",
                            *p)) {
                        return false;
                    }
                }

                break;
        }
    }

    return append_format(buffer, capacity, used, "\"");
}


/* Append a product object. */
static bool append_product_json(
    char *buffer,
    size_t capacity,
    size_t *used,
    const product_t *product
)
{
    if (product == NULL) {
        return false;
    }

    if (!append_format(
            buffer, capacity, used,
            "{\"barcode\":")) {
        return false;
    }

    if (!append_json_string(
            buffer, capacity, used,
            product->barcode)) {
        return false;
    }

    if (!append_format(
            buffer, capacity, used,
            ",\"name\":")) {
        return false;
    }

    if (!append_json_string(
            buffer, capacity, used,
            product->name)) {
        return false;
    }

    if (!append_format(
            buffer, capacity, used,
            ",\"category\":")) {
        return false;
    }

    if (!append_json_string(
            buffer, capacity, used,
            product->category)) {
        return false;
    }

    return append_format(
        buffer,
        capacity,
        used,
        ",\"price\":%u.%02u}",
        (unsigned int)(product->price_cents / 100U),
        (unsigned int)(product->price_cents % 100U)
    );
}


/* Case-insensitive substring matching. */
static bool contains_case_insensitive(
    const char *text,
    const char *search
)
{
    if (text == NULL || search == NULL) {
        return false;
    }

    if (search[0] == '\0') {
        return true;
    }

    size_t search_length = strlen(search);

    while (*text != '\0') {

        size_t i = 0;

        while (
            i < search_length &&
            text[i] != '\0' &&
            tolower((unsigned char)text[i]) ==
            tolower((unsigned char)search[i])
        ) {
            i++;
        }

        if (i == search_length) {
            return true;
        }

        text++;
    }

    return false;
}


/* =========================================================
   GET /api/status
   ========================================================= */

static esp_err_t status_handler(httpd_req_t *req)
{
    const char *response =
        "{"
        "\"device\":\"SmartCart\","
        "\"status\":\"online\","
        "\"firmware\":\"ESP-IDF 5.5.6\""
        "}";

    httpd_resp_set_type(req, "application/json");

    ESP_LOGI(TAG, "Status request received");

    return httpd_resp_send(
        req,
        response,
        HTTPD_RESP_USE_STRLEN
    );
}


/* =========================================================
   GET /api/sensors
   ========================================================= */
static esp_err_t sensors_handler(httpd_req_t *req)
{
    float distance[HCSR04_SENSOR_COUNT] = {0};
    esp_err_t result[HCSR04_SENSOR_COUNT];
    char reading[HCSR04_SENSOR_COUNT][24];
    const char *names[] = { "front", "left", "right" };

    for (int i = 0; i < HCSR04_SENSOR_COUNT; ++i) {
        result[i] = hcsr04_get_cached_cm((hcsr04_sensor_t)i, &distance[i]);
        if (result[i] == ESP_OK) {
            snprintf(reading[i], sizeof(reading[i]), "%.1f", (double)distance[i]);
        } else {
            snprintf(reading[i], sizeof(reading[i]), "null");
        }
    }

    char response[192];
    int length = snprintf(response, sizeof(response),
        "{\"%s_cm\":%s,\"%s_cm\":%s,\"%s_cm\":%s}",
        names[0], reading[0], names[1], reading[1], names[2], reading[2]);
    if (length < 0 || (size_t)length >= sizeof(response)) return ESP_FAIL;

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, response, length);
}

/* =========================================================
   GET /api/uwb
   ========================================================= */
static esp_err_t uwb_handler(httpd_req_t *req)
{
    uwb_range_t ranges[UWB_ANCHOR_COUNT];
    bool available[UWB_ANCHOR_COUNT];
    bool enabled[UWB_ANCHOR_COUNT];
    bool detected[UWB_ANCHOR_COUNT];
    uint64_t age_ms[UWB_ANCHOR_COUNT] = {0};
    uwb_position_t position;
    bool position_available = uwb_manager_get_latest_position(&position);
    char anchor_json[UWB_ANCHOR_COUNT][160];
    for (int i = 0; i < UWB_ANCHOR_COUNT; ++i) {
        enabled[i] = uwb_manager_anchor_is_enabled((uwb_anchor_id_t)i);
        detected[i] = uwb_manager_anchor_is_detected((uwb_anchor_id_t)i);
        available[i] = uwb_manager_get_latest_range((uwb_anchor_id_t)i, &ranges[i]);
        if (available[i]) {
            int64_t age_us = esp_timer_get_time() - ranges[i].received_at_us;
            if (age_us < 0) age_us = 0;
            age_ms[i] = (uint64_t)(age_us / 1000);
            int written = snprintf(anchor_json[i], sizeof(anchor_json[i]),
                "{\"id\":%d,\"detected\":%s,\"enabled\":%s,\"distance_cm\":%u,\"sequence\":%u,\"src\":\"%04" PRIX64
                "\",\"age_ms\":%" PRIu64 "}",
                i + 1, detected[i] ? "true" : "false", enabled[i] ? "true" : "false",
                (unsigned)ranges[i].distance_cm,
                (unsigned)ranges[i].sequence, ranges[i].src, age_ms[i]);
            if (written < 0 || (size_t)written >= sizeof(anchor_json[i])) {
                return ESP_FAIL;
            }
        } else {
            int written = snprintf(anchor_json[i], sizeof(anchor_json[i]),
                "{\"id\":%d,\"detected\":%s,\"enabled\":%s,\"distance_cm\":null,\"sequence\":null,\"src\":null,\"age_ms\":null}",
                i + 1, detected[i] ? "true" : "false", enabled[i] ? "true" : "false");
            if (written < 0 || (size_t)written >= sizeof(anchor_json[i])) {
                return ESP_FAIL;
            }
        }
    }

    char response[768];
    char legacy_distance[16], legacy_sequence[16], legacy_src[24], legacy_age[24];
    char position_json[128];
    if (available[UWB_ANCHOR_1]) {
        snprintf(legacy_distance, sizeof(legacy_distance), "%u",
                 (unsigned)ranges[UWB_ANCHOR_1].distance_cm);
        snprintf(legacy_sequence, sizeof(legacy_sequence), "%u",
                 (unsigned)ranges[UWB_ANCHOR_1].sequence);
        snprintf(legacy_src, sizeof(legacy_src), "\"%04" PRIX64 "\"",
                 ranges[UWB_ANCHOR_1].src);
        snprintf(legacy_age, sizeof(legacy_age), "%" PRIu64,
                 age_ms[UWB_ANCHOR_1]);
    } else {
        snprintf(legacy_distance, sizeof(legacy_distance), "null");
        snprintf(legacy_sequence, sizeof(legacy_sequence), "null");
        snprintf(legacy_src, sizeof(legacy_src), "null");
        snprintf(legacy_age, sizeof(legacy_age), "null");
    }

    if (position_available) {
        int64_t age_us = esp_timer_get_time() - position.sampled_at_us;
        if (age_us < 0) age_us = 0;
        snprintf(position_json, sizeof(position_json),
                 "{\"lateral_cm\":%.1f,\"forward_cm\":%.1f,\"age_ms\":%" PRIu64 "}",
                 (double)position.lateral_cm, (double)position.forward_cm,
                 (uint64_t)(age_us / 1000));
    } else {
        snprintf(position_json, sizeof(position_json), "null");
    }

    int length = snprintf(response, sizeof(response),
        "{\"anchors\":[%s,%s],\"position\":%s,\"distance_cm\":%s,\"sequence\":%s,\"src\":%s,\"age_ms\":%s}",
        anchor_json[UWB_ANCHOR_1], anchor_json[UWB_ANCHOR_2],
        position_json, legacy_distance, legacy_sequence, legacy_src, legacy_age);

    if (length < 0 || (size_t)length >= sizeof(response)) return ESP_FAIL;
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, response, length);
}
/* =========================================================
   GET /api/products
   GET /api/products?search=milk
   GET /api/products?barcode=12345
   ========================================================= */

static esp_err_t products_handler(httpd_req_t *req)
{
    /* Check MicroSD availability. */
    if (!sd_card_is_mounted()) {

        ESP_LOGW(TAG, "MicroSD card is not mounted");

        httpd_resp_set_status(
            req,
            "503 Service Unavailable"
        );

        httpd_resp_set_type(
            req,
            "application/json"
        );

        const char *response =
            "{\"success\":false,"
            "\"message\":\"Product catalogue unavailable\"}";

        return httpd_resp_send(
            req,
            response,
            HTTPD_RESP_USE_STRLEN
        );
    }


    /* Read query parameters. */
    char query[API_QUERY_SIZE] = {0};

    char search[PRODUCT_NAME_LENGTH] = {0};

    char barcode[PRODUCT_BARCODE_LENGTH] = {0};

    size_t query_length =
        httpd_req_get_url_query_len(req);

    if (query_length >= sizeof(query)) {

        return httpd_resp_send_err(
            req,
            HTTPD_400_BAD_REQUEST,
            "Query too long"
        );
    }

    if (query_length > 0) {

        esp_err_t err = httpd_req_get_url_query_str(
            req,
            query,
            sizeof(query)
        );

        if (err != ESP_OK) {

            return httpd_resp_send_err(
                req,
                HTTPD_400_BAD_REQUEST,
                "Invalid query"
            );
        }

        esp_err_t search_err =
            httpd_query_key_value(
                query,
                "search",
                search,
                sizeof(search)
            );

        esp_err_t barcode_err =
            httpd_query_key_value(
                query,
                "barcode",
                barcode,
                sizeof(barcode)
            );

        if (search_err == ESP_ERR_HTTPD_RESULT_TRUNC ||
            barcode_err == ESP_ERR_HTTPD_RESULT_TRUNC) {
            return httpd_resp_send_err(
                req,
                HTTPD_400_BAD_REQUEST,
                "Search or barcode parameter too long"
            );
        }

        if ((search_err == ESP_OK &&
             !url_decode_query_value(search)) ||
            (barcode_err == ESP_OK &&
             !url_decode_query_value(barcode))) {
            return httpd_resp_send_err(
                req,
                HTTPD_400_BAD_REQUEST,
                "Invalid URL encoding"
            );
        }

        if (search_err != ESP_OK &&
            barcode_err != ESP_OK) {

            return httpd_resp_send_err(
                req,
                HTTPD_400_BAD_REQUEST,
                "Use search or barcode parameter"
            );
        }

        if (search_err == ESP_OK &&
            barcode_err == ESP_OK) {

            return httpd_resp_send_err(
                req,
                HTTPD_400_BAD_REQUEST,
                "Use only one search parameter"
            );
        }
    }


    /* -----------------------------------------------------
       DIRECT BARCODE LOOKUP
       ----------------------------------------------------- */

    if (barcode[0] != '\0') {

        product_t product = {0};

        if (!product_catalog_find(barcode, &product)) {

            return httpd_resp_send_err(
                req,
                HTTPD_404_NOT_FOUND,
                "Product not found"
            );
        }

        char *response = malloc(1024);

        if (response == NULL) {

            return httpd_resp_send_err(
                req,
                HTTPD_500_INTERNAL_SERVER_ERROR,
                "Insufficient memory"
            );
        }

        size_t used = 0;

        bool ok = append_format(
            response,
            1024,
            &used,
            "{\"count\":1,\"products\":["
        );

        if (ok) {
            ok = append_product_json(
                response,
                1024,
                &used,
                &product
            );
        }

        if (ok) {
            ok = append_format(
                response,
                1024,
                &used,
                "]}"
            );
        }

        if (!ok) {

            free(response);

            return httpd_resp_send_err(
                req,
                HTTPD_500_INTERNAL_SERVER_ERROR,
                "Product response error"
            );
        }

        httpd_resp_set_type(
            req,
            "application/json"
        );

        esp_err_t send_err =
            httpd_resp_send(req, response, used);

        free(response);

        return send_err;
    }


    /* -----------------------------------------------------
       LOAD PRODUCT CATALOGUE
       ----------------------------------------------------- */

    product_t *products = calloc(
        PRODUCT_CATALOG_MAX_ITEMS,
        sizeof(product_t)
    );

    if (products == NULL) {

        return httpd_resp_send_err(
            req,
            HTTPD_500_INTERNAL_SERVER_ERROR,
            "Insufficient memory"
        );
    }

    size_t product_count = 0;

    esp_err_t err = product_catalog_list(
        products,
        PRODUCT_CATALOG_MAX_ITEMS,
        &product_count
    );

    if (err != ESP_OK) {

        free(products);

        ESP_LOGE(
            TAG,
            "Product catalogue read failed: %s",
            esp_err_to_name(err)
        );

        return httpd_resp_send_err(
            req,
            HTTPD_500_INTERNAL_SERVER_ERROR,
            "Could not read product catalogue"
        );
    }


    /* -----------------------------------------------------
       COUNT MATCHING PRODUCTS
       ----------------------------------------------------- */

    size_t result_count = 0;

    for (size_t i = 0; i < product_count; i++) {

        product_t *product = &products[i];

        if (search[0] != '\0' &&
            !contains_case_insensitive(
                product->name, search) &&
            !contains_case_insensitive(
                product->category, search)) {
            continue;
        }

        result_count++;
    }


    /* -----------------------------------------------------
       BUILD JSON RESPONSE
       ----------------------------------------------------- */

    char *response = malloc(API_RESPONSE_SIZE);

    if (response == NULL) {

        free(products);

        return httpd_resp_send_err(
            req,
            HTTPD_500_INTERNAL_SERVER_ERROR,
            "Insufficient memory"
        );
    }

    size_t used = 0;

    bool ok = append_format(
        response,
        API_RESPONSE_SIZE,
        &used,
        "{\"count\":%u,\"products\":[",
        (unsigned int)result_count
    );

    size_t appended = 0;

    for (size_t i = 0;
         ok && i < product_count;
         i++) {

        product_t *product = &products[i];

        if (search[0] != '\0' &&
            !contains_case_insensitive(
                product->name, search) &&
            !contains_case_insensitive(
                product->category, search)) {
            continue;
        }

        if (appended > 0) {

            ok = append_format(
                response,
                API_RESPONSE_SIZE,
                &used,
                ","
            );

            if (!ok) {
                break;
            }
        }

        ok = append_product_json(
            response,
            API_RESPONSE_SIZE,
            &used,
            product
        );

        if (ok) {
            appended++;
        }
    }

    if (ok) {

        ok = append_format(
            response,
            API_RESPONSE_SIZE,
            &used,
            "]}"
        );
    }

    free(products);

    if (!ok) {

        free(response);

        return httpd_resp_send_err(
            req,
            HTTPD_500_INTERNAL_SERVER_ERROR,
            "Product response too large"
        );
    }

    httpd_resp_set_type(
        req,
        "application/json"
    );

    ESP_LOGI(
        TAG,
        "Product request completed: %u products",
        (unsigned int)result_count
    );

    err = httpd_resp_send(
        req,
        response,
        used
    );

    free(response);

    return err;
}


/* =========================================================
   GET /api/cart
   ========================================================= */

static esp_err_t cart_handler(httpd_req_t *req)
{
    shopping_cart_t *snapshot = malloc(sizeof(*snapshot));
    if (snapshot == NULL) {
        return httpd_resp_send_err(
            req,
            HTTPD_500_INTERNAL_SERVER_ERROR,
            "Insufficient memory"
        );
    }

    esp_err_t err = cart_get_snapshot(snapshot);

    if (err != ESP_OK) {

        ESP_LOGE(TAG, "Could not retrieve cart snapshot");
        free(snapshot);

        return httpd_resp_send_err(
            req,
            HTTPD_500_INTERNAL_SERVER_ERROR,
            "Could not retrieve shopping cart"
        );
    }

    char *response = malloc(API_RESPONSE_SIZE);

    if (response == NULL) {
        free(snapshot);

        return httpd_resp_send_err(
            req,
            HTTPD_500_INTERNAL_SERVER_ERROR,
            "Insufficient memory"
        );
    }

    size_t used = 0;

    bool ok = append_format(
        response,
        API_RESPONSE_SIZE,
        &used,
        "{\"item_count\":%u,\"total\":%llu.%02llu,\"items\":[",
        (unsigned int)snapshot->item_count,
        (unsigned long long)(snapshot->total_cents / 100U),
        (unsigned long long)(snapshot->total_cents % 100U)
    );

    for (size_t i = 0;
         ok && i < snapshot->item_count;
         i++) {

        cart_item_t *item = &snapshot->items[i];

        if (i > 0) {

            ok = append_format(
                response,
                API_RESPONSE_SIZE,
                &used,
                ","
            );
        }

        if (!ok) break;

        ok = append_format(
            response,
            API_RESPONSE_SIZE,
            &used,
            "{\"barcode\":"
        );

        if (!ok) break;

        ok = append_json_string(
            response,
            API_RESPONSE_SIZE,
            &used,
            item->product.barcode
        );

        if (!ok) break;

        ok = append_format(
            response,
            API_RESPONSE_SIZE,
            &used,
            ",\"name\":"
        );

        if (!ok) break;

        ok = append_json_string(
            response,
            API_RESPONSE_SIZE,
            &used,
            item->product.name
        );

        if (!ok) break;

        ok = append_format(
            response,
            API_RESPONSE_SIZE,
            &used,
            ",\"category\":"
        );

        if (!ok) break;

        ok = append_json_string(
            response,
            API_RESPONSE_SIZE,
            &used,
            item->product.category
        );

        if (!ok) break;

        ok = append_format(
            response,
            API_RESPONSE_SIZE,
            &used,
            ",\"price\":%u.%02u,\"quantity\":%u}",
            (unsigned int)(item->product.price_cents / 100U),
            (unsigned int)(item->product.price_cents % 100U),
            item->quantity
        );
    }

    if (ok) {

        ok = append_format(
            response,
            API_RESPONSE_SIZE,
            &used,
            "]}"
        );
    }

    if (!ok) {

        free(response);
        free(snapshot);

        return httpd_resp_send_err(
            req,
            HTTPD_500_INTERNAL_SERVER_ERROR,
            "Cart response too large"
        );
    }

    httpd_resp_set_type(
        req,
        "application/json"
    );

    ESP_LOGI(
        TAG,
        "Cart requested: %u items",
        (unsigned int)snapshot->item_count
    );

    err = httpd_resp_send(
        req,
        response,
        used
    );

    free(response);
    free(snapshot);

    return err;
}


/* =========================================================
   POST /api/cart/clear
   ========================================================= */

static esp_err_t cart_clear_handler(httpd_req_t *req)
{
    esp_err_t err = cart_clear_all();

    if (err != ESP_OK) {

        return httpd_resp_send_err(
            req,
            HTTPD_500_INTERNAL_SERVER_ERROR,
            "Could not clear shopping cart"
        );
    }

    ESP_LOGI(TAG, "Shopping cart cleared");

    httpd_resp_set_type(
        req,
        "application/json"
    );

    const char *response =
        "{\"success\":true,\"message\":\"Cart cleared\"}";

    return httpd_resp_send(
        req,
        response,
        HTTPD_RESP_USE_STRLEN
    );
}


/* =========================================================
   POST /api/cart/remove?barcode=PRODUCT_CODE
   ========================================================= */

static esp_err_t cart_remove_handler(httpd_req_t *req)
{
    char query[128] = {0};

    char barcode[PRODUCT_BARCODE_LENGTH] = {0};

    size_t query_length =
        httpd_req_get_url_query_len(req);

    if (query_length == 0 ||
        query_length >= sizeof(query)) {

        return httpd_resp_send_err(
            req,
            HTTPD_400_BAD_REQUEST,
            "Missing or invalid barcode query"
        );
    }

    esp_err_t err = httpd_req_get_url_query_str(
        req,
        query,
        sizeof(query)
    );

    if (err != ESP_OK) {

        return httpd_resp_send_err(
            req,
            HTTPD_400_BAD_REQUEST,
            "Invalid request query"
        );
    }

    err = httpd_query_key_value(
        query,
        "barcode",
        barcode,
        sizeof(barcode)
    );

    if (err == ESP_ERR_HTTPD_RESULT_TRUNC) {
        return httpd_resp_send_err(
            req,
            HTTPD_400_BAD_REQUEST,
            "Barcode parameter too long"
        );
    }

    if (err != ESP_OK || barcode[0] == '\0') {

        return httpd_resp_send_err(
            req,
            HTTPD_400_BAD_REQUEST,
            "Barcode parameter is required"
        );
    }

    if (!url_decode_query_value(barcode)) {
        return httpd_resp_send_err(
            req,
            HTTPD_400_BAD_REQUEST,
            "Invalid URL encoding"
        );
    }

    err = cart_remove_barcode(barcode);

    if (err == ESP_ERR_NOT_FOUND) {

        return httpd_resp_send_err(
            req,
            HTTPD_404_NOT_FOUND,
            "Product not found in cart"
        );
    }

    if (err != ESP_OK) {

        return httpd_resp_send_err(
            req,
            HTTPD_500_INTERNAL_SERVER_ERROR,
            "Could not remove product"
        );
    }

    ESP_LOGI(
        TAG,
        "Removed barcode: %s",
        barcode
    );

    httpd_resp_set_type(
        req,
        "application/json"
    );

    const char *response =
        "{\"success\":true,"
        "\"message\":\"Product quantity reduced\"}";

    return httpd_resp_send(
        req,
        response,
        HTTPD_RESP_USE_STRLEN
    );
}


/* =========================================================
   REGISTER ALL API ROUTES
   ========================================================= */

esp_err_t web_api_register_handlers(httpd_handle_t server)
{
    if (server == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    const httpd_uri_t api_routes[] = {

        {
            .uri = "/api/status",
            .method = HTTP_GET,
            .handler = status_handler,
            .user_ctx = NULL
        },

        {
            .uri = "/api/sensors",
            .method = HTTP_GET,
            .handler = sensors_handler,
            .user_ctx = NULL
        },

        {
            .uri = "/api/uwb",
            .method = HTTP_GET,
            .handler = uwb_handler,
            .user_ctx = NULL
        },

        {
            .uri = "/api/products",
            .method = HTTP_GET,
            .handler = products_handler,
            .user_ctx = NULL
        },

        {
            .uri = "/api/cart",
            .method = HTTP_GET,
            .handler = cart_handler,
            .user_ctx = NULL
        },

        {
            .uri = "/api/cart/clear",
            .method = HTTP_POST,
            .handler = cart_clear_handler,
            .user_ctx = NULL
        },

        {
            .uri = "/api/cart/remove",
            .method = HTTP_POST,
            .handler = cart_remove_handler,
            .user_ctx = NULL
        }
    };

    const size_t route_count =
        sizeof(api_routes) / sizeof(api_routes[0]);

    for (size_t i = 0; i < route_count; i++) {

        esp_err_t err = httpd_register_uri_handler(
            server,
            &api_routes[i]
        );

        if (err != ESP_OK) {

            ESP_LOGE(
                TAG,
                "Failed to register API route: %s",
                api_routes[i].uri
            );

            return err;
        }

        ESP_LOGI(
            TAG,
            "Registered API route: %s",
            api_routes[i].uri
        );
    }

    return ESP_OK;
}
