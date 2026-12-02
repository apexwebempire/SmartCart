#include "smartcart_ble_oob.h"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "esp_nimble_hci.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "host/ble_hs.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "cJSON.h"

/* Keep these byte-for-byte in sync with the Android app UUIDs. */
static const ble_uuid128_t s_service_uuid = BLE_UUID128_INIT(
    0x52, 0x41, 0x43, 0x53, 0x4f, 0x6d, 0x1a, 0x9b,
    0x2d, 0x4f, 0x4a, 0x7c, 0x01, 0x00, 0x2e, 0x7b);
static const ble_uuid128_t s_config_uuid = BLE_UUID128_INIT(
    0x52, 0x41, 0x43, 0x53, 0x4f, 0x6d, 0x1a, 0x9b,
    0x2d, 0x4f, 0x4a, 0x7c, 0x02, 0x00, 0x2e, 0x7b);

static const char *TAG = "cart_ble_oob";
static uint8_t s_address_type;
static smartcart_uwb_oob_config_t s_config;
static volatile uint32_t s_config_generation;
static void advertise(void);

static int gap_event(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    if (event->type == BLE_GAP_EVENT_DISCONNECT) {
        memset(&s_config, 0, sizeof(s_config));
        ++s_config_generation;
        advertise();
    }
    return 0;
}

static int config_access(uint16_t conn_handle, uint16_t attr_handle,
                         struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle;
    (void)attr_handle;
    (void)arg;
    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) {
        return BLE_ATT_ERR_UNLIKELY;
    }

    char payload[192] = {0};
    uint16_t payload_len = 0;
    if (OS_MBUF_PKTLEN(ctxt->om) >= sizeof(payload) ||
        ble_hs_mbuf_to_flat(ctxt->om, payload, sizeof(payload) - 1, &payload_len) != 0) {
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }
    payload[payload_len] = '\0';

    cJSON *root = cJSON_Parse(payload);
    const cJSON *address = root ? cJSON_GetObjectItemCaseSensitive(root, "phone_address") : NULL;
    const cJSON *anchor = root ? cJSON_GetObjectItemCaseSensitive(root, "anchor_address") : NULL;
    const cJSON *channel = root ? cJSON_GetObjectItemCaseSensitive(root, "channel") : NULL;
    const cJSON *preamble = root ? cJSON_GetObjectItemCaseSensitive(root, "preamble_index") : NULL;
    const cJSON *session_id = root ? cJSON_GetObjectItemCaseSensitive(root, "session_id") : NULL;
    const cJSON *config_type = root ? cJSON_GetObjectItemCaseSensitive(root, "config_type") : NULL;
    const cJSON *key_info = root ? cJSON_GetObjectItemCaseSensitive(root, "session_key_info") : NULL;
    bool valid = cJSON_IsString(address) && address->valuestring &&
                 cJSON_IsString(anchor) && anchor->valuestring &&
                 cJSON_IsNumber(channel) && cJSON_IsNumber(preamble) &&
                 cJSON_IsNumber(session_id) && cJSON_IsNumber(config_type) &&
                 cJSON_IsString(key_info) && key_info->valuestring;
    char normalized_phone[6] = {0};
    char normalized_anchor[5] = {0};
    uint8_t parsed_key_info[8] = {0};
    if (valid) {
        unsigned int hi = 0, lo = 0, anchor_value = 0;
        valid = sscanf(address->valuestring, "%2x:%2x", &hi, &lo) == 2 &&
                address->valuestring[2] == ':' && address->valuestring[5] == '\0' &&
                strlen(anchor->valuestring) == 4 &&
                sscanf(anchor->valuestring, "%4x", &anchor_value) == 1 &&
                (channel->valueint == 5 || channel->valueint == 9) &&
                preamble->valueint >= 9 && preamble->valueint <= 12 &&
                session_id->valuedouble >= 1 && session_id->valuedouble <= 4294967295.0 &&
                config_type->valueint == 1 && config_type->valuedouble == 1.0 &&
                strlen(key_info->valuestring) == 16;
        if (valid) {
            snprintf(normalized_phone, sizeof(normalized_phone), "%02X:%02X", hi, lo);
            snprintf(normalized_anchor, sizeof(normalized_anchor), "%04X", anchor_value);
            for (size_t i = 0; i < sizeof(parsed_key_info); ++i) {
                unsigned int byte_value = 0;
                if (sscanf(&key_info->valuestring[i * 2], "%2x", &byte_value) != 1) {
                    valid = false;
                    break;
                }
                parsed_key_info[i] = (uint8_t)byte_value;
            }
        }
    }
    if (valid) {
        memcpy(s_config.phone_address, normalized_phone, sizeof(s_config.phone_address));
        memcpy(s_config.anchor_address, normalized_anchor, sizeof(s_config.anchor_address));
        s_config.channel = (uint8_t)channel->valueint;
        s_config.preamble_index = (uint8_t)preamble->valueint;
        s_config.config_type = (uint8_t)config_type->valueint;
        s_config.session_id = (uint32_t)session_id->valuedouble;
        memcpy(s_config.session_key_info, parsed_key_info, sizeof(parsed_key_info));
        s_config.valid = true;
        ++s_config_generation;
        ESP_LOGI(TAG, "received UWB setup: phone=%s anchor=%s channel=%u preamble=%u session=0x%08" PRIX32 " config=unicast_ds_twr static_sts_info=8B; ranging remains off",
                 s_config.phone_address, s_config.anchor_address, s_config.channel,
                 s_config.preamble_index, s_config.session_id);
    }
    cJSON_Delete(root);
    return valid ? 0 : BLE_ATT_ERR_UNLIKELY;
}

static const struct ble_gatt_chr_def s_characteristics[] = {
    {
        .uuid = &s_config_uuid.u,
        .access_cb = config_access,
        .flags = BLE_GATT_CHR_F_WRITE,
    },
    {0},
};

static const struct ble_gatt_svc_def s_services[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &s_service_uuid.u,
        .characteristics = s_characteristics,
    },
    {0},
};

static void advertise(void)
{
    struct ble_hs_adv_fields fields = {0};
    struct ble_hs_adv_fields rsp_fields = {0};
    const char name[] = "SmartCart";
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.uuids128 = (ble_uuid128_t *)&s_service_uuid;
    fields.num_uuids128 = 1;
    fields.uuids128_is_complete = 1;
    int rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) {
        ESP_LOGE(TAG, "could not set BLE advertising fields: %d", rc);
        return;
    }
    /* Keep the 128-bit service UUID in the primary advertisement for filtering. */
    rsp_fields.name = (const uint8_t *)name;
    rsp_fields.name_len = sizeof(name) - 1;
    rsp_fields.name_is_complete = 1;
    rc = ble_gap_adv_rsp_set_fields(&rsp_fields);
    if (rc != 0) {
        ESP_LOGE(TAG, "could not set BLE scan-response fields: %d", rc);
        return;
    }

    struct ble_gap_adv_params params = {0};
    params.conn_mode = BLE_GAP_CONN_MODE_UND;
    params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    rc = ble_gap_adv_start(s_address_type, NULL, BLE_HS_FOREVER, &params, gap_event, NULL);
    if (rc == 0) {
        ESP_LOGI(TAG, "advertising SmartCart BLE OOB service");
    } else {
        ESP_LOGE(TAG, "could not start BLE advertising: %d", rc);
    }
}

static void on_sync(void)
{
    int rc = ble_hs_id_infer_auto(0, &s_address_type);
    if (rc != 0) {
        ESP_LOGE(TAG, "could not infer BLE address type: %d", rc);
        return;
    }
    advertise();
}

static void host_task(void *arg)
{
    (void)arg;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

bool smartcart_ble_oob_start(void)
{
    int rc = nimble_port_init();
    if (rc != ESP_OK) {
        ESP_LOGE(TAG, "NimBLE init failed: %d", rc);
        return false;
    }
    ble_hs_cfg.sync_cb = on_sync;
    ble_svc_gap_init();
    ble_svc_gatt_init();
    ble_svc_gap_device_name_set("SmartCart");

    rc = ble_gatts_count_cfg(s_services);
    if (rc == 0) rc = ble_gatts_add_svcs(s_services);
    if (rc != 0) {
        ESP_LOGE(TAG, "GATT service registration failed: %d", rc);
        nimble_port_deinit();
        return false;
    }
    nimble_port_freertos_init(host_task);
    return true;
}

bool smartcart_ble_oob_get_config(smartcart_uwb_oob_config_t *out)
{
    if (!out || !s_config.valid) return false;
    *out = s_config;
    return true;
}



uint32_t smartcart_ble_oob_get_generation(void)
{
    return s_config_generation;
}
