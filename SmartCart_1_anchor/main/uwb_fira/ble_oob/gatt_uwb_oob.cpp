/* Copied from the tested reference firmware (Downloads/firmware UWB and App/firmware/main/ble_oob).
 * SmartCart changes: device name (gatt_uwb_oob.h); Phone Pose characteristic CD170005 (Step 2). The Bu03UwbTester app finds the cart by
 * the CD170001 service UUID, so the new name does not affect it. */
/*
 * gatt_uwb_oob.cpp  --  Phase 3: NimBLE GATT server "BU03-UWB-FIRA" (ESP-IDF v5.x NimBLE host).
 *
 * Runs entirely on Core 0 (NimBLE host task). See gatt_uwb_oob.h for the threading model and
 * uwb_oob_protocol.h for the over-the-air layouts. No SPI / DW3000 access happens here.
 */

#include "gatt_uwb_oob.h"

#include <stdio.h>
#include <string.h>
#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_timer.h"

#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "nimble/nimble_npl.h"
#include "host/ble_hs.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "host/ble_uuid.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

static const char *TAG = "uwb_oob";

/* ATT application error codes (0x80..0x9F are application-defined): 0x80 + uwb_oob_error_t. */
#define OOB_ATT_ERR(e)   (0x80 + (int)(e))

/* ------------------------------------------------------------------------------------------------
 * UUIDs (see uwb_oob_protocol.h)
 * ------------------------------------------------------------------------------------------------ */
static const ble_uuid128_t s_svc_uuid     = BLE_UUID128_INIT(UWB_OOB_SVC_UUID_LE);
static const ble_uuid128_t s_devinfo_uuid = BLE_UUID128_INIT(UWB_OOB_CHR_DEVINFO_UUID_LE);
static const ble_uuid128_t s_session_uuid = BLE_UUID128_INIT(UWB_OOB_CHR_SESSION_UUID_LE);
static const ble_uuid128_t s_status_uuid  = BLE_UUID128_INIT(UWB_OOB_CHR_STATUS_UUID_LE);
static const ble_uuid128_t s_pose_uuid    = BLE_UUID128_INIT(UWB_OOB_CHR_POSE_UUID_LE);

/* ------------------------------------------------------------------------------------------------
 * State
 * ------------------------------------------------------------------------------------------------ */
static TaskHandle_t   s_uwb_task    = NULL;
static uint32_t       s_notify_bit  = 0;
static QueueHandle_t  s_cfg_queue   = NULL;

static uwb_oob_device_info_t s_dev_info;

static portMUX_TYPE     s_status_mux = portMUX_INITIALIZER_UNLOCKED;
/* Guarded by s_status_mux. Starts as "radio not ready" until the UWB task publishes IDLE. */
static uwb_oob_status_t s_status = {
    UWB_OOB_STATE_ERROR, UWB_OOB_ERR_RADIO_NOT_READY, 0, 0, UWB_OOB_DISTANCE_INVALID, 0
};

static uint16_t s_devinfo_handle = 0;
static uint16_t s_session_handle = 0;
static uint16_t s_status_handle  = 0;
static uint16_t s_pose_handle    = 0;

/* Phone Pose (SmartCart Step 2). Guarded by s_pose_mux. */
static portMUX_TYPE          s_pose_mux = portMUX_INITIALIZER_UNLOCKED;
static uwb_oob_phone_pose_t  s_pose;
static int64_t               s_pose_time_us = 0;
static bool                  s_have_pose = false;
static uint32_t              s_pose_count = 0;

static uint8_t  s_own_addr_type = 0;
static uint16_t s_conn_handle   = BLE_HS_CONN_HANDLE_NONE;

/* Posted from any task by gatt_uwb_oob_set_status(); runs in the NimBLE host task (Core 0). */
static struct ble_npl_event s_status_ev;

static void start_advertising(void);

/* ------------------------------------------------------------------------------------------------
 * Status helpers
 * ------------------------------------------------------------------------------------------------ */
static void status_snapshot(uwb_oob_status_t *out)
{
    portENTER_CRITICAL(&s_status_mux);
    *out = s_status;
    portEXIT_CRITICAL(&s_status_mux);
}

static void status_ev_fn(struct ble_npl_event *ev)
{
    (void)ev;
    if (s_status_handle != 0) {
        /* Notifies every subscribed client; the value is fetched through status_access(). */
        ble_gatts_chr_updated(s_status_handle);
    }
}

/* Record a validation error from the write handler (Core 0); state is left unchanged. */
static void status_set_error(uwb_oob_error_t e)
{
    portENTER_CRITICAL(&s_status_mux);
    s_status.last_error = (uint8_t)e;
    portEXIT_CRITICAL(&s_status_mux);
    ble_npl_eventq_put(nimble_port_get_dflt_eventq(), &s_status_ev);
}

void gatt_uwb_oob_set_status(const uwb_oob_status_t *st)
{
    if (st == NULL) {
        return;
    }
    portENTER_CRITICAL(&s_status_mux);
    s_status = *st;
    portEXIT_CRITICAL(&s_status_mux);
    if (s_status_handle != 0) {
        /* Non-blocking (xQueueSendToBack with 0 timeout inside); coalesced if already queued. */
        ble_npl_eventq_put(nimble_port_get_dflt_eventq(), &s_status_ev);
    }
}

bool gatt_uwb_oob_receive(uwb_oob_session_config_t *out)
{
    if (s_cfg_queue == NULL || out == NULL) {
        return false;
    }
    return xQueueReceive(s_cfg_queue, out, 0) == pdTRUE;
}

void gatt_uwb_oob_get_local_mac(uint8_t out[2])
{
    out[0] = s_dev_info.mac_addr[0];
    out[1] = s_dev_info.mac_addr[1];
}

/* ------------------------------------------------------------------------------------------------
 * Session Config validation + logging
 * ------------------------------------------------------------------------------------------------ */
static uwb_oob_error_t validate_session_config(const uwb_oob_session_config_t *c)
{
    if (c->config_id != UWB_OOB_CONFIG_ID_1) {
        return UWB_OOB_ERR_BAD_CONFIG_ID;
    }
    if (c->channel != UWB_OOB_CHANNEL) {
        return UWB_OOB_ERR_BAD_CHANNEL;
    }
    if (c->preamble_index != UWB_OOB_PREAMBLE_INDEX) {
        return UWB_OOB_ERR_BAD_PREAMBLE;
    }
    if (c->session_id == 0) {             /* 0 is this protocol's "no session" marker */
        return UWB_OOB_ERR_BAD_SESSION_ID;
    }
    if (c->ranging_interval_ms < UWB_OOB_MIN_RANGING_INTERVAL_MS) {
        return UWB_OOB_ERR_BAD_INTERVAL;
    }
    if (c->command != UWB_OOB_CMD_STOP_RANGING && c->command != UWB_OOB_CMD_START_RANGING &&
        c->command != UWB_OOB_CMD_START_SNIFF) {
        return UWB_OOB_ERR_BAD_COMMAND;
    }
    /* 0xFFFF is the broadcast short address; 0x0000 is unassigned. Neither is a valid peer.
     * Also refuse our own address (both devices would answer to it). */
    const bool all_ff = (c->controller_mac_addr[0] == 0xFF) && (c->controller_mac_addr[1] == 0xFF);
    const bool all_00 = (c->controller_mac_addr[0] == 0x00) && (c->controller_mac_addr[1] == 0x00);
    const bool ours   = (c->controller_mac_addr[0] == s_dev_info.mac_addr[0]) &&
                        (c->controller_mac_addr[1] == s_dev_info.mac_addr[1]);
    if (all_ff || all_00 || ours) {
        return UWB_OOB_ERR_BAD_MAC;
    }
    return UWB_OOB_ERR_NONE;
}

static const char *oob_err_str(uwb_oob_error_t e)
{
    switch (e) {
    case UWB_OOB_ERR_NONE:            return "OK";
    case UWB_OOB_ERR_BAD_LENGTH:      return "BAD_LENGTH";
    case UWB_OOB_ERR_BAD_CONFIG_ID:   return "BAD_CONFIG_ID (must be 1)";
    case UWB_OOB_ERR_BAD_CHANNEL:     return "BAD_CHANNEL (must be 9)";
    case UWB_OOB_ERR_BAD_PREAMBLE:    return "BAD_PREAMBLE (must be 10)";
    case UWB_OOB_ERR_BAD_SESSION_ID:  return "BAD_SESSION_ID (must be != 0)";
    case UWB_OOB_ERR_BAD_INTERVAL:    return "BAD_INTERVAL (must be >= 60 ms)";
    case UWB_OOB_ERR_BAD_COMMAND:     return "BAD_COMMAND (must be 0, 1 or 2)";
    case UWB_OOB_ERR_BAD_MAC:         return "BAD_MAC (0000, FFFF or our own address)";
    case UWB_OOB_ERR_BUSY:            return "BUSY (UWB task queue full)";
    case UWB_OOB_ERR_RADIO_NOT_READY: return "RADIO_NOT_READY";
    case UWB_OOB_ERR_PLL_UNLOCKED:    return "PLL_UNLOCKED";
    default:                          return "?";
    }
}

static void log_session_config(const uwb_oob_session_config_t *c, uint16_t conn_handle)
{
    printf("OOB Session Config (conn %u, 20 bytes):\n", (unsigned)conn_handle);
    printf("  session_id          = 0x%08" PRIX32 " (%" PRIu32 ")\n", c->session_id, c->session_id);
    printf("  config_id           = %u\n", (unsigned)c->config_id);
    printf("  channel             = %u\n", (unsigned)c->channel);
    printf("  preamble_index      = %u\n", (unsigned)c->preamble_index);
    printf("  controller_mac_addr = %02X %02X\n",
           (unsigned)c->controller_mac_addr[0], (unsigned)c->controller_mac_addr[1]);
    printf("  vendor_id           = %02X %02X\n", (unsigned)c->vendor_id[0], (unsigned)c->vendor_id[1]);
    printf("  static_sts_iv       = %02X %02X %02X %02X %02X %02X\n",
           (unsigned)c->static_sts_iv[0], (unsigned)c->static_sts_iv[1], (unsigned)c->static_sts_iv[2],
           (unsigned)c->static_sts_iv[3], (unsigned)c->static_sts_iv[4], (unsigned)c->static_sts_iv[5]);
    printf("  ranging_interval_ms = %u\n", (unsigned)c->ranging_interval_ms);
    printf("  command             = %u (%s)\n", (unsigned)c->command,
           c->command == UWB_OOB_CMD_START_RANGING ? "START_RANGING" :
           c->command == UWB_OOB_CMD_STOP_RANGING  ? "STOP_RANGING"  :
           c->command == UWB_OOB_CMD_START_SNIFF   ? "START_SNIFF"   : "invalid");
}

/* ------------------------------------------------------------------------------------------------
 * GATT access callbacks (NimBLE host task, Core 0)
 * ------------------------------------------------------------------------------------------------ */
static int devinfo_access(uint16_t conn_handle, uint16_t attr_handle,
                          struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)attr_handle;
    (void)arg;
    if (ctxt->op != BLE_GATT_ACCESS_OP_READ_CHR) {
        return BLE_ATT_ERR_UNLIKELY;
    }
    printf("OOB Device Info read (conn %u)\n", (unsigned)conn_handle);
    const int rc = os_mbuf_append(ctxt->om, &s_dev_info, sizeof(s_dev_info));
    return (rc == 0) ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

static int session_access(uint16_t conn_handle, uint16_t attr_handle,
                          struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)attr_handle;
    (void)arg;
    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) {
        return BLE_ATT_ERR_UNLIKELY;
    }

    const uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
    if (len != sizeof(uwb_oob_session_config_t)) {
        printf("OOB Session Config REJECTED: %u bytes, expected %u\n",
               (unsigned)len, (unsigned)sizeof(uwb_oob_session_config_t));
        status_set_error(UWB_OOB_ERR_BAD_LENGTH);
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }

    uwb_oob_session_config_t cfg;
    uint16_t copied = 0;
    int rc = ble_hs_mbuf_to_flat(ctxt->om, &cfg, sizeof(cfg), &copied);
    if (rc != 0 || copied != sizeof(cfg)) {
        ESP_LOGE(TAG, "ble_hs_mbuf_to_flat rc=%d copied=%u", rc, (unsigned)copied);
        status_set_error(UWB_OOB_ERR_BAD_LENGTH);
        return BLE_ATT_ERR_UNLIKELY;
    }

    /* The ESP32 is little-endian, so the packed struct already holds the LE integers. */
    log_session_config(&cfg, conn_handle);

    uwb_oob_error_t err = validate_session_config(&cfg);
    if (err == UWB_OOB_ERR_NONE) {
        uwb_oob_status_t st;
        status_snapshot(&st);
        if (st.state == UWB_OOB_STATE_ERROR && st.last_error == UWB_OOB_ERR_RADIO_NOT_READY) {
            err = UWB_OOB_ERR_RADIO_NOT_READY;
        }
    }
    if (err == UWB_OOB_ERR_NONE) {
        if (xQueueSend(s_cfg_queue, &cfg, 0) != pdTRUE) {
            err = UWB_OOB_ERR_BUSY;
        } else {
            (void)xTaskNotify(s_uwb_task, s_notify_bit, eSetBits);
        }
    }

    if (err != UWB_OOB_ERR_NONE) {
        printf("OOB Session Config REJECTED: %s (ATT error 0x%02X)\n", oob_err_str(err),
               (unsigned)OOB_ATT_ERR(err));
        status_set_error(err);
        return OOB_ATT_ERR(err);
    }
    printf("OOB Session Config VALID -> queued for UWB task (core 1)\n");
    return 0;
}

static int status_access(uint16_t conn_handle, uint16_t attr_handle,
                         struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle;
    (void)attr_handle;
    (void)arg;
    if (ctxt->op != BLE_GATT_ACCESS_OP_READ_CHR) {
        return BLE_ATT_ERR_UNLIKELY;
    }
    uwb_oob_status_t st;
    status_snapshot(&st);
    const int rc = os_mbuf_append(ctxt->om, &st, sizeof(st));
    return (rc == 0) ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

/* Phone Pose write (SmartCart Step 2): store the latest value; the cart's control code polls it. */
static int pose_access(uint16_t conn_handle, uint16_t attr_handle,
                       struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle;
    (void)attr_handle;
    (void)arg;
    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) {
        return BLE_ATT_ERR_UNLIKELY;
    }
    if (OS_MBUF_PKTLEN(ctxt->om) != sizeof(uwb_oob_phone_pose_t)) {
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }
    uwb_oob_phone_pose_t p;
    uint16_t copied = 0;
    if (ble_hs_mbuf_to_flat(ctxt->om, &p, sizeof(p), &copied) != 0 || copied != sizeof(p)) {
        return BLE_ATT_ERR_UNLIKELY;
    }
    portENTER_CRITICAL(&s_pose_mux);
    s_pose = p;
    s_pose_time_us = esp_timer_get_time();
    s_have_pose = true;
    s_pose_count++;
    const uint32_t count = s_pose_count;
    portEXIT_CRITICAL(&s_pose_mux);

    if ((count % 10u) == 1u) {   /* about every 2 s at 5 Hz, so the serial log stays readable */
        printf("Phone pose #%u: dist=%u cm az=%.1f el=%.1f heading=%.1f acc=%u flags=0x%02X\n",
               (unsigned)p.seq, (unsigned)p.distance_cm,
               p.azimuth_ddeg == UWB_OOB_ANGLE_INVALID ? -999.0 : p.azimuth_ddeg / 10.0,
               p.elevation_ddeg == UWB_OOB_ANGLE_INVALID ? -999.0 : p.elevation_ddeg / 10.0,
               p.heading_ddeg == UWB_OOB_HEADING_INVALID ? -999.0 : p.heading_ddeg / 10.0,
               (unsigned)p.heading_accuracy, (unsigned)p.flags);
    }
    return 0;
}

bool gatt_uwb_oob_get_phone_pose(uwb_oob_phone_pose_t *out, uint32_t *age_ms)
{
    if (out == NULL) {
        return false;
    }
    portENTER_CRITICAL(&s_pose_mux);
    const bool have = s_have_pose;
    *out = s_pose;
    const int64_t t = s_pose_time_us;
    portEXIT_CRITICAL(&s_pose_mux);
    if (age_ms != NULL) {
        *age_ms = have ? (uint32_t)((esp_timer_get_time() - t) / 1000) : UINT32_MAX;
    }
    return have;
}

/* ------------------------------------------------------------------------------------------------
 * GATT table. Filled at runtime (C++ cannot use out-of-order designated initializers, and the
 * struct layout gained fields across NimBLE versions); zero entries terminate each array.
 * ------------------------------------------------------------------------------------------------ */
static struct ble_gatt_chr_def s_chrs[5];
static struct ble_gatt_svc_def s_svcs[2];

static void build_gatt_table(void)
{
    memset(s_chrs, 0, sizeof(s_chrs));
    memset(s_svcs, 0, sizeof(s_svcs));

    s_chrs[0].uuid       = &s_devinfo_uuid.u;
    s_chrs[0].access_cb  = devinfo_access;
    s_chrs[0].flags      = BLE_GATT_CHR_F_READ;
    s_chrs[0].val_handle = &s_devinfo_handle;

    s_chrs[1].uuid       = &s_session_uuid.u;
    s_chrs[1].access_cb  = session_access;
    s_chrs[1].flags      = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP;
    s_chrs[1].val_handle = &s_session_handle;

    s_chrs[2].uuid       = &s_status_uuid.u;
    s_chrs[2].access_cb  = status_access;
    s_chrs[2].flags      = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY;   /* CCCD added by NimBLE */
    s_chrs[2].val_handle = &s_status_handle;

    s_chrs[3].uuid       = &s_pose_uuid.u;
    s_chrs[3].access_cb  = pose_access;
    s_chrs[3].flags      = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP;
    s_chrs[3].val_handle = &s_pose_handle;

    s_svcs[0].type            = BLE_GATT_SVC_TYPE_PRIMARY;
    s_svcs[0].uuid            = &s_svc_uuid.u;
    s_svcs[0].characteristics = s_chrs;
}

/* ------------------------------------------------------------------------------------------------
 * GAP
 * ------------------------------------------------------------------------------------------------ */
static int gap_event(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            s_conn_handle = event->connect.conn_handle;
            printf("BLE connected, conn %u\n", (unsigned)s_conn_handle);
        } else {
            printf("BLE connect failed, status %d; advertising again\n", event->connect.status);
            start_advertising();
        }
        return 0;

    case BLE_GAP_EVENT_DISCONNECT:
        printf("BLE disconnected, conn %u, reason 0x%03X; advertising again\n",
               (unsigned)event->disconnect.conn.conn_handle, (unsigned)event->disconnect.reason);
        s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
        portENTER_CRITICAL(&s_pose_mux);
        s_have_pose = false;          /* a pose from an old connection must not steer the cart */
        portEXIT_CRITICAL(&s_pose_mux);
        start_advertising();
        return 0;

    case BLE_GAP_EVENT_ADV_COMPLETE:
        start_advertising();
        return 0;

    case BLE_GAP_EVENT_SUBSCRIBE:
        if (event->subscribe.attr_handle == s_status_handle) {
            printf("Status notifications %s (conn %u)\n",
                   event->subscribe.cur_notify ? "ENABLED" : "disabled",
                   (unsigned)event->subscribe.conn_handle);
        }
        return 0;

    case BLE_GAP_EVENT_MTU:
        printf("ATT MTU = %u (conn %u)\n", (unsigned)event->mtu.value,
               (unsigned)event->mtu.conn_handle);
        return 0;

    default:
        return 0;
    }
}

static void start_advertising(void)
{
    /* Advertising PDU: flags (3) + complete 128-bit service UUID list (18) = 21 of 31 bytes. */
    struct ble_hs_adv_fields adv;
    memset(&adv, 0, sizeof(adv));
    adv.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    adv.uuids128 = &s_svc_uuid;
    adv.num_uuids128 = 1;
    adv.uuids128_is_complete = 1;
    int rc = ble_gap_adv_set_fields(&adv);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_gap_adv_set_fields rc=%d", rc);
        return;
    }

    /* Scan response: the complete local name (2 + 13 bytes). */
    struct ble_hs_adv_fields rsp;
    memset(&rsp, 0, sizeof(rsp));
    rsp.name = (const uint8_t *)GATT_UWB_OOB_DEVICE_NAME;
    rsp.name_len = (uint8_t)strlen(GATT_UWB_OOB_DEVICE_NAME);
    rsp.name_is_complete = 1;
    rc = ble_gap_adv_rsp_set_fields(&rsp);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_gap_adv_rsp_set_fields rc=%d", rc);
        return;
    }

    struct ble_gap_adv_params params;
    memset(&params, 0, sizeof(params));
    params.conn_mode = BLE_GAP_CONN_MODE_UND;
    params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    rc = ble_gap_adv_start(s_own_addr_type, NULL, BLE_HS_FOREVER, &params, gap_event, NULL);
    if (rc != 0 && rc != BLE_HS_EALREADY) {
        ESP_LOGE(TAG, "ble_gap_adv_start rc=%d", rc);
        return;
    }
    printf("BLE advertising as \"%s\"\n", GATT_UWB_OOB_DEVICE_NAME);
}

static void on_sync(void)
{
    int rc = ble_hs_util_ensure_addr(0);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_hs_util_ensure_addr rc=%d", rc);
        return;
    }
    rc = ble_hs_id_infer_auto(0, &s_own_addr_type);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_hs_id_infer_auto rc=%d", rc);
        return;
    }
    uint8_t a[6] = {0};
    rc = ble_hs_id_copy_addr(s_own_addr_type, a, NULL);
    if (rc == 0) {
        printf("BLE address %02X:%02X:%02X:%02X:%02X:%02X (type %u)\n",
               a[5], a[4], a[3], a[2], a[1], a[0], (unsigned)s_own_addr_type);
    }
    start_advertising();
}

static void on_reset(int reason)
{
    ESP_LOGW(TAG, "NimBLE host reset, reason %d", reason);
}

static void host_task(void *param)
{
    (void)param;
    ESP_LOGI(TAG, "NimBLE host task on core %d", (int)xPortGetCoreID());
    nimble_port_run();               /* returns only after nimble_port_stop() */
    nimble_port_freertos_deinit();
}

/* ------------------------------------------------------------------------------------------------
 * Device Info: our 2-byte short UWB address from the factory eFuse MAC.
 * ------------------------------------------------------------------------------------------------ */
static esp_err_t build_device_info(void)
{
    uint8_t mac[6] = {0};
    esp_err_t err = esp_efuse_mac_get_default(mac);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_efuse_mac_get_default: %s", esp_err_to_name(err));
        return err;
    }
    uint8_t a0 = mac[5];
    uint8_t a1 = mac[4];
    /* Avoid 0x0000 (unassigned) and 0xFFFF / 0xFFFE (broadcast / reserved short addresses). */
    if ((a0 == 0x00 && a1 == 0x00) || (a1 == 0xFF && (a0 == 0xFF || a0 == 0xFE))) {
        a0 ^= 0x5A;
        a1 ^= 0xA5;
    }

    memset(&s_dev_info, 0, sizeof(s_dev_info));
    s_dev_info.fira_version_major       = UWB_OOB_FIRA_VERSION_MAJOR;
    s_dev_info.fira_version_minor       = UWB_OOB_FIRA_VERSION_MINOR;
    s_dev_info.device_role              = UWB_OOB_DEVICE_ROLE_RESPONDER;
    s_dev_info.supported_config_ids     = UWB_OOB_CONFIG_MASK(UWB_OOB_CONFIG_ID_1);
    s_dev_info.supported_channel        = UWB_OOB_CHANNEL;
    s_dev_info.mac_addr[0]              = a0;
    s_dev_info.mac_addr[1]              = a1;
    s_dev_info.supported_preamble_index = UWB_OOB_PREAMBLE_INDEX;

    const uint8_t *p = (const uint8_t *)&s_dev_info;
    printf("OOB Device Info (8 bytes): %02X %02X %02X %02X %02X %02X %02X %02X\n",
           p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7]);
    return ESP_OK;
}

/* ------------------------------------------------------------------------------------------------
 * Public init
 * ------------------------------------------------------------------------------------------------ */
esp_err_t gatt_uwb_oob_init(TaskHandle_t uwb_task, uint32_t notify_bit)
{
    if (uwb_task == NULL || notify_bit == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_cfg_queue != NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    s_uwb_task = uwb_task;
    s_notify_bit = notify_bit;

    s_cfg_queue = xQueueCreate(GATT_UWB_OOB_QUEUE_LEN, sizeof(uwb_oob_session_config_t));
    if (s_cfg_queue == NULL) {
        return ESP_ERR_NO_MEM;
    }

    esp_err_t err = build_device_info();
    if (err != ESP_OK) {
        return err;
    }

    err = nimble_port_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nimble_port_init: %s", esp_err_to_name(err));
        return err;
    }
    /* NimBLE logs every notify at INFO ("GATT procedure initiated: notify"), 5x a second while
     * ranging, which splits the ranging log lines. Warnings and errors still print. */
    esp_log_level_set("NimBLE", ESP_LOG_WARN);

    ble_npl_event_init(&s_status_ev, status_ev_fn, NULL);

    ble_hs_cfg.sync_cb  = on_sync;
    ble_hs_cfg.reset_cb = on_reset;
    /* Phase 3: no pairing/bonding (see README_PHASE3.md, security note). */

    ble_svc_gap_init();
    ble_svc_gatt_init();

    build_gatt_table();
    int rc = ble_gatts_count_cfg(s_svcs);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_gatts_count_cfg rc=%d", rc);
        return ESP_FAIL;
    }
    rc = ble_gatts_add_svcs(s_svcs);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_gatts_add_svcs rc=%d", rc);
        return ESP_FAIL;
    }
    rc = ble_svc_gap_device_name_set(GATT_UWB_OOB_DEVICE_NAME);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_svc_gap_device_name_set rc=%d", rc);
        return ESP_FAIL;
    }

    nimble_port_freertos_init(host_task);
    return ESP_OK;
}
