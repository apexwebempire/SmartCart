/*
 * smartcart_uwb_service.cpp  --  SmartCart FiRa responder (BU03 / DW3000) + BLE OOB setup.
 *
 * Step 1 of the UWB integration (2026-12-01): this follows the tested reference firmware
 * (Downloads/firmware UWB and App/firmware/main/app_main.cpp, ROLE_OOB_RESPONDER) as closely as
 * possible, so the existing Bu03UwbTester app can start ranging with the cart unchanged:
 *   - BLE OOB: the reference GATT server (service CD170001, 20-byte Session Config, 12-byte Status).
 *   - The radio stays in IDLE_PLL until the phone writes START_RANGING; START is refused while the
 *     PLL is unlocked, exactly as in the reference.
 *   - STOP_RANGING (command 0) stops the responder.
 * Cart additions: radio init is retried, results also go to the dashboard and the SD log, and the
 * task stays alive after a radio failure so the phone gets RADIO_NOT_READY instead of silence.
 *
 * Threads: this task runs on Core 1 (DW3000_UWB_CORE). NimBLE runs on Core 0 and only queues
 * validated configs and sends Status notifications; it never touches SPI or the DW3000.
 */
#include "smartcart_uwb_service.h"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "dw3000_device_api.h"
#include "dw3000_port.h"
#include "dw3000_irq.h"
#include "dw3000_board_config.h"
#include "dw3000_regs.h"
#include "uwb_radio_init.h"
#include "fira_scheduler.h"
#include "fira_frames.h"
#include "gatt_uwb_oob.h"
extern "C" {
#include "spi_bus_manager.h"
#include "wifi_dashboard.h"
#include "sd_logger.h"
}

static const char *TAG = "smartcart_uwb";
static constexpr uint32_t TASK_STACK = 8192;
static constexpr UBaseType_t TASK_PRIORITY = configMAX_PRIORITIES - 2; /* as in the reference */
static constexpr uint32_t NOTIFY_OOB_BIT = (1UL << 2); /* bit 0 = DW3000 IRQ, bit 3 = FiRa timer */
static constexpr int RADIO_INIT_ATTEMPTS = 3;

static TaskHandle_t s_task;
static portMUX_TYPE s_state_lock = portMUX_INITIALIZER_UNLOCKED;
static bool s_ble_ready;
static bool s_radio_ready;
static bool s_ranging;
static bool s_have_distance;
static uint32_t s_distance_cm;
static int64_t s_distance_time_us;
static uint32_t s_device_id;

/* Owned by the UWB task (Core 1). */
static uwb_oob_session_config_t s_session;
static bool s_have_session;
static uwb_oob_status_t s_status;

static void set_state(bool ready, bool ranging, bool valid, uint32_t cm)
{
    portENTER_CRITICAL(&s_state_lock);
    s_radio_ready = ready;
    s_ranging = ranging;
    s_have_distance = valid;
    s_distance_cm = cm;
    if (valid) s_distance_time_us = esp_timer_get_time();
    portEXIT_CRITICAL(&s_state_lock);
    wifi_dashboard_set_uwb(ready, ranging, valid, cm);
}

static void publish_status(uwb_oob_state_t state, uwb_oob_error_t err)
{
    s_status.state = (uint8_t)state;
    s_status.last_error = (uint8_t)err;
    s_status.session_id = s_have_session ? s_session.session_id : 0;
    s_status.seq = 0;
    s_status.distance_cm = UWB_OOB_DISTANCE_INVALID;
    s_status.reserved = 0;
    if (s_ble_ready) gatt_uwb_oob_set_status(&s_status);
}

/* fira_scheduler result callback (Core 1). Everything here is non-blocking:
 * gatt_uwb_oob_set_status() posts a NimBLE event, sd_logger only queues the line. */
static void on_result(const fira_result_t *r)
{
    s_status.state = UWB_OOB_STATE_RANGING;
    s_status.last_error = UWB_OOB_ERR_NONE;
    s_status.session_id = r->session_id;
    s_status.seq = r->seq;
    s_status.distance_cm = r->distance_cm;
    s_status.reserved = 0;
    if (s_ble_ready) gatt_uwb_oob_set_status(&s_status);

    if (r->distance_cm != UWB_OOB_DISTANCE_INVALID) {
        set_state(true, true, true, r->distance_cm);
        /* One SD line per round: our distance + the phone's latest angle/heading (Step 2). */
        uwb_oob_phone_pose_t p;
        uint32_t age_ms = 0;
        const bool have_pose = s_ble_ready && gatt_uwb_oob_get_phone_pose(&p, &age_ms);
        (void)sd_logger_log_uwb_round(r->distance_cm, r->seq, have_pose,
                                      have_pose ? p.distance_cm : 0,
                                      have_pose ? p.azimuth_ddeg : UWB_OOB_ANGLE_INVALID,
                                      have_pose ? p.elevation_ddeg : UWB_OOB_ANGLE_INVALID,
                                      have_pose ? p.heading_ddeg : UWB_OOB_HEADING_INVALID,
                                      have_pose ? p.heading_accuracy : 0,
                                      have_pose ? p.flags : 0, age_ms);
    }
}

static void session_from_oob(const uwb_oob_session_config_t *c, fira_session_t *f)
{
    uint8_t mine[2];
    gatt_uwb_oob_get_local_mac(mine);
    memset(f, 0, sizeof(*f));
    f->session_id = c->session_id;
    f->my_addr = fira_addr_from_oob(mine);
    f->peer_addr = fira_addr_from_oob(c->controller_mac_addr);
    memcpy(f->vendor_id, c->vendor_id, sizeof(f->vendor_id));
    memcpy(f->static_sts_iv, c->static_sts_iv, sizeof(f->static_sts_iv));
    f->interval_ms = c->ranging_interval_ms;
}

static void handle_oob_config(const uwb_oob_session_config_t *c)
{
    s_session = *c;
    s_have_session = true;

    if (c->command == UWB_OOB_CMD_START_RANGING) {
        if (fira_scheduler_active()) fira_scheduler_stop();
        uint32_t sys_status = 0;
        esp_err_t err = uwb_radio_check_pll(&sys_status);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "START_RANGING 0x%08" PRIX32 " refused: PLL not locked, SYS_STATUS=0x%08" PRIX32,
                     c->session_id, sys_status);
            set_state(true, false, false, 0);
            publish_status(UWB_OOB_STATE_CONFIGURED, UWB_OOB_ERR_PLL_UNLOCKED);
            return;
        }
        fira_session_t f;
        session_from_oob(c, &f);
        err = fira_scheduler_start_responder(&f);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "fira_scheduler_start_responder: %s", esp_err_to_name(err));
            set_state(true, false, false, 0);
            publish_status(UWB_OOB_STATE_ERROR, UWB_OOB_ERR_RADIO_NOT_READY);
            return;
        }
        ESP_LOGI(TAG, "START_RANGING session 0x%08" PRIX32 ": controller %04X, us %04X, interval %u ms",
                 c->session_id, (unsigned)f.peer_addr, (unsigned)f.my_addr,
                 (unsigned)c->ranging_interval_ms);
        set_state(true, true, false, 0);
        publish_status(UWB_OOB_STATE_RANGING, UWB_OOB_ERR_NONE);
    } else if (c->command == UWB_OOB_CMD_START_SNIFF) {
        ESP_LOGW(TAG, "START_SNIFF is a reference-firmware debug mode; not built into the cart");
        publish_status(UWB_OOB_STATE_CONFIGURED, UWB_OOB_ERR_BAD_COMMAND);
    } else {
        if (fira_scheduler_active()) fira_scheduler_stop();
        ESP_LOGI(TAG, "session 0x%08" PRIX32 " stopped by phone; radio back in IDLE_PLL", c->session_id);
        set_state(true, false, false, 0);   /* last distance is no longer current */
        publish_status(UWB_OOB_STATE_CONFIGURED, UWB_OOB_ERR_NONE);
    }
}

static esp_err_t bring_up_radio(void)
{
    esp_err_t err = spi_bus_manager_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "shared SPI bus unavailable: %s", esp_err_to_name(err));
        return err;
    }
    err = dw3000_port_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "DW3000 port setup failed: %s", esp_err_to_name(err));
        return err;
    }
    err = dw3000_irq_init(xTaskGetCurrentTaskHandle());
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "DW3000 IRQ setup failed: %s", esp_err_to_name(err));
        return err;
    }
    /* Reference Strategy 4 reset + PLL/RF bring-up. The PLL lock occasionally misses its window
     * at boot (seen once in the cart log), so retry the whole bring-up a few times. */
    for (int attempt = 1; attempt <= RADIO_INIT_ATTEMPTS; ++attempt) {
        err = uwb_radio_init();
        if (err == ESP_OK) break;
        ESP_LOGW(TAG, "radio initialization attempt %d/%d failed: %s", attempt,
                 RADIO_INIT_ATTEMPTS, esp_err_to_name(err));
    }
    if (err != ESP_OK) return err;

    s_device_id = dwt_readdevid();
    port_set_dwic_isr(dwt_isr);
    err = fira_scheduler_init(xTaskGetCurrentTaskHandle(), on_result);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "FiRa scheduler initialization failed: %s", esp_err_to_name(err));
        return err;
    }
    dwt_setinterrupt(UWB_RADIO_IRQ_MASK, 0, DWT_ENABLE_INT_ONLY);
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_TX | SYS_STATUS_ALL_RX_GOOD |
                                     SYS_STATUS_ALL_RX_ERR | SYS_STATUS_ALL_RX_TO);
    err = dw3000_port_take_spi_error();
    if (err != ESP_OK) return err;
    /* Clear stale radio/timer bits only: a Session Config queued by BLE meanwhile must survive. */
    (void)ulTaskNotifyValueClear(nullptr, DW3000_NOTIFY_IRQ_BIT | FIRA_NOTIFY_TIMER_BIT);
    err = dw3000_irq_enable();
    if (err != ESP_OK) return err;

    uint32_t sys_status = 0;
    err = uwb_radio_check_pll(&sys_status);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "PLL not locked after bring-up, SYS_STATUS=0x%08" PRIX32, sys_status);
    }
    return err;
}

static void drain_oob(bool radio_ok)
{
    if (!s_ble_ready) return;
    uwb_oob_session_config_t cfg;
    while (gatt_uwb_oob_receive(&cfg)) {
        if (radio_ok) {
            handle_oob_config(&cfg);
        } else {
            s_session = cfg;
            s_have_session = true;
            publish_status(UWB_OOB_STATE_ERROR, UWB_OOB_ERR_RADIO_NOT_READY);
        }
    }
}

static void uwb_mac_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "FiRa responder task on Core %d", (int)xPortGetCoreID());

    const esp_err_t err = bring_up_radio();
    const bool radio_ok = (err == ESP_OK);
    if (radio_ok) {
        set_state(true, false, false, 0);
        publish_status(UWB_OOB_STATE_IDLE, UWB_OOB_ERR_NONE);
        ESP_LOGI(TAG, "BU03 ready (DEV_ID=0x%08lX); waiting for Session Config over BLE (SmartCart-UWB)",
                 (unsigned long)s_device_id);
    } else {
        ESP_LOGE(TAG, "BU03 radio unavailable (%s); BLE stays up and answers RADIO_NOT_READY",
                 esp_err_to_name(err));
        set_state(false, false, false, 0);
        publish_status(UWB_OOB_STATE_ERROR, UWB_OOB_ERR_RADIO_NOT_READY);
    }

    drain_oob(radio_ok); /* a config may have arrived during the slow bring-up */
    for (;;) {
        uint32_t bits = 0;
        (void)xTaskNotifyWait(0, UINT32_MAX, &bits, portMAX_DELAY);
        if (radio_ok && (bits & (DW3000_NOTIFY_IRQ_BIT | FIRA_NOTIFY_TIMER_BIT))) {
            fira_scheduler_handle(bits);
        }
        if (bits & NOTIFY_OOB_BIT) drain_oob(radio_ok);
    }
}

esp_err_t smartcart_uwb_service_start(bool start_ble)
{
    if (s_task != nullptr) return ESP_ERR_INVALID_STATE;
    BaseType_t ok = xTaskCreatePinnedToCore(uwb_mac_task, "uwb_mac", TASK_STACK, nullptr,
                                            TASK_PRIORITY, &s_task, DW3000_UWB_CORE);
    if (ok != pdPASS) return ESP_ERR_NO_MEM;

    if (!start_ble) {
        ESP_LOGW(TAG, "BLE not started (NVS unavailable); the phone cannot start ranging");
        return ESP_OK;
    }
    /* NimBLE controller and host are pinned to Core 0 by sdkconfig; this runs on Core 0. */
    const esp_err_t berr = gatt_uwb_oob_init(s_task, NOTIFY_OOB_BIT);
    if (berr != ESP_OK) {
        ESP_LOGE(TAG, "BLE OOB server failed: %s", esp_err_to_name(berr));
        return berr;
    }
    portENTER_CRITICAL(&s_state_lock);
    s_ble_ready = true;
    portEXIT_CRITICAL(&s_state_lock);
    return ESP_OK;
}

bool smartcart_uwb_service_ble_ready(void)
{
    portENTER_CRITICAL(&s_state_lock);
    const bool v = s_ble_ready;
    portEXIT_CRITICAL(&s_state_lock);
    return v;
}

bool smartcart_uwb_service_radio_ready(void)
{
    portENTER_CRITICAL(&s_state_lock);
    const bool v = s_radio_ready;
    portEXIT_CRITICAL(&s_state_lock);
    return v;
}

bool smartcart_uwb_service_ranging(void)
{
    portENTER_CRITICAL(&s_state_lock);
    const bool v = s_ranging;
    portEXIT_CRITICAL(&s_state_lock);
    return v;
}

bool smartcart_uwb_service_distance(uint32_t *distance_cm)
{
    if (distance_cm == nullptr) return false;
    portENTER_CRITICAL(&s_state_lock);
    const bool valid = s_have_distance;
    *distance_cm = s_distance_cm;
    portEXIT_CRITICAL(&s_state_lock);
    return valid;
}

bool smartcart_uwb_service_distance_age(uint32_t *distance_cm, uint32_t *age_ms)
{
    if (distance_cm == nullptr || age_ms == nullptr) return false;
    portENTER_CRITICAL(&s_state_lock);
    const bool valid = s_have_distance;
    *distance_cm = s_distance_cm;
    const int64_t t = s_distance_time_us;
    portEXIT_CRITICAL(&s_state_lock);
    const int64_t age = valid ? (esp_timer_get_time() - t) / 1000 : INT32_MAX;
    *age_ms = (uint32_t)(age > INT32_MAX ? INT32_MAX : age);
    return valid;
}

uint32_t smartcart_uwb_service_device_id(void)
{
    return s_device_id;
}
