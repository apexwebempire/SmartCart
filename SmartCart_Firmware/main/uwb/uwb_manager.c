#include <inttypes.h>
#include <math.h>

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "deca_device_api.h"
#include "dw3000_hw.h"
#include "dw3000_spi.h"
#include "dwhw.h"
#include "dwmac.h"
#include "dwphy.h"
#include "dwproto.h"
#include "pin_config.h"
#include "ranging.h"
#include "spi_bus_manager.h"
#include "uwb_manager.h"

static const char *TAG = "UWB";
static portMUX_TYPE range_lock = portMUX_INITIALIZER_UNLOCKED;
static uwb_range_t latest_ranges[UWB_ANCHOR_COUNT];
static bool have_latest_ranges[UWB_ANCHOR_COUNT];
static bool anchor_enabled[UWB_ANCHOR_COUNT];
static bool anchor_detected[UWB_ANCHOR_COUNT];

/* These match libdeca's ESP-IDF TWR sample. The wearable tag must match. */
#define SMARTCART_UWB_PAN_ID       0xDECA
#define SMARTCART_UWB1_SHORT_ADDR  0x0001
#define SMARTCART_UWB2_SHORT_ADDR  0x0002
#define SMARTCART_UWB_TWR_DELAY_US 2000
#define UWB_ANCHOR_BASELINE_CM    20.0f
#define UWB_MAX_POSITION_AGE_US   1000000LL
#define UWB_MAX_PAIR_SKEW_US      500000LL

/* The schematic's 2N7002 pulls both BU03 RSTN lines low when GPIO12 is high. */
static esp_err_t uwb_board_reset(void)
{
    const gpio_config_t reset_ctrl = {
        .pin_bit_mask = 1ULL << PIN_UWB_RESET_CTRL,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&reset_ctrl);
    if (err != ESP_OK) return err;

    err = gpio_set_level(PIN_UWB_RESET_CTRL, 1);
    if (err != ESP_OK) return err;
    vTaskDelay(pdMS_TO_TICKS(10));

    err = gpio_set_level(PIN_UWB_RESET_CTRL, 0);
    if (err != ESP_OK) return err;
    vTaskDelay(pdMS_TO_TICKS(10));
    return ESP_OK;
}

static void twr_result_callback_for_anchor(uwb_anchor_id_t anchor,
                                           uint64_t src, uint64_t dst,
                                           uint16_t distance_cm,
                                           uint16_t sequence)
{
    if (distance_cm >= TWR_OK_VALUE) {
        ESP_LOGW(TAG, "Ignoring unsuccessful TWR result #%u.", (unsigned)sequence);
        return;
    }

    int64_t received_at_us = esp_timer_get_time();
    portENTER_CRITICAL(&range_lock);
    latest_ranges[anchor].src = src;
    latest_ranges[anchor].dst = dst;
    latest_ranges[anchor].distance_cm = distance_cm;
    latest_ranges[anchor].sequence = sequence;
    latest_ranges[anchor].received_at_us = received_at_us;
    have_latest_ranges[anchor] = true;
    portEXIT_CRITICAL(&range_lock);

    ESP_LOGI(TAG, "TWR #%u src=0x%04" PRIX64 " dst=0x%04" PRIX64
                  " distance=%u cm",
             (unsigned)sequence, src, dst, (unsigned)distance_cm);
}

static void twr_result_callback_anchor1(uint64_t src, uint64_t dst,
                                        uint16_t distance_cm,
                                        uint16_t sequence)
{
    twr_result_callback_for_anchor(UWB_ANCHOR_1, src, dst, distance_cm,
                                   sequence);
}

static void twr_result_callback_anchor2(uint64_t src, uint64_t dst,
                                        uint16_t distance_cm,
                                        uint16_t sequence)
{
    twr_result_callback_for_anchor(UWB_ANCHOR_2, src, dst, distance_cm,
                                   sequence);
}

bool uwb_manager_get_latest_range(uwb_anchor_id_t anchor, uwb_range_t *range)
{
    if (range == NULL || anchor < UWB_ANCHOR_1 || anchor >= UWB_ANCHOR_COUNT) {
        return false;
    }

    portENTER_CRITICAL(&range_lock);
    bool available = have_latest_ranges[anchor];
    if (available) *range = latest_ranges[anchor];
    portEXIT_CRITICAL(&range_lock);
    return available;
}

bool uwb_manager_get_latest_position(uwb_position_t *position)
{
    if (position == NULL) return false;

    uwb_range_t left;
    uwb_range_t right;
    int64_t now_us = esp_timer_get_time();

    portENTER_CRITICAL(&range_lock);
    bool available = have_latest_ranges[UWB_ANCHOR_1] &&
                     have_latest_ranges[UWB_ANCHOR_2];
    if (available) {
        left = latest_ranges[UWB_ANCHOR_1];
        right = latest_ranges[UWB_ANCHOR_2];
    }
    portEXIT_CRITICAL(&range_lock);
    if (!available || left.src != right.src ||
        left.distance_cm == 0 || right.distance_cm == 0) {
        return false;
    }

    int64_t skew_us = left.received_at_us - right.received_at_us;
    if (skew_us < 0) skew_us = -skew_us;
    int64_t newest_us = left.received_at_us > right.received_at_us
                            ? left.received_at_us : right.received_at_us;
    if (skew_us > UWB_MAX_PAIR_SKEW_US ||
        now_us - newest_us > UWB_MAX_POSITION_AGE_US) {
        return false;
    }

    float left_cm = (float)left.distance_cm;
    float right_cm = (float)right.distance_cm;
    float baseline_cm = UWB_ANCHOR_BASELINE_CM;
    float lateral_cm = (left_cm * left_cm - right_cm * right_cm) /
                       (2.0f * baseline_cm);
    float forward_squared = left_cm * left_cm -
                            (lateral_cm + baseline_cm * 0.5f) *
                            (lateral_cm + baseline_cm * 0.5f);
    if (forward_squared < 0.0f) return false;

    position->lateral_cm = lateral_cm;
    position->forward_cm = sqrtf(forward_squared);
    position->sampled_at_us = (left.received_at_us + right.received_at_us) / 2;
    return true;
}

bool uwb_manager_anchor_is_enabled(uwb_anchor_id_t anchor)
{
    if (anchor < UWB_ANCHOR_1 || anchor >= UWB_ANCHOR_COUNT) return false;

    portENTER_CRITICAL(&range_lock);
    bool enabled = anchor_enabled[anchor];
    portEXIT_CRITICAL(&range_lock);
    return enabled;
}

bool uwb_manager_anchor_is_detected(uwb_anchor_id_t anchor)
{
    if (anchor < UWB_ANCHOR_1 || anchor >= UWB_ANCHOR_COUNT) return false;

    portENTER_CRITICAL(&range_lock);
    bool detected = anchor_detected[anchor];
    portEXIT_CRITICAL(&range_lock);
    return detected;
}

static bool uwb_start_anchor(uint8_t radio_id, uwb_anchor_id_t anchor,
                            uint16_t short_address,
                            twr_cb_t result_callback)
{
    struct dwchip_s *previous = dw3000_radio_select(radio_id);
    bool ready = dwhw_init();

    if (ready) {
        portENTER_CRITICAL(&range_lock);
        anchor_detected[anchor] = true;
        portEXIT_CRITICAL(&range_lock);
        ready = dwphy_config();
    }

    if (ready) {
        dwphy_set_antenna_delay(DWPHY_ANTENNA_DELAY);
        ready = dwmac_init(SMARTCART_UWB_PAN_ID, short_address,
                           dwprot_rx_handler, NULL, NULL);
    }

    if (ready) {
        dwmac_set_frame_filter();
        twr_init(SMARTCART_UWB_TWR_DELAY_US, true);
        twr_set_observer(result_callback);
        ready = (radio_id == 0
                     ? dw3000_hw_init_interrupt()
                     : dw3000_hw_init_interrupt_radio2()) == ESP_OK;
    }

    if (ready) {
        dwmac_set_rx_reenable(true);
        dwt_forcetrxoff();
        ready = dwt_rxenable(DWT_START_RX_IMMEDIATE) == DWT_SUCCESS;
    }

    if (ready) {
        portENTER_CRITICAL(&range_lock);
        anchor_enabled[anchor] = true;
        portEXIT_CRITICAL(&range_lock);
        ESP_LOGI(TAG, "UWB%u TWR responder ready (PAN 0x%04X, address 0x%04X).",
                 (unsigned)(radio_id + 1), SMARTCART_UWB_PAN_ID,
                 short_address);
    }

    dw3000_radio_restore(previous);
    return ready;
}

esp_err_t uwb_manager_init(void)
{
    if (!spi_bus_manager_is_ready()) {
        ESP_LOGW(TAG, "UWB1 not started: shared SPI2 is unavailable.");
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err = uwb_board_reset();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Shared BU03 reset failed: %s", esp_err_to_name(err));
        return err;
    }

    bool anchor1_spi_ready = dw3000_hw_init() == ESP_OK;
    if (!anchor1_spi_ready) {
        ESP_LOGW(TAG, "UWB1 SPI setup failed; trying UWB2 independently.");
    }

    bool anchor2_spi_ready = dw3000_hw_init_radio2() == ESP_OK;
    if (!anchor2_spi_ready) {
        ESP_LOGW(TAG, "UWB2 SPI device could not be registered.");
    }

    bool anchor1_ready = false;
    if (anchor1_spi_ready) {
        anchor1_ready = uwb_start_anchor(0, UWB_ANCHOR_1,
                                         SMARTCART_UWB1_SHORT_ADDR,
                                         twr_result_callback_anchor1);
        if (!anchor1_ready) {
            ESP_LOGW(TAG, "UWB1 initialization failed.");
            dw3000_hw_fini();
        }
    }

    bool anchor2_ready = false;
    if (anchor2_spi_ready) {
        anchor2_ready = uwb_start_anchor(1, UWB_ANCHOR_2,
                                         SMARTCART_UWB2_SHORT_ADDR,
                                         twr_result_callback_anchor2);
        if (!anchor2_ready) {
            ESP_LOGW(TAG, "UWB2 initialization failed.");
            dw3000_hw_fini_radio2();
        }
    }

    if (!anchor1_ready && !anchor2_ready) {
        return ESP_FAIL;
    }

    if (!anchor1_ready) {
        ESP_LOGW(TAG, "UWB1 unavailable; operating with UWB2 only.");
    }
    if (!anchor2_ready) {
        ESP_LOGW(TAG, "UWB2 unavailable; operating with UWB1 only.");
    }
    return ESP_OK;
}
