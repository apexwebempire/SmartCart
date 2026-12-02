#include <inttypes.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "deca_device_api.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "dw3000_hw.h"
#include "dwhw.h"
#include "dwmac.h"
#include "dwphy.h"
#include "dwproto.h"
#include "ranging.h"

#define SMARTCART_UWB_PAN_ID   0xDECA
#define SMARTCART_TAG_MAC16    0x0003
#define SMARTCART_ANCHOR1_MAC  0x0001
#define SMARTCART_ANCHOR2_MAC  0x0002
#define SMARTCART_TWR_DELAY_US 2000
#define TWR_WATCHDOG_TIMEOUT_US 500000LL
#define TAG_UWB_RESET_GPIO GPIO_NUM_25

static const char *TAG = "SMARTCART_TAG";
static uint64_t next_anchor = SMARTCART_ANCHOR1_MAC;

static bool tag_release_uwb_reset(void)
{
    const gpio_config_t reset_config = {
        .pin_bit_mask = 1ULL << TAG_UWB_RESET_GPIO,
        .mode = GPIO_MODE_INPUT_OUTPUT_OD,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    if (gpio_config(&reset_config) != ESP_OK ||
        gpio_set_level(TAG_UWB_RESET_GPIO, 0) != ESP_OK) {
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(2));
    /* Open-drain high releases RSTN to high impedance. */
    if (gpio_set_level(TAG_UWB_RESET_GPIO, 1) != ESP_OK) return false;
    vTaskDelay(pdMS_TO_TICKS(5));
    return true;
}

static void twr_result_callback(uint64_t src, uint64_t dst,
                                uint16_t distance_cm, uint16_t sequence)
{
    if (distance_cm >= TWR_OK_VALUE) {
        ESP_LOGW(TAG, "Range to 0x%04" PRIX64 " failed (sequence %u).",
                 dst, (unsigned)sequence);
        return;
    }

    ESP_LOGI(TAG, "Range to anchor 0x%04" PRIX64 ": %u cm (sequence %u).",
             dst, (unsigned)distance_cm, (unsigned)sequence);
}

void app_main(void)
{
    ESP_LOGI(TAG, "Starting wearable tag, address 0x%04X.",
             SMARTCART_TAG_MAC16);

    if (!tag_release_uwb_reset()) {
        ESP_LOGE(TAG, "Could not release BU03 reset on GPIO25.");
        return;
    }

    const spi_bus_config_t spi_bus_config = {
        .mosi_io_num = 23,
        .miso_io_num = 19,
        .sclk_io_num = 18,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 1024,
    };
    if (spi_bus_initialize(SPI2_HOST, &spi_bus_config, SPI_DMA_CH_AUTO) != ESP_OK) {
        ESP_LOGE(TAG, "SPI2 bus initialization failed.");
        return;
    }

    if (dw3000_hw_init() != ESP_OK) {
        ESP_LOGE(TAG, "DW3000 SPI initialization failed.");
        spi_bus_free(SPI2_HOST);
        return;
    }
    if (!dwhw_init()) {
        ESP_LOGE(TAG, "DW3000 initialization failed.");
        dw3000_hw_fini();
        return;
    }
    if (!dwphy_config()) {
        ESP_LOGE(TAG, "DW3000 PHY configuration failed.");
        dw3000_hw_fini();
        return;
    }
    dwphy_set_antenna_delay(DWPHY_ANTENNA_DELAY);

    if (dw3000_hw_init_interrupt() != ESP_OK ||
        !dwmac_init(SMARTCART_UWB_PAN_ID, SMARTCART_TAG_MAC16,
                    dwprot_rx_handler, NULL, NULL)) {
        ESP_LOGE(TAG, "DW3000 MAC or IRQ initialization failed.");
        dw3000_hw_fini();
        return;
    }

    dwmac_set_frame_filter();
    twr_init(SMARTCART_TWR_DELAY_US, true);
    twr_set_observer(twr_result_callback);
    ESP_LOGI(TAG, "Ready; alternating ranging requests to anchors 0x%04X and 0x%04X.",
             SMARTCART_ANCHOR1_MAC, SMARTCART_ANCHOR2_MAC);

    int64_t twr_started_at_us = 0;
    uint64_t active_anchor = SMARTCART_ANCHOR1_MAC;
    while (true) {
        int64_t now_us = esp_timer_get_time();
        if (twr_in_progress()) {
            if (twr_started_at_us == 0) twr_started_at_us = now_us;
            if (now_us - twr_started_at_us >= TWR_WATCHDOG_TIMEOUT_US) {
                ESP_LOGW(TAG, "TWR to anchor 0x%04" PRIX64
                              " stalled; resetting radio exchange.", active_anchor);
                dwt_forcetrxoff();
                twr_cancel();
                twr_started_at_us = 0;
            }
        } else {
            twr_started_at_us = 0;
            active_anchor = next_anchor;
            if (twr_start(active_anchor)) {
                next_anchor = next_anchor == SMARTCART_ANCHOR1_MAC
                                  ? SMARTCART_ANCHOR2_MAC
                                  : SMARTCART_ANCHOR1_MAC;
                if (twr_in_progress()) twr_started_at_us = now_us;
            } else {
                ESP_LOGW(TAG, "Could not start TWR to anchor 0x%04" PRIX64 ".",
                         next_anchor);
                if (twr_in_progress()) twr_started_at_us = now_us;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
