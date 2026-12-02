#include <stdbool.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "deca_device_api.h"
#include "dw3000_hw.h"
#include "dw3000_spi.h"
#include "dw3000_deca_regs.h"
#include "board_config.h"
#include "spi_bus_manager.h"
#include "uwb_probe.h"

#define DW3000_DEVICE_ID_C0 0xDECA0302UL
#define DW3000_DEVICE_ID_C2 0xDECA0312UL

static const char *TAG = "uwb_radio";
static bool initialized;
static bool connected;

/* GPIO12 drives the board's reset MOSFET: high asserts RSTN; low releases it. */
static esp_err_t reset_bu03_radio(void)
{
    const gpio_config_t reset_ctrl = {
        .pin_bit_mask = 1ULL << UWB_RESET_CTL_PIN,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&reset_ctrl);
    if (err != ESP_OK) return err;
    err = gpio_set_level(UWB_RESET_CTL_PIN, 0);
    if (err != ESP_OK) return err;
    vTaskDelay(pdMS_TO_TICKS(20));
    err = gpio_set_level(UWB_RESET_CTL_PIN, 1);
    if (err != ESP_OK) return err;
    vTaskDelay(pdMS_TO_TICKS(20));
    err = gpio_set_level(UWB_RESET_CTL_PIN, 0);
    if (err != ESP_OK) return err;
    vTaskDelay(pdMS_TO_TICKS(20));
    return ESP_OK;
}

static bool supported_device_id(uint32_t device_id)
{
    return device_id == DW3000_DEVICE_ID_C0 || device_id == DW3000_DEVICE_ID_C2;
}

esp_err_t uwb_probe_read_device_id(uint32_t *device_id)
{
    if (!initialized || device_id == NULL) return ESP_ERR_INVALID_STATE;
    *device_id = dwt_readdevid();
    connected = supported_device_id(*device_id) && dwt_check_dev_id() == DWT_SUCCESS;
    return connected ? ESP_OK : ESP_ERR_NOT_FOUND;
}

esp_err_t uwb_probe_init(uint32_t *device_id)
{
    if (device_id == NULL) return ESP_ERR_INVALID_ARG;
    if (initialized) return uwb_probe_read_device_id(device_id);

    esp_err_t err = spi_bus_manager_init();
    if (err != ESP_OK) return err;
    err = reset_bu03_radio();
    if (err != ESP_OK) return err;

    err = dw3000_hw_init();
    if (err != ESP_OK) return err;

    /* Log the raw ID before driver matching so an intermittent SPI/wakeup
     * problem is distinguishable from an unexpected DW3000 silicon ID. */
    dw3000_hw_wakeup();
    uint8_t dev_id_header = 0;
    uint8_t dev_id_bytes[4] = {0};
    const int32_t dev_id_read = dw3000_spi_read(1, &dev_id_header, sizeof(dev_id_bytes), dev_id_bytes);
    if (dev_id_read == DWT_SUCCESS) {
        const uint32_t raw_dev_id = (uint32_t)dev_id_bytes[0] |
                                    ((uint32_t)dev_id_bytes[1] << 8) |
                                    ((uint32_t)dev_id_bytes[2] << 16) |
                                    ((uint32_t)dev_id_bytes[3] << 24);
        ESP_LOGI(TAG, "raw BU03 DEV_ID before driver match: 0x%08lX", (unsigned long)raw_dev_id);
    } else {
        ESP_LOGW(TAG, "raw BU03 DEV_ID SPI read failed before driver match");
    }
    const int probe_result = dw3000_probe_radio(0);
    if (probe_result < 0) {
        ESP_LOGE(TAG, "DW3000 driver match failed (probe result=%d)", probe_result);
        return ESP_FAIL;
    }

    /* The probe helper restores the prior selection; at boot that is NULL.
     * Select radio 0 so legacy dwt_* calls have a valid driver context.
     */
    (void)dw3000_radio_select(0);

    int32_t init_result = dwt_initialise(DWT_READ_OTP_PID | DWT_READ_OTP_LID |
                                         DWT_READ_OTP_BAT | DWT_READ_OTP_TMP);
    if (init_result == DWT_ERROR) return ESP_FAIL;

    int attempts = 1000;
    while (!dwt_checkidlerc() && attempts-- > 0) {
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    if (attempts <= 0) return ESP_ERR_TIMEOUT;

    *device_id = dwt_readdevid();
    connected = supported_device_id(*device_id) && dwt_check_dev_id() == DWT_SUCCESS;
    if (!connected) return ESP_ERR_NOT_FOUND;

    initialized = true;
    ESP_LOGI(TAG, "Qorvo DW3000 driver initialized (DEV_ID=0x%08lX); radio idle, TX/RX and ranging disabled",
             (unsigned long)*device_id);
    return ESP_OK;
}

esp_err_t uwb_probe_configure_idle_phy(uint8_t channel, uint8_t preamble_index, uint32_t *channel_ctrl)
{
    if (!initialized || !connected) return ESP_ERR_INVALID_STATE;
    if (channel_ctrl == NULL || (channel != 5 && channel != 9) ||
        preamble_index < 9 || preamble_index > 12) return ESP_ERR_INVALID_ARG;

    dwt_config_t phy = {
        .chan = channel,
        .txPreambLength = DWT_PLEN_64,
        .rxPAC = DWT_PAC8,
        .txCode = preamble_index,
        .rxCode = preamble_index,
        .sfdType = DWT_SFD_IEEE_4Z,
        .dataRate = DWT_BR_6M8,
        .phrMode = DWT_PHRMODE_STD,
        .phrRate = DWT_PHRRATE_STD,
        .sfdTO = (DWT_PLEN_64 + 1 + 8 - 8),
        .stsMode = DWT_STS_MODE_OFF,
        .stsLength = DWT_STS_LEN_64,
        .pdoaMode = DWT_PDOA_M0,
    };
    if (dwt_configure(&phy) != DWT_SUCCESS) return ESP_FAIL;

    /* CHAN_CTRL is register file 1, offset 0x14. Read it directly through
     * the driver's SPI port so the write can be verified without enabling RX.
     */
    uint8_t header[2] = {0x42, 0x50};
    uint8_t raw[4] = {0};
    if (dw3000_spi_read(sizeof(header), header, sizeof(raw), raw) != DWT_SUCCESS) {
        return ESP_FAIL;
    }
    const uint32_t value = (uint32_t)raw[0] | ((uint32_t)raw[1] << 8) |
                          ((uint32_t)raw[2] << 16) | ((uint32_t)raw[3] << 24);
    const uint32_t expected = ((uint32_t)preamble_index << CHAN_CTRL_TX_PCODE_BIT_OFFSET) |
                              ((uint32_t)preamble_index << CHAN_CTRL_RX_PCODE_BIT_OFFSET) |
                              ((uint32_t)DWT_SFD_IEEE_4Z << CHAN_CTRL_SFD_TYPE_BIT_OFFSET) |
                              (channel == 9 ? 1U : 0U);
    const uint32_t mask = CHAN_CTRL_TX_PCODE_BIT_MASK | CHAN_CTRL_RX_PCODE_BIT_MASK |
                          CHAN_CTRL_SFD_TYPE_BIT_MASK | CHAN_CTRL_RF_CHAN_BIT_MASK;
    *channel_ctrl = value;
    if ((value & mask) != expected) {
        ESP_LOGE(TAG, "PHY register readback mismatch: CHAN_CTRL=0x%08lX expected masked=0x%08lX",
                 (unsigned long)value, (unsigned long)expected);
        return ESP_ERR_INVALID_RESPONSE;
    }
    ESP_LOGI(TAG, "idle PHY verified: channel=%u preamble=%u CHAN_CTRL=0x%08lX; STS/RX/TX/ranging remain off",
             channel, preamble_index, (unsigned long)value);
    return ESP_OK;
}
esp_err_t uwb_probe_receive_only(uint32_t duration_seconds)
{
    if (!initialized || !connected) return ESP_ERR_INVALID_STATE;
    if (duration_seconds == 0 || duration_seconds > 60) return ESP_ERR_INVALID_ARG;

    uint8_t frame[128];
    uint32_t frame_count = 0;
    uint32_t error_count = 0;
    const uint32_t clear_mask = SYS_STATUS_ALL_RX_GOOD | SYS_STATUS_ALL_RX_ERR | SYS_STATUS_ALL_RX_TO;
    const int64_t deadline_us = esp_timer_get_time() + (int64_t)duration_seconds * 1000000LL;

    dwt_forcetrxoff();
    dwt_setrxtimeout(0);
    dwt_write_reg(SYS_STATUS_ID, clear_mask);
    ESP_LOGI(TAG, "BU03 receive-only capture started for %lu seconds; TX remains disabled",
             (unsigned long)duration_seconds);
    if (dwt_rxenable(DWT_START_RX_IMMEDIATE) != DWT_SUCCESS) {
        dwt_forcetrxoff();
        return ESP_FAIL;
    }

    while (esp_timer_get_time() < deadline_us) {
        const uint32_t status = dwt_read_reg(SYS_STATUS_ID);
        if ((status & SYS_STATUS_RXFCG_BIT_MASK) != 0U) {
            const uint16_t raw_length = (uint16_t)(dwt_read_reg(RX_FINFO_ID) & RX_FINFO_RXFLEN_BIT_MASK);
            const uint16_t read_length = raw_length < sizeof(frame) ? raw_length : sizeof(frame);
            if (read_length > 0) dwt_readrxdata(frame, read_length, 0);
            ++frame_count;
            if (frame_count <= 8) {
                ESP_LOGI(TAG, "received frame %lu: length=%u status=0x%08lX; no ranging calculation",
                         (unsigned long)frame_count, raw_length, (unsigned long)status);
                ESP_LOG_BUFFER_HEX_LEVEL(TAG, frame, read_length, ESP_LOG_INFO);
            }
            dwt_write_reg(SYS_STATUS_ID, clear_mask);
            if (esp_timer_get_time() < deadline_us && dwt_rxenable(DWT_START_RX_IMMEDIATE) != DWT_SUCCESS) {
                ESP_LOGW(TAG, "receiver could not re-arm after frame");
                break;
            }
        } else if ((status & (SYS_STATUS_ALL_RX_ERR | SYS_STATUS_ALL_RX_TO)) != 0U) {
            ++error_count;
            if (error_count <= 8) {
                ESP_LOGD(TAG, "receive event status=0x%08lX", (unsigned long)status);
            }
            dwt_write_reg(SYS_STATUS_ID, clear_mask);
            if (esp_timer_get_time() < deadline_us && dwt_rxenable(DWT_START_RX_IMMEDIATE) != DWT_SUCCESS) {
                ESP_LOGW(TAG, "receiver could not re-arm after RX event");
                break;
            }
        } else {
            taskYIELD();
        }
    }

    dwt_forcetrxoff();
    ESP_LOGI(TAG, "BU03 receive-only capture complete: valid_frames=%lu rx_events=%lu; no TX, STS validation, or ranging",
             (unsigned long)frame_count, (unsigned long)error_count);
    return ESP_OK;
}

bool uwb_probe_is_connected(void)
{
    return connected;
}

