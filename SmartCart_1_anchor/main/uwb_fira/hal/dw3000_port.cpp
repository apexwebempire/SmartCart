/*
 * dw3000_port.cpp
 *
 * ESP-IDF v5.x port for the Qorvo DW3000 driver: SPI3_HOST (VSPI) via driver/spi_master.h,
 * CS / RSTn via driver/gpio.h, delays via esp_rom_delay_us(), IRQ gating via dw3000_irq.
 *
 * Replaces the Arduino SPI.beginTransaction()/SPI.transfer()/digitalWrite() port.
 * Also implements decamutexon()/decamutexoff(), replacing dw3000_mutex.cpp (which only
 * compiles under Arduino).
 *
 * Threading model: every function here is called from task context (the Core 1 UWB task).
 * None of them may be called from an ISR: spi_device_polling_transmit() is not ISR-safe.
 */

#include "dw3000_port.h"
#include "spi_bus_manager.h"
#include "dw3000_irq.h"
#include "dw3000_device_api.h"   /* decaIrqStatus_t, decamutexon/off prototypes */

#include <string.h>
#include <inttypes.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "dw3000_port";

/* Bus max transfer per spi_transaction_t when using DMA. Longer bodies are chunked under one CS. */
#define DW3000_SPI_MAX_CHUNK   4092

static spi_device_handle_t s_dev         = NULL;
static bool                s_bus_ready   = false;
static uint32_t            s_spi_hz      = 0;
static uint32_t            s_req_hz      = 0;   /* last requested SCLK, for no-op detection */
static esp_err_t           s_sticky_err  = ESP_OK;
static portMUX_TYPE        s_err_mux     = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE        s_isr_mux     = portMUX_INITIALIZER_UNLOCKED;
static port_dwic_isr_t     s_dwic_isr    = NULL;

/* ------------------------------------------------------------------------------------------ */
/* Error latching                                                                             */
/* ------------------------------------------------------------------------------------------ */

static void latch_error(esp_err_t err)
{
    if (err == ESP_OK) {
        return;
    }
    taskENTER_CRITICAL(&s_err_mux);
    if (s_sticky_err == ESP_OK) {
        s_sticky_err = err;
    }
    taskEXIT_CRITICAL(&s_err_mux);
}

esp_err_t dw3000_port_take_spi_error(void)
{
    taskENTER_CRITICAL(&s_err_mux);
    esp_err_t err = s_sticky_err;
    s_sticky_err = ESP_OK;
    taskEXIT_CRITICAL(&s_err_mux);
    return err;
}

/* ------------------------------------------------------------------------------------------ */
/* Low-level SPI                                                                              */
/* ------------------------------------------------------------------------------------------ */

/* One full-duplex burst inside an already-open CS window. tx may be NULL (clock out zeros /
 * MOSI idle), rx may be NULL (discard MISO). */
static esp_err_t spi_burst(const uint8_t *tx, uint8_t *rx, size_t len)
{
    size_t off = 0;
    while (off < len) {
        size_t n = len - off;
        if (n > DW3000_SPI_MAX_CHUNK) {
            n = DW3000_SPI_MAX_CHUNK;
        }

        spi_transaction_t t;
        memset(&t, 0, sizeof(t));
        t.length = n * 8;

        if (n <= 4) {
            /* Short transfers (all headers, most register accesses) use the in-descriptor
             * buffers: no DMA bounce buffer, no heap allocation. */
            t.flags = SPI_TRANS_USE_TXDATA | (rx != NULL ? SPI_TRANS_USE_RXDATA : 0);
            if (tx != NULL) {
                memcpy(t.tx_data, tx + off, n);
            }
            t.rxlength = (rx != NULL) ? n * 8 : 0;
        } else {
            t.tx_buffer = (tx != NULL) ? (const void *)(tx + off) : NULL;
            t.rx_buffer = (rx != NULL) ? (void *)(rx + off) : NULL;
            t.rxlength  = (rx != NULL) ? n * 8 : 0;
        }

        esp_err_t err = spi_device_polling_transmit(s_dev, &t);
        if (err != ESP_OK) {
            return err;
        }
        if (n <= 4 && rx != NULL) {
            memcpy(rx + off, t.rx_data, n);
        }
        off += n;
    }
    return ESP_OK;
}

/* One DW3000 transaction: CS low, header, optional body (write or read), CS high.
 * (Reverted to the Phase 2 implementation that read DEV_ID 0xDECA0302.) */
static esp_err_t dw3000_spi_xfer(const uint8_t *hdr, uint16_t hdr_len,
                                 const uint8_t *tx_body, uint8_t *rx_body, uint16_t body_len)
{
    if (s_dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (hdr == NULL || hdr_len == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (body_len != 0 && tx_body == NULL && rx_body == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = spi_device_acquire_bus(s_dev, portMAX_DELAY);
    if (err != ESP_OK) {
        return err;
    }

    err = gpio_set_level(DW3000_PIN_CS, 0);
    if (err == ESP_OK) {
        err = spi_burst(hdr, NULL, hdr_len);
    }
    if (err == ESP_OK && body_len != 0) {
        err = spi_burst(tx_body, rx_body, body_len);
    }

    esp_err_t cs_err = gpio_set_level(DW3000_PIN_CS, 1);
    if (err == ESP_OK) {
        err = cs_err;
    }

    spi_device_release_bus(s_dev);
    return err;
}

/* ------------------------------------------------------------------------------------------ */
/* Driver-facing SPI API (signatures from dw3000_device_api.h)                                */
/* ------------------------------------------------------------------------------------------ */

int writetospi(uint16_t headerLength, uint8_t *headerBuffer, uint16_t bodyLength, uint8_t *bodyBuffer)
{
    esp_err_t err = dw3000_spi_xfer(headerBuffer, headerLength, bodyBuffer, NULL, bodyLength);
    latch_error(err);
    return (err == ESP_OK) ? DWT_SUCCESS : DWT_ERROR;
}

int readfromspi(uint16_t headerLength, uint8_t *headerBuffer, uint16_t readLength, uint8_t *readBuffer)
{
    esp_err_t err = dw3000_spi_xfer(headerBuffer, headerLength, NULL, readBuffer, readLength);
    latch_error(err);
    return (err == ESP_OK) ? DWT_SUCCESS : DWT_ERROR;
}

int writetospiwithcrc(uint16_t headerLength, const uint8_t *headerBuffer, uint16_t bodylength,
                      const uint8_t *bodyBuffer, uint8_t crc8)
{
    /* Header, body and the trailing CRC byte must share one CS-low window. */
    if (s_dev == NULL) {
        latch_error(ESP_ERR_INVALID_STATE);
        return DWT_ERROR;
    }
    if (headerBuffer == NULL || headerLength == 0 || (bodylength != 0 && bodyBuffer == NULL)) {
        latch_error(ESP_ERR_INVALID_ARG);
        return DWT_ERROR;
    }

    esp_err_t err = spi_device_acquire_bus(s_dev, portMAX_DELAY);
    if (err != ESP_OK) {
        latch_error(err);
        return DWT_ERROR;
    }
    err = gpio_set_level(DW3000_PIN_CS, 0);
    if (err == ESP_OK) {
        err = spi_burst(headerBuffer, NULL, headerLength);
    }
    if (err == ESP_OK && bodylength != 0) {
        err = spi_burst(bodyBuffer, NULL, bodylength);
    }
    if (err == ESP_OK) {
        err = spi_burst(&crc8, NULL, 1);
    }
    esp_err_t cs_err = gpio_set_level(DW3000_PIN_CS, 1);
    if (err == ESP_OK) {
        err = cs_err;
    }
    spi_device_release_bus(s_dev);

    latch_error(err);
    return (err == ESP_OK) ? DWT_SUCCESS : DWT_ERROR;
}

/* ------------------------------------------------------------------------------------------ */
/* Delays                                                                                     */
/* ------------------------------------------------------------------------------------------ */

void deca_sleep(uint8_t time_ms)
{
    /* Busy-wait: the driver calls this with 1-2 ms during init/OTP/soft-reset. A 1 kHz tick
     * vTaskDelay(1) can return in < 1 ms, and rule 3 forbids vTaskDelay in the radio path. */
    esp_rom_delay_us((uint32_t)time_ms * 1000u);
}

void deca_usleep(uint8_t time_us)
{
    esp_rom_delay_us(time_us);
}

void Sleep(uint32_t d)
{
    /* Application-level helper kept for example code. Blocks the task; NEVER call it inside a
     * ranging round. Rounds 0 ms up to one tick. */
    TickType_t ticks = pdMS_TO_TICKS(d);
    vTaskDelay(ticks > 0 ? ticks : 1);
}

/* ------------------------------------------------------------------------------------------ */
/* Wake-up                                                                                    */
/* ------------------------------------------------------------------------------------------ */

void wakeup_device_with_io(void)
{
    if (s_dev == NULL) {
        latch_error(ESP_ERR_INVALID_STATE);
        return;
    }
    esp_err_t err = spi_device_acquire_bus(s_dev, portMAX_DELAY);
    if (err != ESP_OK) {
        latch_error(err);
        return;
    }
    err = gpio_set_level(DW3000_PIN_CS, 0);
    esp_rom_delay_us(DW3000_CS_WAKE_LOW_US);
    esp_err_t cs_err = gpio_set_level(DW3000_PIN_CS, 1);
    spi_device_release_bus(s_dev);

    latch_error(err);
    latch_error(cs_err);
}

/* ------------------------------------------------------------------------------------------ */
/* IRQ gating + mutex (replaces dw3000_mutex.cpp)                                             */
/* ------------------------------------------------------------------------------------------ */

uint32_t port_GetEXT_IRQStatus(void)
{
    return dw3000_irq_is_enabled() ? 1UL : 0UL;
}

uint32_t port_CheckEXT_IRQ(void)
{
    return dw3000_irq_level() ? 1UL : 0UL;
}

void port_DisableEXT_IRQ(void)
{
    latch_error(dw3000_irq_disable());
}

void port_EnableEXT_IRQ(void)
{
    latch_error(dw3000_irq_enable());
}

/* The driver brackets SPI sequences (e.g. dwt_forcetrxoff, dwt_setinterrupt) with these.
 * Because our ISR only notifies the UWB task and all SPI work happens in that task, masking
 * the DW3000 GPIO interrupt is sufficient. A FreeRTOS critical section would be WRONG here:
 * spi_device_acquire_bus()/polling_transmit() must not run with interrupts disabled. */
decaIrqStatus_t decamutexon(void)
{
    decaIrqStatus_t s = (decaIrqStatus_t)port_GetEXT_IRQStatus();
    if (s) {
        port_DisableEXT_IRQ();
    }
    return s;
}

void decamutexoff(decaIrqStatus_t s)
{
    if (s) {
        port_EnableEXT_IRQ();
    }
}

void port_set_dwic_isr(port_dwic_isr_t isr)
{
    taskENTER_CRITICAL(&s_isr_mux);
    s_dwic_isr = isr;
    taskEXIT_CRITICAL(&s_isr_mux);
}

port_dwic_isr_t port_get_dwic_isr(void)
{
    taskENTER_CRITICAL(&s_isr_mux);
    port_dwic_isr_t isr = s_dwic_isr;
    taskEXIT_CRITICAL(&s_isr_mux);
    return isr;
}

/* ------------------------------------------------------------------------------------------ */
/* Bring-up                                                                                   */
/* ------------------------------------------------------------------------------------------ */

static esp_err_t add_device(uint32_t hz)
{
    spi_device_interface_config_t dev;
    memset(&dev, 0, sizeof(dev));
    dev.mode           = 0;              /* DW3000 default SPIPOL=0, SPIPHA=0 */
    dev.clock_speed_hz = (int)hz;
    dev.spics_io_num   = -1;             /* CS driven manually, see dw3000_board_config.h */
    dev.queue_size     = 1;
    dev.input_delay_ns = 0;

    spi_device_handle_t h = NULL;
    esp_err_t err = spi_bus_add_device(DW3000_SPI_HOST, &dev, &h);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_add_device(%" PRIu32 " Hz) failed: %s", hz, esp_err_to_name(err));
        return err;
    }

    int khz = 0;
    err = spi_device_get_actual_freq(h, &khz);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi_device_get_actual_freq failed: %s", esp_err_to_name(err));
        esp_err_t rm = spi_bus_remove_device(h);
        if (rm != ESP_OK) {
            ESP_LOGE(TAG, "spi_bus_remove_device failed: %s", esp_err_to_name(rm));
        }
        return err;
    }

    s_dev    = h;
    s_req_hz = hz;
    s_spi_hz = (uint32_t)khz * 1000u;
    ESP_LOGI(TAG, "SPI SCLK requested %" PRIu32 " Hz, actual %" PRIu32 " Hz", hz, s_spi_hz);
    return ESP_OK;
}

esp_err_t dw3000_port_init(void)
{
    if (s_bus_ready) {
        return ESP_ERR_INVALID_STATE;
    }

    /* GPIO15 is the SDSPI driver's chip-select. It stays under SDSPI ownership; do not reset or
     * drive it here. SPI-device bus locking serializes SD and DW3000 transactions. */

    /* CS: push-pull output, idle HIGH. Set the level before switching the pin to output. */
    esp_err_t err = gpio_set_level(DW3000_PIN_CS, 1);
    if (err != ESP_OK) {
        return err;
    }
    gpio_config_t cs = {};
    cs.pin_bit_mask = 1ULL << DW3000_PIN_CS;
    cs.mode         = GPIO_MODE_OUTPUT;
    cs.pull_up_en   = GPIO_PULLUP_DISABLE;
    cs.pull_down_en = GPIO_PULLDOWN_DISABLE;
    cs.intr_type    = GPIO_INTR_DISABLE;
    err = gpio_config(&cs);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "gpio_config(CS) failed: %s", esp_err_to_name(err));
        return err;
    }
    err = gpio_set_level(DW3000_PIN_CS, 1);
    if (err != ESP_OK) {
        return err;
    }

    /* RESET control (GPIO 12 -> Q1 gate, active-high): push-pull output, idle at the RELEASE
     * level (LOW, DW3000 running). Level is latched before the pin becomes an output so it
     * never glitches into reset. Internal pulls off (the board has a 100k gate pull-down). */
    err = gpio_set_level(DW3000_PIN_RST, DW3000_RST_RELEASE_LEVEL);
    if (err != ESP_OK) {
        return err;
    }
    gpio_config_t rst = {};
    rst.pin_bit_mask = 1ULL << DW3000_PIN_RST;
    rst.mode         = GPIO_MODE_OUTPUT;
    rst.pull_up_en   = GPIO_PULLUP_DISABLE;
    rst.pull_down_en = GPIO_PULLDOWN_DISABLE;
    rst.intr_type    = GPIO_INTR_DISABLE;
    err = gpio_config(&rst);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "gpio_config(RST) failed: %s", esp_err_to_name(err));
        return err;
    }
    err = gpio_set_level(DW3000_PIN_RST, DW3000_RST_RELEASE_LEVEL);
    if (err != ESP_OK) {
        return err;
    }

    /* SmartCart initializes SPI2 once for its SD card and UWB devices. Attach the DW3000 to
     * that existing bus instead of calling spi_bus_initialize() a second time. */
    if (!spi_bus_manager_is_ready()) {
        ESP_LOGE(TAG, "SmartCart SPI bus manager is not ready");
        return ESP_ERR_INVALID_STATE;
    }
    s_bus_ready = true;
    err = add_device(DW3000_SPI_SLOW_HZ);
    if (err != ESP_OK) {
        s_bus_ready = false;
        return err;
    }

    (void)dw3000_port_take_spi_error();  /* start clean */
    return ESP_OK;
}

esp_err_t dw3000_port_deinit(void)
{
    if (!s_bus_ready) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_dev != NULL) {
        esp_err_t err = spi_bus_remove_device(s_dev);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "spi_bus_remove_device failed: %s", esp_err_to_name(err));
            return err;
        }
        s_dev = NULL;
    }
    /* The shared bus belongs to SmartCart's spi_bus_manager; only remove this device. */
    esp_err_t err = ESP_OK;
    s_bus_ready = false;
    s_spi_hz = 0;
    s_req_hz = 0;
    return ESP_OK;
}

esp_err_t dw3000_port_set_spi_rate(uint32_t hz)
{
    if (!s_bus_ready || s_dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (hz < 1000u || hz > DW3000_SPI_MAX_HZ) {
        return ESP_ERR_INVALID_ARG;
    }
    if (hz == s_req_hz) {
        return ESP_OK;   /* already attached at this rate: do not tear down / re-add the device */
    }

    esp_err_t err = spi_bus_remove_device(s_dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_remove_device failed: %s", esp_err_to_name(err));
        return err;
    }
    s_dev = NULL;

    err = add_device(hz);
    if (err != ESP_OK) {
        /* Try to restore the safe rate so the device stays reachable. */
        esp_err_t back = add_device(DW3000_SPI_SLOW_HZ);
        if (back != ESP_OK) {
            ESP_LOGE(TAG, "could not restore slow SPI rate: %s", esp_err_to_name(back));
        }
        return err;
    }
    return ESP_OK;
}

uint32_t dw3000_port_get_spi_rate(void)
{
    return s_spi_hz;
}

void port_set_dw_ic_spi_slowrate(void)
{
    latch_error(dw3000_port_set_spi_rate(DW3000_SPI_SLOW_HZ));
}

void port_set_dw_ic_spi_fastrate(void)
{
    latch_error(dw3000_port_set_spi_rate(DW3000_SPI_FAST_HZ));
}

esp_err_t dw3000_port_hard_reset(void)
{
    /* Re-assert push-pull output mode every time, in case anything reconfigured the pin.
     * Latch the RELEASE level first so re-configuring can never glitch into reset. */
    esp_err_t lvl = gpio_set_level(DW3000_PIN_RST, DW3000_RST_RELEASE_LEVEL);
    if (lvl != ESP_OK) {
        return lvl;
    }
    gpio_config_t rst = {};
    rst.pin_bit_mask = 1ULL << DW3000_PIN_RST;
    rst.mode         = GPIO_MODE_OUTPUT;
    rst.pull_up_en   = GPIO_PULLUP_DISABLE;
    rst.pull_down_en = GPIO_PULLDOWN_DISABLE;
    rst.intr_type    = GPIO_INTR_DISABLE;
    esp_err_t err = gpio_config(&rst);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "gpio_config(RST, OUTPUT) failed: %s", esp_err_to_name(err));
        return err;
    }

    /* 1. Assert reset for 5 ms: GPIO 12 HIGH -> Q1 ON -> UWB_RSTN LOW. */
    err = gpio_set_level(DW3000_PIN_RST, DW3000_RST_ASSERT_LEVEL);
    if (err != ESP_OK) {
        return err;
    }
    esp_rom_delay_us(DW3000_RST_LOW_US);

    /* 2. Release: GPIO 12 LOW -> Q1 OFF -> BU03 pull-up takes UWB_RSTN HIGH. Wait 5 ms for
     *    INIT_RC -> IDLE_RC before the first SPI access. */
    err = gpio_set_level(DW3000_PIN_RST, DW3000_RST_RELEASE_LEVEL);
    if (err != ESP_OK) {
        return err;
    }
    esp_rom_delay_us(DW3000_RST_RECOVERY_US);
    return ESP_OK;
}

void reset_DWIC(void)
{
    latch_error(dw3000_port_hard_reset());
}

/* ------------------------------------------------------------------------------------------ */
/* Bus diagnosis                                                                              */
/* ------------------------------------------------------------------------------------------ */

static int read_driven_pad(gpio_num_t pin)
{
    /* GPIO_MODE_INPUT_OUTPUT is still push-pull; it only adds the input buffer for the read.
     * The pin goes back to GPIO_MODE_OUTPUT right after. */
    if (gpio_set_direction(pin, GPIO_MODE_INPUT_OUTPUT) != ESP_OK) {
        return -1;
    }
    esp_rom_delay_us(5);
    const int lvl = gpio_get_level(pin);
    gpio_config_t c = {};
    c.pin_bit_mask = 1ULL << pin;
    c.mode         = GPIO_MODE_OUTPUT;
    c.pull_up_en   = GPIO_PULLUP_DISABLE;
    c.pull_down_en = GPIO_PULLDOWN_DISABLE;
    c.intr_type    = GPIO_INTR_DISABLE;
    if (gpio_config(&c) != ESP_OK) {
        return -1;
    }
    return lvl;
}

static uint32_t read_dev_id_raw(void)
{
    /* DEV_ID fast-access read: header 0x00 (read, reg file 0, offset 0), 4 data bytes, LE. */
    uint8_t hdr = 0x00;
    uint8_t b[4] = {0, 0, 0, 0};
    (void)readfromspi(1, &hdr, 4, b);
    return (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
}

esp_err_t dw3000_port_bus_diag(dw3000_bus_diag_t *out)
{
    if (out == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t err = gpio_set_level(DW3000_PIN_RST, DW3000_RST_RELEASE_LEVEL);
    if (err != ESP_OK) {
        return err;
    }
    out->rst_level = read_driven_pad(DW3000_PIN_RST);
    err = gpio_set_level(DW3000_PIN_RST, DW3000_RST_RELEASE_LEVEL);
    if (err != ESP_OK) {
        return err;
    }
    out->cs_level = read_driven_pad(DW3000_PIN_CS);
    err = gpio_set_level(DW3000_PIN_CS, 1);
    if (err != ESP_OK) {
        return err;
    }
    out->irq_level = gpio_get_level(DW3000_PIN_IRQ);

    err = gpio_set_pull_mode(DW3000_PIN_MISO, GPIO_PULLUP_ONLY);
    if (err != ESP_OK) {
        return err;
    }
    esp_rom_delay_us(50);
    out->id_miso_pullup = read_dev_id_raw();

    err = gpio_set_pull_mode(DW3000_PIN_MISO, GPIO_PULLDOWN_ONLY);
    if (err != ESP_OK) {
        return err;
    }
    esp_rom_delay_us(50);
    out->id_miso_pulldown = read_dev_id_raw();

    err = gpio_set_pull_mode(DW3000_PIN_MISO, GPIO_FLOATING);
    if (err != ESP_OK) {
        return err;
    }
    return dw3000_port_take_spi_error();
}
