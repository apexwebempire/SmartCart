#include "spi_bus_manager.h"

#include "driver/spi_common.h"
#include "esp_log.h"
#include "pin_config.h"

static const char *TAG = "SPI_BUS";
static bool bus_ready;

bool spi_bus_manager_is_ready(void)
{
    return bus_ready;
}

esp_err_t spi_bus_manager_init(void)
{
    if (bus_ready) return ESP_OK;

    const spi_bus_config_t config = {
        .mosi_io_num = PIN_SPI_MOSI,
        .miso_io_num = PIN_SPI_MISO,
        .sclk_io_num = PIN_SPI_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 4096
    };

    esp_err_t err = spi_bus_initialize(SPI2_HOST, &config, SPI_DMA_CH_AUTO);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SPI2 initialization failed: %s", esp_err_to_name(err));
        return err;
    }

    bus_ready = true;
    ESP_LOGI(TAG, "Shared SPI2 ready (MOSI=%d MISO=%d SCK=%d)",
             PIN_SPI_MOSI, PIN_SPI_MISO, PIN_SPI_SCK);
    return ESP_OK;
}
