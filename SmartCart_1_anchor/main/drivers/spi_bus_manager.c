#include <stdbool.h>
#include "driver/spi_master.h"
#include "esp_err.h"
#include "board_config.h"
#include "spi_bus_manager.h"

#define SMARTCART_SPI_MAX_TRANSFER 4096
static bool initialized;

esp_err_t spi_bus_manager_init(void)
{
    if (initialized) return ESP_OK;
    const spi_bus_config_t bus_cfg = {
        .mosi_io_num = SPI_MOSI_PIN,
        .miso_io_num = SPI_MISO_PIN,
        .sclk_io_num = SPI_SCK_PIN,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = SMARTCART_SPI_MAX_TRANSFER,
    };
    const esp_err_t err = spi_bus_initialize(SMARTCART_SPI_HOST, &bus_cfg, SPI_DMA_CH_AUTO);
    if (err == ESP_OK) initialized = true;
    return err;
}

bool spi_bus_manager_is_ready(void)
{
    return initialized;
}
