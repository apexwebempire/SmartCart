#ifndef SMARTCART_SPI_BUS_MANAGER_H
#define SMARTCART_SPI_BUS_MANAGER_H

#include <stdbool.h>
#include "esp_err.h"
#ifdef __cplusplus
extern "C" {
#endif

esp_err_t spi_bus_manager_init(void);
bool spi_bus_manager_is_ready(void);
#ifdef __cplusplus
}
#endif

#endif

