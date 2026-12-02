#ifndef SPI_BUS_MANAGER_H
#define SPI_BUS_MANAGER_H

#include <stdbool.h>
#include "esp_err.h"

/* Initializes shared SPI2 for MicroSD and future BU03 devices. */
esp_err_t spi_bus_manager_init(void);
bool spi_bus_manager_is_ready(void);

#endif
