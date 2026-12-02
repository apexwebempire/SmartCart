#ifndef MCP23017_H
#define MCP23017_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "driver/i2c_master.h"

esp_err_t mcp23017_init(i2c_master_bus_handle_t bus);
esp_err_t mcp23017_write_gpioa_bit(uint8_t bit, bool high);

#endif
