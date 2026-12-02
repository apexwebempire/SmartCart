
#ifndef MCP23017_H
#define MCP23017_H

#include <stdint.h>
#include "esp_err.h"

#define MCP23017_DEFAULT_ADDRESS  0x20

esp_err_t mcp23017_init(uint8_t address);

esp_err_t mcp23017_write_gpioa(uint8_t value);
esp_err_t mcp23017_write_gpiob(uint8_t value);

esp_err_t mcp23017_read_gpioa(uint8_t *value);
esp_err_t mcp23017_read_gpiob(uint8_t *value);

esp_err_t mcp23017_set_pin(uint8_t pin, uint8_t level);
esp_err_t mcp23017_configure_pin(uint8_t pin, uint8_t input);

#endif
