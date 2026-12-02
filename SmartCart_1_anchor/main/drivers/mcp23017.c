#include <stdint.h>
#include "esp_check.h"
#include "esp_log.h"
#include "driver/i2c_master.h"
#include "board_config.h"
#include "mcp23017.h"

static const char *TAG = "mcp23017";
static i2c_master_dev_handle_t device;
static uint8_t port_a_latch = 0x01;

enum {
    REG_IODIRA = 0x00,
    REG_IODIRB = 0x01,
    REG_OLATA  = 0x14,
    REG_OLATB  = 0x15,
};

#define PORTA_SAFE_LATCH 0x01 /* Keep the unused active-low GPA0 output high. */
#define PORTB_SAFE_LATCH 0x00
#define PORTA_IODIR ((uint8_t)~(MCP23017_SAFE_OUTPUT_MASK & 0xFF))
#define PORTB_IODIR ((uint8_t)~((MCP23017_SAFE_OUTPUT_MASK >> 8) & 0xFF))

static esp_err_t write_reg(uint8_t reg, uint8_t value)
{
    const uint8_t tx[] = { reg, value };
    return i2c_master_transmit(device, tx, sizeof(tx), 100);
}

esp_err_t mcp23017_write_gpioa_bit(uint8_t bit, bool high)
{
    if (bit > 7) return ESP_ERR_INVALID_ARG;
    const uint8_t mask = (uint8_t)(1U << bit);
    const uint8_t next = high ? (uint8_t)(port_a_latch | mask)
                              : (uint8_t)(port_a_latch & (uint8_t)~mask);
    ESP_RETURN_ON_ERROR(write_reg(REG_OLATA, next), TAG, "write GPIOA bit %u", bit);
    port_a_latch = next;
    return ESP_OK;
}

static esp_err_t read_reg(uint8_t reg, uint8_t *value)
{
    return i2c_master_transmit_receive(device, &reg, 1, value, 1, 100);
}

static esp_err_t verify_reg(uint8_t reg, uint8_t expected, const char *name)
{
    uint8_t actual = 0;
    ESP_RETURN_ON_ERROR(read_reg(reg, &actual), TAG, "read %s", name);
    if (actual != expected) {
        ESP_LOGE(TAG, "%s readback mismatch: expected 0x%02X, got 0x%02X", name, expected, actual);
        return ESP_ERR_INVALID_RESPONSE;
    }
    ESP_LOGI(TAG, "%s verified: 0x%02X", name, actual);
    return ESP_OK;
}

esp_err_t mcp23017_init(i2c_master_bus_handle_t bus)
{
    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MCP23017_ADDRESS,
        .scl_speed_hz = I2C_FREQUENCY_HZ,
    };
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(bus, &dev_cfg, &device), TAG, "add device");

    /* Set output latches before enabling outputs, preventing startup pulses. */
    port_a_latch = PORTA_SAFE_LATCH;
    ESP_RETURN_ON_ERROR(write_reg(REG_OLATA, port_a_latch), TAG, "set port A safe latch");
    ESP_RETURN_ON_ERROR(write_reg(REG_OLATB, PORTB_SAFE_LATCH), TAG, "set port B safe latch");
    ESP_RETURN_ON_ERROR(write_reg(REG_IODIRA, PORTA_IODIR), TAG, "configure port A direction");
    ESP_RETURN_ON_ERROR(write_reg(REG_IODIRB, PORTB_IODIR), TAG, "configure port B direction");

    ESP_RETURN_ON_ERROR(verify_reg(REG_IODIRA, PORTA_IODIR, "IODIRA"), TAG, "verify port A direction");
    ESP_RETURN_ON_ERROR(verify_reg(REG_IODIRB, PORTB_IODIR, "IODIRB"), TAG, "verify port B direction");
    ESP_RETURN_ON_ERROR(verify_reg(REG_OLATA, PORTA_SAFE_LATCH, "OLATA"), TAG, "verify port A latch");
    ESP_RETURN_ON_ERROR(verify_reg(REG_OLATB, PORTB_SAFE_LATCH, "OLATB"), TAG, "verify port B latch");

    ESP_LOGI(TAG, "initialized at 0x%02X", MCP23017_ADDRESS);
    return ESP_OK;
}
