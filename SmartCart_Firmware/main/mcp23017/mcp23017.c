
#include "mcp23017.h"
#include "pin_config.h"

#include "driver/i2c_master.h"
#include "esp_log.h"

#define I2C_PORT          I2C_NUM_0
#define I2C_FREQUENCY     100000

#define MCP_IODIRA        0x00
#define MCP_IODIRB        0x01
#define MCP_GPIOA         0x12
#define MCP_GPIOB         0x13
#define MCP_OLATA         0x14
#define MCP_OLATB         0x15

static const char *TAG = "MCP23017";

static i2c_master_bus_handle_t bus_handle;
static i2c_master_dev_handle_t device_handle;

static void release_i2c_handles(void)
{
    if (device_handle != NULL) {
        esp_err_t err = i2c_master_bus_rm_device(device_handle);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "I2C device cleanup failed: %s",
                     esp_err_to_name(err));
        }
        device_handle = NULL;
    }

    if (bus_handle != NULL) {
        esp_err_t err = i2c_del_master_bus(bus_handle);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "I2C bus cleanup failed: %s",
                     esp_err_to_name(err));
        }
        bus_handle = NULL;
    }
}

static esp_err_t write_register(uint8_t reg, uint8_t value)
{
    uint8_t data[2] = {reg, value};

    return i2c_master_transmit(
        device_handle, data, sizeof(data), 1000
    );
}

static esp_err_t read_register(uint8_t reg, uint8_t *value)
{
    return i2c_master_transmit_receive(
        device_handle, &reg, 1, value, 1, 1000
    );
}

esp_err_t mcp23017_init(uint8_t address)
{
    if (device_handle != NULL) return ESP_OK;

    i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_PORT,
        .sda_io_num = PIN_I2C_SDA,
        .scl_io_num = PIN_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = false
    };

    esp_err_t err = i2c_new_master_bus(
        &bus_config, &bus_handle
    );

    if (err != ESP_OK) {
        return err;
    }

    i2c_device_config_t device_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = address,
        .scl_speed_hz = I2C_FREQUENCY
    };

    err = i2c_master_bus_add_device(
        bus_handle, &device_config, &device_handle
    );

    if (err != ESP_OK) {
        goto fail;
    }

    /* Configure all pins as inputs initially. */
    err = write_register(MCP_IODIRA, 0xFF);
    if (err != ESP_OK) goto fail;

    err = write_register(MCP_IODIRB, 0xFF);
    if (err != ESP_OK) goto fail;

    ESP_LOGI(TAG, "MCP23017 initialized at address 0x%02X",
             address);

    return ESP_OK;

fail:
    release_i2c_handles();
    return err;
}

esp_err_t mcp23017_write_gpioa(uint8_t value)
{
    return write_register(MCP_OLATA, value);
}

esp_err_t mcp23017_write_gpiob(uint8_t value)
{
    return write_register(MCP_OLATB, value);
}

esp_err_t mcp23017_read_gpioa(uint8_t *value)
{
    return read_register(MCP_GPIOA, value);
}

esp_err_t mcp23017_read_gpiob(uint8_t *value)
{
    return read_register(MCP_GPIOB, value);
}

esp_err_t mcp23017_set_pin(uint8_t pin, uint8_t level)
{
    if (pin > 15) return ESP_ERR_INVALID_ARG;

    uint8_t reg = (pin < 8) ? MCP_OLATA : MCP_OLATB;
    uint8_t current;

    esp_err_t err = read_register(reg, &current);
    if (err != ESP_OK) return err;

    uint8_t bit = pin % 8;

    if (level)
        current |= (1U << bit);
    else
        current &= ~(1U << bit);

    return write_register(reg, current);
}

esp_err_t mcp23017_configure_pin(uint8_t pin, uint8_t input)
{
    if (pin > 15) return ESP_ERR_INVALID_ARG;

    uint8_t reg = (pin < 8) ? MCP_IODIRA : MCP_IODIRB;
    uint8_t current;

    esp_err_t err = read_register(reg, &current);
    if (err != ESP_OK) return err;

    uint8_t bit = pin % 8;

    if (input)
        current |= (1U << bit);
    else
        current &= ~(1U << bit);

    return write_register(reg, current);
}
