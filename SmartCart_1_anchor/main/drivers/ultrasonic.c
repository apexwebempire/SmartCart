#include <stdint.h>
#include "esp_err.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "board_config.h"
#include "mcp23017.h"
#include "ultrasonic.h"

#define ECHO_WAIT_TIMEOUT_US 30000
#define ECHO_PULSE_TIMEOUT_US 30000
#define ECHO_IDLE_TIMEOUT_US 2000
#define HC_SR04_MAX_DISTANCE_CM 400
#define SPEED_OF_SOUND_CM_PER_SEC 34300ULL

static const gpio_num_t echo_pins[ULTRASONIC_SENSOR_COUNT] = {
    US_FRONT_ECHO, US_LEFT_ECHO, US_RIGHT_ECHO,
};
static const uint8_t trigger_bits[ULTRASONIC_SENSOR_COUNT] = {
    US_FRONT_TRIG_BIT, US_LEFT_TRIG_BIT, US_RIGHT_TRIG_BIT,
};
static const char *const sensor_names[ULTRASONIC_SENSOR_COUNT] = {
    "front", "left", "right",
};

const char *ultrasonic_name(ultrasonic_id_t sensor)
{
    return (sensor >= 0 && sensor < ULTRASONIC_SENSOR_COUNT) ? sensor_names[sensor] : "invalid";
}

const char *ultrasonic_failure_name(ultrasonic_failure_t failure)
{
    switch (failure) {
    case ULTRASONIC_FAILURE_NONE: return "none";
    case ULTRASONIC_FAILURE_INVALID_ARGUMENT: return "invalid measurement arguments";
    case ULTRASONIC_FAILURE_ECHO_NOT_IDLE: return "echo was high before trigger";
    case ULTRASONIC_FAILURE_TRIGGER_IO: return "MCP23017 trigger write failed";
    case ULTRASONIC_FAILURE_NO_RISING_EDGE: return "echo did not rise after trigger";
    case ULTRASONIC_FAILURE_NO_FALLING_EDGE: return "echo stayed high past pulse timeout";
    case ULTRASONIC_FAILURE_OUT_OF_RANGE: return "echo pulse outside 1-400 cm range";
    default: return "unknown sensor failure";
    }
}

esp_err_t ultrasonic_init(void)
{
    for (int i = 0; i < ULTRASONIC_SENSOR_COUNT; ++i) {
        const gpio_config_t cfg = {
            .pin_bit_mask = 1ULL << echo_pins[i],
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        esp_err_t err = gpio_config(&cfg);
        if (err != ESP_OK) return err;
        err = mcp23017_write_gpioa_bit(trigger_bits[i], false);
        if (err != ESP_OK) return err;
    }
    return ESP_OK;
}

static esp_err_t wait_for_level(gpio_num_t pin, int level, uint32_t timeout_us)
{
    const int64_t started = esp_timer_get_time();
    while (gpio_get_level(pin) != level) {
        if ((uint64_t)(esp_timer_get_time() - started) >= timeout_us) return ESP_ERR_TIMEOUT;
    }
    return ESP_OK;
}

static esp_err_t measurement_fail(ultrasonic_failure_t *failure,
                                  ultrasonic_failure_t reason, esp_err_t err)
{
    if (failure != NULL) *failure = reason;
    return err;
}

esp_err_t ultrasonic_measure_cm(ultrasonic_id_t sensor, uint32_t *distance_cm,
                                ultrasonic_failure_t *failure)
{
    if (failure != NULL) *failure = ULTRASONIC_FAILURE_NONE;
    if (sensor < 0 || sensor >= ULTRASONIC_SENSOR_COUNT || distance_cm == NULL) {
        return measurement_fail(failure, ULTRASONIC_FAILURE_INVALID_ARGUMENT, ESP_ERR_INVALID_ARG);
    }
    const gpio_num_t echo = echo_pins[sensor];
    esp_err_t err = wait_for_level(echo, 0, ECHO_IDLE_TIMEOUT_US);
    if (err != ESP_OK) return measurement_fail(failure, ULTRASONIC_FAILURE_ECHO_NOT_IDLE, ESP_ERR_INVALID_RESPONSE);

    err = mcp23017_write_gpioa_bit(trigger_bits[sensor], true);
    if (err != ESP_OK) return measurement_fail(failure, ULTRASONIC_FAILURE_TRIGGER_IO, err);
    esp_rom_delay_us(10);
    err = mcp23017_write_gpioa_bit(trigger_bits[sensor], false);
    if (err != ESP_OK) return measurement_fail(failure, ULTRASONIC_FAILURE_TRIGGER_IO, err);

    err = wait_for_level(echo, 1, ECHO_WAIT_TIMEOUT_US);
    if (err != ESP_OK) return measurement_fail(failure, ULTRASONIC_FAILURE_NO_RISING_EDGE, err);
    const int64_t pulse_started = esp_timer_get_time();
    err = wait_for_level(echo, 0, ECHO_PULSE_TIMEOUT_US);
    if (err != ESP_OK) return measurement_fail(failure, ULTRASONIC_FAILURE_NO_FALLING_EDGE, err);
    const uint64_t pulse_us = (uint64_t)(esp_timer_get_time() - pulse_started);

    /* Round to nearest cm: distance = echo time * sound speed / 2. */
    const uint64_t cm = (pulse_us * SPEED_OF_SOUND_CM_PER_SEC + 1000000ULL) / 2000000ULL;
    if (cm == 0 || cm > HC_SR04_MAX_DISTANCE_CM) {
        return measurement_fail(failure, ULTRASONIC_FAILURE_OUT_OF_RANGE, ESP_ERR_INVALID_RESPONSE);
    }
    *distance_cm = (uint32_t)cm;
    return ESP_OK;
}