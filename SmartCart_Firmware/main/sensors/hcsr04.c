#include "hcsr04.h"
#include <stdbool.h>
#include <stdint.h>
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "mcp23017.h"
#include "pin_config.h"
#define ECHO_TIMEOUT_US 30000LL
#define SENSOR_INTERVAL_US 60000LL
#define SOUND_SPEED_CM_PER_US 0.0343f
static const gpio_num_t echo_pins[] = { PIN_US1_ECHO, PIN_US2_ECHO, PIN_US3_ECHO };
static const uint8_t trigger_pins[] = { MCP_PIN_US1_TRIG, MCP_PIN_US2_TRIG, MCP_PIN_US3_TRIG };
static SemaphoreHandle_t read_mutex;
static int64_t last_trigger_us;
static bool initialized;
static portMUX_TYPE cache_mux = portMUX_INITIALIZER_UNLOCKED;
static float cached_distance_cm[HCSR04_SENSOR_COUNT];
static esp_err_t cached_result[HCSR04_SENSOR_COUNT];
esp_err_t hcsr04_init(void)
{
    if (initialized) return ESP_OK;
    read_mutex = xSemaphoreCreateMutex();
    if (read_mutex == NULL) return ESP_ERR_NO_MEM;
    const gpio_config_t cfg = {
        .pin_bit_mask = (1ULL << PIN_US1_ECHO) | (1ULL << PIN_US2_ECHO) | (1ULL << PIN_US3_ECHO),
        .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE, .intr_type = GPIO_INTR_DISABLE
    };
    esp_err_t err = gpio_config(&cfg);
    if (err != ESP_OK) goto fail;
    for (int i = 0; i < HCSR04_SENSOR_COUNT; ++i) {
        cached_result[i] = ESP_ERR_INVALID_STATE;
        err = mcp23017_set_pin(trigger_pins[i], 0);
        if (err != ESP_OK) goto fail;
        err = mcp23017_configure_pin(trigger_pins[i], 0);
        if (err != ESP_OK) goto fail;
    }
    initialized = true;
    return ESP_OK;
fail:
    vSemaphoreDelete(read_mutex);
    read_mutex = NULL;
    return err;
}
static esp_err_t wait_level(gpio_num_t pin, int level, int64_t deadline)
{
    while (gpio_get_level(pin) != level) {
        if (esp_timer_get_time() >= deadline) return ESP_ERR_TIMEOUT;
        esp_rom_delay_us(10);
    }
    return ESP_OK;
}
esp_err_t hcsr04_read_cm(hcsr04_sensor_t sensor, float *distance_cm)
{
    if (sensor < HCSR04_FRONT || sensor >= HCSR04_SENSOR_COUNT || distance_cm == NULL || !initialized)
        return ESP_ERR_INVALID_ARG;
    if (xSemaphoreTake(read_mutex, portMAX_DELAY) != pdTRUE) return ESP_FAIL;
    esp_err_t err = wait_level(echo_pins[sensor], 0, esp_timer_get_time() + ECHO_TIMEOUT_US);
    if (err != ESP_OK) goto done;
    int64_t remaining = SENSOR_INTERVAL_US - (esp_timer_get_time() - last_trigger_us);
    if (last_trigger_us != 0 && remaining > 0) {
        vTaskDelay(pdMS_TO_TICKS((uint32_t)(remaining / 1000)));
        if (remaining % 1000) esp_rom_delay_us((uint32_t)(remaining % 1000));
    }
    err = mcp23017_set_pin(trigger_pins[sensor], 1);
    if (err != ESP_OK) goto done;
    esp_rom_delay_us(10);
    err = mcp23017_set_pin(trigger_pins[sensor], 0);
    if (err != ESP_OK) goto done;
    last_trigger_us = esp_timer_get_time();
    err = wait_level(echo_pins[sensor], 1, last_trigger_us + ECHO_TIMEOUT_US);
    if (err != ESP_OK) goto done;
    int64_t pulse_start = esp_timer_get_time();
    err = wait_level(echo_pins[sensor], 0, pulse_start + ECHO_TIMEOUT_US);
    if (err != ESP_OK) goto done;
    *distance_cm = (float)(esp_timer_get_time() - pulse_start) * SOUND_SPEED_CM_PER_US * 0.5f;
done:
    portENTER_CRITICAL(&cache_mux);
    cached_result[sensor] = err;
    if (err == ESP_OK) cached_distance_cm[sensor] = *distance_cm;
    portEXIT_CRITICAL(&cache_mux);
    xSemaphoreGive(read_mutex);
    return err;
}

esp_err_t hcsr04_get_cached_cm(hcsr04_sensor_t sensor, float *distance_cm)
{
    if (sensor < HCSR04_FRONT || sensor >= HCSR04_SENSOR_COUNT ||
        distance_cm == NULL || !initialized) {
        return ESP_ERR_INVALID_ARG;
    }

    portENTER_CRITICAL(&cache_mux);
    esp_err_t result = cached_result[sensor];
    if (result == ESP_OK) *distance_cm = cached_distance_cm[sensor];
    portEXIT_CRITICAL(&cache_mux);
    return result;
}
