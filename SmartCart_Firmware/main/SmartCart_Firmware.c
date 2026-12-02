
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_heap_caps.h"

#include "cart_manager.h"
#include "pin_config.h"
#include "wifi_manager.h"
#include "sd_card.h"
#include "barcode_handler.h"
#include "mcp23017.h"
#include "hcsr04.h"
#include "uwb_manager.h"
#include "spi_bus_manager.h"

static const char *TAG = "SMARTCART";
static bool ultrasonic_ready = false;

/* =========================================================
   MOTOR OUTPUT INITIALIZATION
   Motors remain disabled during startup.
   ========================================================= */

static void configure_motor_outputs(void)
{
    const gpio_config_t motor_config = {
        .pin_bit_mask =
            (1ULL << PIN_MOTOR_ENA) |
            (1ULL << PIN_MOTOR_ENB) |
            (1ULL << PIN_MOTOR_IN1) |
            (1ULL << PIN_MOTOR_IN2) |
            (1ULL << PIN_MOTOR_IN3) |
            (1ULL << PIN_MOTOR_IN4),

        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    ESP_ERROR_CHECK(gpio_config(&motor_config));

    ESP_ERROR_CHECK(gpio_set_level(PIN_MOTOR_ENA, 0));
    ESP_ERROR_CHECK(gpio_set_level(PIN_MOTOR_ENB, 0));

    ESP_ERROR_CHECK(gpio_set_level(PIN_MOTOR_IN1, 0));
    ESP_ERROR_CHECK(gpio_set_level(PIN_MOTOR_IN2, 0));
    ESP_ERROR_CHECK(gpio_set_level(PIN_MOTOR_IN3, 0));
    ESP_ERROR_CHECK(gpio_set_level(PIN_MOTOR_IN4, 0));

    ESP_LOGI(TAG, "Motor outputs configured safely.");
}


/* =========================================================
   SYSTEM MONITORING TASK
   ========================================================= */

static void system_monitor_task(void *pvParameters)
{
    uint32_t counter = 0;

    while (1)
    {
        ESP_LOGI(
            TAG,
            "SmartCart running | Uptime: %lu seconds",
            (unsigned long)(counter * 2)
        );

        ESP_LOGI(
            TAG,
            "Free heap: %lu bytes",
            (unsigned long)esp_get_free_heap_size()
        );

        ESP_LOGI(
            TAG,
            "MicroSD status: %s",
            sd_card_is_mounted() ? "MOUNTED" : "NOT MOUNTED"
        );

        if (ultrasonic_ready) {
            float front_cm, left_cm, right_cm;
            esp_err_t front_err = hcsr04_read_cm(HCSR04_FRONT, &front_cm);
            esp_err_t left_err = hcsr04_read_cm(HCSR04_LEFT, &left_cm);
            esp_err_t right_err = hcsr04_read_cm(HCSR04_RIGHT, &right_cm);
            if (front_err == ESP_OK && left_err == ESP_OK && right_err == ESP_OK) {
                ESP_LOGI(TAG, "Ultrasonic distance cm | front: %.1f left: %.1f right: %.1f",
                         front_cm, left_cm, right_cm);
            } else {
                ESP_LOGW(TAG, "Ultrasonic read failed | front: %s left: %s right: %s",
                         esp_err_to_name(front_err), esp_err_to_name(left_err),
                         esp_err_to_name(right_err));
            }
        }
        counter++;

        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}


/* =========================================================
   MAIN APPLICATION
   ========================================================= */

void app_main(void)
{
    /* Put every shared-SPI chip select in its inactive state before bus setup. */
    const gpio_config_t spi_cs_config = {
        .pin_bit_mask =
            (1ULL << PIN_SD_CS) |
            (1ULL << PIN_UWB1_CS) |
            (1ULL << PIN_UWB2_CS),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    ESP_ERROR_CHECK(gpio_config(&spi_cs_config));
    ESP_ERROR_CHECK(gpio_set_level(PIN_SD_CS, 1));
    ESP_ERROR_CHECK(gpio_set_level(PIN_UWB1_CS, 1));
    ESP_ERROR_CHECK(gpio_set_level(PIN_UWB2_CS, 1));
    ESP_LOGI(TAG, "================================");
    ESP_LOGI(TAG, " SMARTCART SYSTEM STARTING");
    ESP_LOGI(TAG, " ESP-IDF 5.5.6");
    ESP_LOGI(TAG, "================================");

    /* 1. Configure motor outputs safely. */

    configure_motor_outputs();


    /* 2. Initialize shared shopping cart. */

    ESP_LOGI(TAG, "Initializing shopping cart...");

    ESP_ERROR_CHECK(cart_manager_init());

    ESP_LOGI(TAG, "Shopping cart initialized.");

    /* Initialize MCP23017 before ultrasonic sensor trigger outputs. */
    esp_err_t mcp_err = mcp23017_init(MCP23017_DEFAULT_ADDRESS);
    if (mcp_err == ESP_OK) {
        esp_err_t sensor_err = hcsr04_init();
        if (sensor_err != ESP_OK) {
            ESP_LOGE(TAG, "Ultrasonic initialization failed: %s", esp_err_to_name(sensor_err));
        } else {
            ultrasonic_ready = true;
        }
    } else {
        ESP_LOGE(TAG, "MCP23017 initialization failed: %s", esp_err_to_name(mcp_err));
    }


    /* Initialize shared SPI2 explicitly before SD and UWB devices. */
    esp_err_t spi_err = spi_bus_manager_init();
    if (spi_err != ESP_OK) {
        ESP_LOGW(TAG, "Shared SPI2 initialization failed: %s",
                 esp_err_to_name(spi_err));
    }

    /* 3. Initialize MicroSD card. */

    ESP_LOGI(TAG, "Initializing MicroSD card...");

    esp_err_t sd_err = sd_card_init();

    if (sd_err == ESP_OK)
    {
        ESP_LOGI(TAG, "MicroSD mounted successfully.");
        ESP_LOGI(TAG, "Product catalogue path: /sdcard/products/products.csv");
    }
    else
    {
        ESP_LOGW(
            TAG,
            "MicroSD unavailable: %s",
            esp_err_to_name(sd_err)
        );

        ESP_LOGW(
            TAG,
            "Product catalogue functions will be unavailable."
        );
    }

    /* Start each detected UWB anchor independently; absent UWB hardware is non-fatal. */
    esp_err_t uwb_err = uwb_manager_init();
    if (uwb_err != ESP_OK) {
        ESP_LOGW(TAG, "UWB ranging unavailable: %s", esp_err_to_name(uwb_err));
    }


    /* 4. Initialize Wi-Fi and HTTP server. */

    ESP_LOGI(TAG, "Starting SmartCart Wi-Fi...");

    esp_err_t wifi_err = wifi_manager_init();

    if (wifi_err != ESP_OK)
    {
        ESP_LOGE(
            TAG,
            "Wi-Fi initialization failed: %s",
            esp_err_to_name(wifi_err)
        );

        ESP_LOGE(TAG, "Continuing without Wi-Fi.");
    }


    /* 5. Initialize GM65 barcode scanner. */

    ESP_LOGI(TAG, "Initializing GM65 barcode scanner...");

    barcode_handler_init();

    ESP_LOGI(TAG, "Barcode handler initialization requested.");


    /* 6. Start system monitoring task. */

    ESP_LOGI(TAG, "Starting FreeRTOS monitoring task...");

    BaseType_t task_result = xTaskCreate(
        system_monitor_task,
        "system_monitor",
        4096,
        NULL,
        3,
        NULL
    );

    if (task_result != pdPASS)
    {
        ESP_LOGE(TAG, "Failed to create system monitor task.");
        ESP_ERROR_CHECK(ESP_FAIL);
    }

    ESP_LOGI(TAG, "================================");
    ESP_LOGI(TAG, " SMARTCART INITIALIZATION COMPLETE");
    ESP_LOGI(TAG, "================================");
}
