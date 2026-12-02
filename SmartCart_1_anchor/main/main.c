#include <stddef.h>
#include <string.h>
#include "esp_err.h"
#include "esp_log.h"
#include "esp_check.h"
#include "nvs_flash.h"
#include "esp_console.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "board_config.h"
#include "mcp23017.h"
#include "ultrasonic.h"
#include "motor_driver.h"
#include "gm65.h"
#include "sd_logger.h"
#include "wifi_dashboard.h"
#include "product_catalog.h"
#include "uwb_fira/smartcart_uwb_service.h"
#include "gatt_uwb_oob.h"
#include "follow/follow_controller.h"

#define MOTOR_TEST_DUTY_PERCENT 65
#define MOTOR_TEST_STEP_MS 400
#define MOTOR_TEST_PAUSE_MS 400
#define SENSOR_OBSTACLE_THRESHOLD_CM 25

static const char *TAG = "smartcart";
static i2c_master_bus_handle_t i2c_bus;
static bool mcp_initialized;
static bool ultrasonic_initialized;
static bool gm65_reader_started;
static bool sd_logger_ready;
static bool smartcart_ble_ready;

static esp_err_t test_one_motor(motor_id_t motor, const char *name)
{
    ESP_LOGW(TAG, "bench test: motor %s forward at %u%%", name, MOTOR_TEST_DUTY_PERCENT);
    ESP_RETURN_ON_ERROR(motor_driver_set(motor, MOTOR_FORWARD, MOTOR_TEST_DUTY_PERCENT), TAG, "start forward pulse");
    vTaskDelay(pdMS_TO_TICKS(MOTOR_TEST_STEP_MS));
    ESP_RETURN_ON_ERROR(motor_driver_stop(), TAG, "stop after forward pulse");
    vTaskDelay(pdMS_TO_TICKS(MOTOR_TEST_PAUSE_MS));

    ESP_LOGW(TAG, "bench test: motor %s reverse at %u%%", name, MOTOR_TEST_DUTY_PERCENT);
    ESP_RETURN_ON_ERROR(motor_driver_set(motor, MOTOR_REVERSE, MOTOR_TEST_DUTY_PERCENT), TAG, "start reverse pulse");
    vTaskDelay(pdMS_TO_TICKS(MOTOR_TEST_STEP_MS));
    ESP_RETURN_ON_ERROR(motor_driver_stop(), TAG, "stop after reverse pulse");
    vTaskDelay(pdMS_TO_TICKS(MOTOR_TEST_PAUSE_MS));
    return ESP_OK;
}

static int motor_test_command(int argc, char **argv)
{
    if (follow_controller_active()) {
        printf("Following is active: run 'follow stop' first.\n");
        return 1;
    }
    if (argc != 2 || strcmp(argv[1], "confirm") != 0) {
        printf("This test spins one motor at a time. Raise the drive wheels, clear the area, then run: motor-test confirm\n");
        return 1;
    }

    ESP_LOGW(TAG, "starting brief motor bench test; motors must be unloaded with wheels raised");
    esp_err_t err = test_one_motor(MOTOR_A, "A");
    if (err == ESP_OK) err = test_one_motor(MOTOR_B, "B");
    const esp_err_t stop_err = motor_driver_stop();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "motor bench test stopped on error: %s", esp_err_to_name(err));
        return 1;
    }
    if (stop_err != ESP_OK) {
        ESP_LOGE(TAG, "final motor stop failed: %s", esp_err_to_name(stop_err));
        return 1;
    }
    ESP_LOGI(TAG, "motor bench test complete; both bridges are stopped");
    return 0;
}

static int uwb_status_command(int argc, char **argv)
{
    (void)argc; (void)argv;
    const bool ready = smartcart_uwb_service_radio_ready();
    const bool ranging = smartcart_uwb_service_ranging();
    uint32_t cm = 0;
    const bool have_distance = smartcart_uwb_service_distance(&cm);
    printf("BU03 radio: %s (DEV_ID=0x%08lX)\n", ready ? "ready" : "not ready",
           (unsigned long)smartcart_uwb_service_device_id());
    printf("FiRa responder: %s\n", ranging ? "listening/ranging" : "waiting for phone BLE setup");
    if (have_distance) printf("Last real DS-TWR distance: %lu cm\n", (unsigned long)cm);
    else printf("Last real DS-TWR distance: none\n");
    uwb_oob_phone_pose_t pose;
    uint32_t pose_age_ms = 0;
    if (smartcart_uwb_service_ble_ready() && gatt_uwb_oob_get_phone_pose(&pose, &pose_age_ms)) {
        printf("Phone pose (%lu ms old): phone distance ", (unsigned long)pose_age_ms);
        if (pose.distance_cm == UWB_OOB_DISTANCE_INVALID) printf("none"); else printf("%u cm", (unsigned)pose.distance_cm);
        printf(", azimuth ");
        if (pose.azimuth_ddeg == UWB_OOB_ANGLE_INVALID) printf("none"); else printf("%.1f deg", pose.azimuth_ddeg / 10.0);
        printf(", elevation ");
        if (pose.elevation_ddeg == UWB_OOB_ANGLE_INVALID) printf("none"); else printf("%.1f deg", pose.elevation_ddeg / 10.0);
        printf(", phone heading ");
        if (pose.heading_ddeg == UWB_OOB_HEADING_INVALID) printf("none"); else printf("%.1f deg", pose.heading_ddeg / 10.0);
        printf(" (accuracy %u, %s)\n", (unsigned)pose.heading_accuracy,
               (pose.flags & UWB_OOB_POSE_FLAG_HEADING_OK) ? "phone upright" : "phone flat, heading unreliable");
    } else {
        printf("Phone pose: none received on this BLE connection\n");
    }
    printf("Motors remain stopped; UWB values are never fabricated.\n");
    return ready ? 0 : 1;
}

static int cart_command(int argc, char **argv)
{
    (void)argc; (void)argv;
    product_catalog_print_cart();
    return 0;
}

static int checkout_command(int argc, char **argv)
{
    if (argc != 1) { printf("Usage: checkout\n"); return 1; }
    product_catalog_print_checkout_review();
    return product_catalog_is_ready() ? 0 : 1;
}
static int cart_remove_command(int argc, char **argv)
{
    if (argc != 2) { printf("Usage: cart-remove <barcode>\n"); return 1; }
    esp_err_t err = product_catalog_remove(argv[1]);
    if (err == ESP_OK) { printf("Removed one unit.\n"); product_catalog_print_cart(); return 0; }
    printf("Could not remove item: %s\n", esp_err_to_name(err));
    return 1;
}

static int cart_clear_command(int argc, char **argv)
{
    if (argc != 2 || strcmp(argv[1], "confirm") != 0) { printf("Use cart-clear confirm to clear the current cart.\n"); return 1; }
    product_catalog_clear();
    printf("Cart cleared.\n");
    return 0;
}
static int status_command(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    printf("MCP23017: %s\n", mcp_initialized ? "ready" : "not ready");
    printf("Ultrasonic sensors: %s; readings <= %u cm are warnings only\n",
           ultrasonic_initialized ? "scanning" : "not ready", SENSOR_OBSTACLE_THRESHOLD_CM);
    printf("Motor outputs: stopped at boot; only the raised-wheel command is enabled (motor-test confirm)\n");
    printf("GM65 barcode reader: %s\n", gm65_reader_started ? "UART reader running" : "unavailable/not initialized");
    printf("MicroSD logger: %s\n", sd_logger_ready ? "mounted at /sdcard/smartcrt.csv" : "unavailable; sensors continue without storage");
    printf("Product catalogue: %s\n", product_catalog_is_ready() ? "loaded from /sdcard/products.csv" : "unavailable; unknown barcodes ignored");
    printf("BU03 DW3000 radio: %s (DEV_ID=0x%08lX)\n",
           smartcart_uwb_service_radio_ready() ? "ready" : "not ready",
           (unsigned long)smartcart_uwb_service_device_id());
    printf("FiRa responder: %s\n", smartcart_uwb_service_ranging() ? "listening/ranging" : "waiting for phone BLE setup");
    uint32_t uwb_cm = 0;
    if (smartcart_uwb_service_distance(&uwb_cm)) printf("Last real UWB distance: %lu cm\n", (unsigned long)uwb_cm);
    else printf("Last real UWB distance: none\n");
    printf("BLE UWB setup service: %s\n", smartcart_ble_ready ? "advertising as SmartCart-UWB" : "unavailable");
    return 0;
}
static void start_console(void)
{
    const esp_console_cmd_t motor_cmd = {
        .command = "motor-test",
        .help = "Run a brief, confirmed bench test of each motor with wheels raised",
        .hint = "confirm",
        .func = motor_test_command,
    };
    ESP_ERROR_CHECK(esp_console_cmd_register(&motor_cmd));

    const esp_console_cmd_t cart_cmd = { .command = "cart", .help = "Show scanned products and running total", .func = cart_command };
    ESP_ERROR_CHECK(esp_console_cmd_register(&cart_cmd));
    const esp_console_cmd_t checkout_cmd = {
        .command = "checkout",
        .help = "Print a non-destructive checkout review; no payment or cart clearing",
        .func = checkout_command,
    };
    ESP_ERROR_CHECK(esp_console_cmd_register(&checkout_cmd));
    const esp_console_cmd_t remove_cmd = { .command = "cart-remove", .help = "Remove one unit by barcode", .hint = "<barcode>", .func = cart_remove_command };
    ESP_ERROR_CHECK(esp_console_cmd_register(&remove_cmd));
    const esp_console_cmd_t clear_cmd = { .command = "cart-clear", .help = "Clear the cart after confirmation", .hint = "confirm", .func = cart_clear_command };
    ESP_ERROR_CHECK(esp_console_cmd_register(&clear_cmd));
    const esp_console_cmd_t uwb_status_cmd = { .command = "uwb-status", .help = "Show BU03/FiRa responder state and last real range", .func = uwb_status_command };
    ESP_ERROR_CHECK(esp_console_cmd_register(&uwb_status_cmd));
    const esp_console_cmd_t status_cmd = {
        .command = "status",
        .help = "Show initialized and intentionally disabled subsystems",
        .func = status_command,
    };
    ESP_ERROR_CHECK(esp_console_cmd_register(&status_cmd));
    ESP_ERROR_CHECK(follow_controller_register_console());

    esp_console_repl_t *repl = NULL;
    esp_console_repl_config_t repl_cfg = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    repl_cfg.prompt = "smartcart> ";
    esp_console_dev_uart_config_t uart_cfg = ESP_CONSOLE_DEV_UART_CONFIG_DEFAULT();
    // ESP-IDF's UART REPL initializes the console and adds its built-in help command.
    ESP_ERROR_CHECK(esp_console_new_repl_uart(&uart_cfg, &repl_cfg, &repl));
    ESP_LOGI(TAG, "console commands registered: help, status, cart, checkout, cart-remove, cart-clear, uwb-status, motor-test, follow");
    ESP_ERROR_CHECK(esp_console_start_repl(repl));
}
void app_main(void)
{
    ESP_ERROR_CHECK(motor_driver_init_safe());

    /* NVS is required by the BT controller and Wi-Fi. */
    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES || nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS needs erase (%s); erasing", esp_err_to_name(nvs_err));
        nvs_err = nvs_flash_erase();
        if (nvs_err == ESP_OK) nvs_err = nvs_flash_init();
    }
    const bool nvs_ready = (nvs_err == ESP_OK);
    if (!nvs_ready) ESP_LOGW(TAG, "NVS unavailable: %s; BLE and Wi-Fi remain off", esp_err_to_name(nvs_err));

    /* SD first: it initialises the shared SPI2 bus before the UWB task uses it (the bus
     * manager is not thread-safe, so the two must not initialise it at the same time). */
    esp_err_t err = ESP_OK;
    for (int attempt = 1; attempt <= 3; ++attempt) {
        err = sd_logger_init();
        if (err == ESP_OK) {
            sd_logger_ready = true;
            break;
        }
        ESP_LOGW(TAG, "MicroSD mount attempt %d/3 failed: %s", attempt, esp_err_to_name(err));
        if (attempt < 3) vTaskDelay(pdMS_TO_TICKS(1000));
    }
    if (!sd_logger_ready) {
        ESP_LOGW(TAG, "MicroSD logger unavailable after 3 attempts; continuing without storage");
    }

    /* UWB + BLE start before the I2C peripherals, so an MCP23017/I2C fault cannot disable ranging. */
    err = smartcart_uwb_service_start(nvs_ready);
    smartcart_ble_ready = (err == ESP_OK) && smartcart_uwb_service_ble_ready();
    if (err != ESP_OK) ESP_LOGW(TAG, "FiRa UWB service unavailable: %s", esp_err_to_name(err));

    const i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_PORT, .sda_io_num = I2C_SDA_PIN, .scl_io_num = I2C_SCL_PIN,
        .clk_source = I2C_CLK_SRC_DEFAULT, .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = false,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &i2c_bus));

    err = mcp23017_init(i2c_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "MCP23017 bring-up failed: %s; motors remain disabled", esp_err_to_name(err));
        return;
    }
    mcp_initialized = true;
    err = ultrasonic_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ultrasonic setup failed: %s; motors remain disabled", esp_err_to_name(err));
        return;
    }
    ultrasonic_initialized = true;
    err = follow_controller_init();   /* starts OFF; never drives the motors until "follow start confirm" */
    if (err != ESP_OK) ESP_LOGW(TAG, "follow controller unavailable: %s", esp_err_to_name(err));
    err = product_catalog_init();
    if (err != ESP_OK) ESP_LOGW(TAG, "product catalogue unavailable: %s; unknown scans will be ignored", esp_err_to_name(err));
    err = gm65_init();
    if (err == ESP_OK) {
        err = gm65_start_reader();
        if (err == ESP_OK) {
            gm65_reader_started = true;
        } else {
            ESP_LOGW(TAG, "GM65 reader task unavailable: %s", esp_err_to_name(err));
        }
    } else {
        ESP_LOGW(TAG, "GM65 UART unavailable: %s; continuing without scanner", esp_err_to_name(err));
    }
    wifi_dashboard_set_subsystems(mcp_initialized, sd_logger_ready, gm65_reader_started);
    if (nvs_ready) {
        err = wifi_dashboard_start();
    } else {
        err = nvs_err;
    }
    if (err != ESP_OK) ESP_LOGW(TAG, "Wi-Fi dashboard unavailable: %s", esp_err_to_name(err));
    ESP_LOGI(TAG, "ultrasonic inputs ready; scan is sequential; motor outputs remain stopped except explicit raised-wheel bench test");
    start_console();

    while (true) {
        for (int sensor = 0; sensor < ULTRASONIC_SENSOR_COUNT; ++sensor) {
            uint32_t distance_cm = 0;
            ultrasonic_failure_t sensor_failure = ULTRASONIC_FAILURE_NONE;
            err = ultrasonic_measure_cm((ultrasonic_id_t)sensor, &distance_cm, &sensor_failure);
            follow_controller_feed_ultrasonic((ultrasonic_id_t)sensor, err, sensor_failure, distance_cm);
            wifi_dashboard_set_sensor((wifi_dashboard_sensor_t)sensor, err == ESP_OK, distance_cm);
            (void)sd_logger_log_sensor(ultrasonic_name((ultrasonic_id_t)sensor), err,
                                       distance_cm);
            vTaskDelay(pdMS_TO_TICKS(60));
        }
    }
}










