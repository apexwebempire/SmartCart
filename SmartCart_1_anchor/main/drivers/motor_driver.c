#include <stddef.h>
#include "esp_check.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "board_config.h"
#include "motor_driver.h"

#define MOTOR_PWM_MODE       LEDC_HIGH_SPEED_MODE
#define MOTOR_PWM_TIMER      LEDC_TIMER_0
#define MOTOR_PWM_RESOLUTION LEDC_TIMER_10_BIT
#define MOTOR_PWM_FREQUENCY  5000
#define MOTOR_PWM_MAX_DUTY   1023

static const char *TAG = "motor_driver";
static const gpio_num_t control_pins[] = {
    MOTOR_ENA_PIN, MOTOR_IN1_PIN, MOTOR_IN2_PIN,
    MOTOR_ENB_PIN, MOTOR_IN3_PIN, MOTOR_IN4_PIN,
};
static bool initialized;
/* Last direction applied per motor, so a duty-only change does not drop PWM to zero first
 * (the follow controller updates the duty 10 times a second). */
static motor_direction_t last_direction[2] = { MOTOR_STOP, MOTOR_STOP };

static ledc_channel_t channel_for(motor_id_t motor)
{
    return motor == MOTOR_A ? LEDC_CHANNEL_0 : LEDC_CHANNEL_1;
}

static gpio_num_t in1_for(motor_id_t motor)
{
    return motor == MOTOR_A ? MOTOR_IN1_PIN : MOTOR_IN3_PIN;
}

static gpio_num_t in2_for(motor_id_t motor)
{
    return motor == MOTOR_A ? MOTOR_IN2_PIN : MOTOR_IN4_PIN;
}

static esp_err_t stop_one(motor_id_t motor)
{
    const ledc_channel_t channel = channel_for(motor);
    ESP_RETURN_ON_ERROR(ledc_set_duty(MOTOR_PWM_MODE, channel, 0), TAG, "set zero PWM");
    ESP_RETURN_ON_ERROR(ledc_update_duty(MOTOR_PWM_MODE, channel), TAG, "apply zero PWM");
    ESP_RETURN_ON_ERROR(gpio_set_level(in1_for(motor), 0), TAG, "clear direction input 1");
    ESP_RETURN_ON_ERROR(gpio_set_level(in2_for(motor), 0), TAG, "clear direction input 2");
    last_direction[motor] = MOTOR_STOP;
    return ESP_OK;
}

esp_err_t motor_driver_stop(void)
{
    if (!initialized) return ESP_ERR_INVALID_STATE;
    ESP_RETURN_ON_ERROR(stop_one(MOTOR_A), TAG, "stop motor A");
    ESP_RETURN_ON_ERROR(stop_one(MOTOR_B), TAG, "stop motor B");
    return ESP_OK;
}

esp_err_t motor_driver_set(motor_id_t motor, motor_direction_t direction, uint8_t duty_percent)
{
    if (!initialized) return ESP_ERR_INVALID_STATE;
    if (motor != MOTOR_A && motor != MOTOR_B) return ESP_ERR_INVALID_ARG;
    if (direction < MOTOR_STOP || direction > MOTOR_REVERSE || duty_percent > 100) return ESP_ERR_INVALID_ARG;
    if (direction == MOTOR_STOP || duty_percent == 0) return stop_one(motor);

    const ledc_channel_t channel = channel_for(motor);
    const uint32_t duty = ((uint32_t)duty_percent * MOTOR_PWM_MAX_DUTY) / 100;
    if (direction == last_direction[motor]) {
        /* Same direction: only the duty changes. */
        ESP_RETURN_ON_ERROR(ledc_set_duty(MOTOR_PWM_MODE, channel, duty), TAG, "set PWM duty");
        ESP_RETURN_ON_ERROR(ledc_update_duty(MOTOR_PWM_MODE, channel), TAG, "apply PWM duty");
        return ESP_OK;
    }
    /* Remove drive before changing polarity, then apply direction before PWM. */
    ESP_RETURN_ON_ERROR(ledc_set_duty(MOTOR_PWM_MODE, channel, 0), TAG, "disable PWM before direction change");
    ESP_RETURN_ON_ERROR(ledc_update_duty(MOTOR_PWM_MODE, channel), TAG, "apply disabled PWM");
    const int forward = (direction == MOTOR_FORWARD);
    ESP_RETURN_ON_ERROR(gpio_set_level(in1_for(motor), forward), TAG, "set direction input 1");
    ESP_RETURN_ON_ERROR(gpio_set_level(in2_for(motor), !forward), TAG, "set direction input 2");

    ESP_RETURN_ON_ERROR(ledc_set_duty(MOTOR_PWM_MODE, channel, duty), TAG, "set PWM duty");
    ESP_RETURN_ON_ERROR(ledc_update_duty(MOTOR_PWM_MODE, channel), TAG, "apply PWM duty");
    last_direction[motor] = direction;
    ESP_LOGI(TAG, "motor %c command: %s at %u%%", motor == MOTOR_A ? 'A' : 'B',
             direction == MOTOR_FORWARD ? "forward" : "reverse", duty_percent);
    return ESP_OK;
}

esp_err_t motor_driver_init_safe(void)
{
    const uint64_t mask = (1ULL << MOTOR_ENA_PIN) | (1ULL << MOTOR_IN1_PIN) |
                          (1ULL << MOTOR_IN2_PIN) | (1ULL << MOTOR_ENB_PIN) |
                          (1ULL << MOTOR_IN3_PIN) | (1ULL << MOTOR_IN4_PIN);
    const gpio_config_t cfg = {
        .pin_bit_mask = mask,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    /* Preload low latches before enabling outputs or PWM channels. */
    for (size_t i = 0; i < sizeof(control_pins) / sizeof(control_pins[0]); ++i) {
        ESP_RETURN_ON_ERROR(gpio_set_level(control_pins[i], 0), TAG, "preload safe output");
    }
    ESP_RETURN_ON_ERROR(gpio_config(&cfg), TAG, "configure L298N control pins");

    const ledc_timer_config_t timer_cfg = {
        .speed_mode = MOTOR_PWM_MODE,
        .duty_resolution = MOTOR_PWM_RESOLUTION,
        .timer_num = MOTOR_PWM_TIMER,
        .freq_hz = MOTOR_PWM_FREQUENCY,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_RETURN_ON_ERROR(ledc_timer_config(&timer_cfg), TAG, "configure PWM timer");

    const ledc_channel_config_t channels[] = {
        { .gpio_num = MOTOR_ENA_PIN, .speed_mode = MOTOR_PWM_MODE, .channel = LEDC_CHANNEL_0,
          .intr_type = LEDC_INTR_DISABLE, .timer_sel = MOTOR_PWM_TIMER, .duty = 0, .hpoint = 0 },
        { .gpio_num = MOTOR_ENB_PIN, .speed_mode = MOTOR_PWM_MODE, .channel = LEDC_CHANNEL_1,
          .intr_type = LEDC_INTR_DISABLE, .timer_sel = MOTOR_PWM_TIMER, .duty = 0, .hpoint = 0 },
    };
    ESP_RETURN_ON_ERROR(ledc_channel_config(&channels[0]), TAG, "configure motor A PWM");
    ESP_RETURN_ON_ERROR(ledc_channel_config(&channels[1]), TAG, "configure motor B PWM");

    initialized = true;
    ESP_RETURN_ON_ERROR(motor_driver_stop(), TAG, "apply stopped state");
    ESP_LOGI(TAG, "L298N PWM ready at %u Hz; both enables are low", MOTOR_PWM_FREQUENCY);
    return ESP_OK;
}
