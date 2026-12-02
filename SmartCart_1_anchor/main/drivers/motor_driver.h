#ifndef MOTOR_DRIVER_H
#define MOTOR_DRIVER_H

#include <stdint.h>
#include "esp_err.h"

typedef enum {
    MOTOR_A = 0,
    MOTOR_B = 1,
} motor_id_t;

typedef enum {
    MOTOR_STOP = 0,
    MOTOR_FORWARD,
    MOTOR_REVERSE,
} motor_direction_t;

/* Configure pins and PWM with both bridges disabled; does not move motors. */
esp_err_t motor_driver_init_safe(void);

/* Set one motor direction and PWM duty (0-100%). Not called by app_main. */
esp_err_t motor_driver_set(motor_id_t motor, motor_direction_t direction, uint8_t duty_percent);

/* Disable both bridges and hold all direction inputs low. */
esp_err_t motor_driver_stop(void);

#endif
