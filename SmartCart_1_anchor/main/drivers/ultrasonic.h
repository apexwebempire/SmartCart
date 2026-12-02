#ifndef ULTRASONIC_H
#define ULTRASONIC_H

#include <stdint.h>
#include "esp_err.h"

#define ULTRASONIC_SENSOR_COUNT 3

typedef enum {
    ULTRASONIC_FRONT = 0,
    ULTRASONIC_LEFT,
    ULTRASONIC_RIGHT,
} ultrasonic_id_t;

typedef enum {
    ULTRASONIC_FAILURE_NONE = 0,
    ULTRASONIC_FAILURE_INVALID_ARGUMENT,
    ULTRASONIC_FAILURE_ECHO_NOT_IDLE,
    ULTRASONIC_FAILURE_TRIGGER_IO,
    ULTRASONIC_FAILURE_NO_RISING_EDGE,
    ULTRASONIC_FAILURE_NO_FALLING_EDGE,
    ULTRASONIC_FAILURE_OUT_OF_RANGE,
} ultrasonic_failure_t;

esp_err_t ultrasonic_init(void);
esp_err_t ultrasonic_measure_cm(ultrasonic_id_t sensor, uint32_t *distance_cm,
                                ultrasonic_failure_t *failure);
const char *ultrasonic_failure_name(ultrasonic_failure_t failure);
const char *ultrasonic_name(ultrasonic_id_t sensor);

#endif