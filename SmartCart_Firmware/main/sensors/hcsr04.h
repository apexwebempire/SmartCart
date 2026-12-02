#ifndef HCSR04_H
#define HCSR04_H
#include "esp_err.h"
typedef enum { HCSR04_FRONT = 0, HCSR04_LEFT, HCSR04_RIGHT, HCSR04_SENSOR_COUNT } hcsr04_sensor_t;
esp_err_t hcsr04_init(void);
esp_err_t hcsr04_read_cm(hcsr04_sensor_t sensor, float *distance_cm);
esp_err_t hcsr04_get_cached_cm(hcsr04_sensor_t sensor, float *distance_cm);
#endif
