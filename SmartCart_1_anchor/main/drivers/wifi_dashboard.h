#ifndef SMARTCART_WIFI_DASHBOARD_H
#define SMARTCART_WIFI_DASHBOARD_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#define WIFI_DASHBOARD_SENSOR_COUNT 3

typedef enum {
    WIFI_DASHBOARD_FRONT = 0,
    WIFI_DASHBOARD_LEFT,
    WIFI_DASHBOARD_RIGHT,
} wifi_dashboard_sensor_t;

esp_err_t wifi_dashboard_start(void);
void wifi_dashboard_set_subsystems(bool mcp_ready, bool sd_ready, bool gm65_ready);
void wifi_dashboard_set_sensor(wifi_dashboard_sensor_t sensor, bool valid, uint32_t cm);
void wifi_dashboard_set_uwb(bool radio_ready, bool ranging, bool distance_valid, uint32_t distance_cm);

#endif
