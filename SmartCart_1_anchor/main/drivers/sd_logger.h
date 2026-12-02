#ifndef SD_LOGGER_H
#define SD_LOGGER_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

/* Optional SPI microSD logger. Mounting never formats the card. */
esp_err_t sd_logger_init(void);
bool sd_logger_is_ready(void);
esp_err_t sd_logger_log_sensor(const char *sensor_name, esp_err_t result, uint32_t distance_cm);
esp_err_t sd_logger_log_barcode(const char *barcode);
/* Free-form event line: type column + value text (truncated to the logger's field size). */
esp_err_t sd_logger_log_text(const char *type, const char *value);
esp_err_t sd_logger_log_uwb_distance(uint32_t distance_cm, uint32_t session_id, uint16_t sequence);
/* One UWB round: the cart's own DS-TWR distance plus the latest phone pose (Step 2).
 * Angles and heading in 0.1 degree; pose_valid=false writes "pose=none". */
esp_err_t sd_logger_log_uwb_round(uint32_t cart_cm, uint16_t sequence, bool pose_valid,
                                  uint32_t phone_cm, int16_t azimuth_ddeg, int16_t elevation_ddeg,
                                  uint16_t heading_ddeg, uint8_t heading_accuracy, uint8_t flags,
                                  uint32_t pose_age_ms);

#endif
