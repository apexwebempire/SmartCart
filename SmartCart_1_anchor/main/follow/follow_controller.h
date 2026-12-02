#ifndef SMARTCART_FOLLOW_CONTROLLER_H
#define SMARTCART_FOLLOW_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "ultrasonic.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Follow controller (Step 3). Starts OFF: it never moves the motors until the console command
 * "follow start confirm" is given. "follow sim" runs the full logic without driving motors. */
esp_err_t follow_controller_init(void);

/* Register the "follow" console command. Call before esp_console_start_repl(). */
esp_err_t follow_controller_register_console(void);

/* Feed one ultrasonic measurement (from the app_main sensor loop). */
void follow_controller_feed_ultrasonic(ultrasonic_id_t sensor, esp_err_t err,
                                       ultrasonic_failure_t failure, uint32_t distance_cm);

/* True while SIM or DRIVE is active (the motor bench test refuses to run then). */
bool follow_controller_active(void);

/* Stop following and the motors (any task). */
void follow_controller_stop(const char *why);

#ifdef __cplusplus
}
#endif

#endif
