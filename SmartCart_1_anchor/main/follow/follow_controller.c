/*
 * follow_controller.c  --  ESP32 glue for the follow logic (Step 3).
 *
 * A 10 Hz task (Core 0) collects:
 *   - the cart's own UWB distance and its age   (smartcart_uwb_service)
 *   - the latest phone pose and its age         (gatt_uwb_oob, Phone Pose CD170005)
 *   - the latest front/left/right ultrasonic    (fed by the app_main sensor loop)
 * runs follow_logic_step() and, in DRIVE mode only, applies the two wheel duties.
 *
 * Modes:  OFF   (boot default) motors untouched
 *         SIM   logic runs, commands are printed and logged, motors stay stopped
 *         DRIVE logic drives the motors; entered only with "follow start confirm"
 * Every stop condition in the logic outputs zero duty immediately; DRIVE also falls back to OFF
 * when the phone disconnects or the UWB distance has been missing for FOLLOW_DISARM_MS.
 */
#include "follow_controller.h"

#include <inttypes.h>
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_console.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "follow_logic.h"
#include "motor_driver.h"
#include "sd_logger.h"
#include "gatt_uwb_oob.h"
#include "uwb_fira/smartcart_uwb_service.h"

/* ---- wheel mapping: check with "motor-test confirm" (wheels raised) and adjust ---------------
 * The logic speaks of LEFT and RIGHT wheels driving FORWARD. If the cart turns the wrong way in
 * the bench test, swap the motors; if a wheel spins backwards, invert it. */
#define FOLLOW_LEFT_MOTOR     MOTOR_A
#define FOLLOW_RIGHT_MOTOR    MOTOR_B
#define FOLLOW_INVERT_LEFT    0
#define FOLLOW_INVERT_RIGHT   0

#define FOLLOW_PERIOD_MS      100
#define FOLLOW_PRINT_MS       1000
#define FOLLOW_LOG_MS         200
#define FOLLOW_DISARM_MS      3000      /* DRIVE -> OFF after this long without UWB */
#define FOLLOW_TASK_STACK     4096
#define FOLLOW_TASK_PRIO      5

typedef enum { FOLLOW_OFF = 0, FOLLOW_SIM, FOLLOW_DRIVE } follow_run_t;

static const char *TAG = "follow";
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static volatile follow_run_t s_run = FOLLOW_OFF;
static follow_params_t s_params;           /* guarded by s_lock */
static bool s_restart;                     /* reset logic state on next tick */
static follow_output_t s_last_out;         /* for status */
static follow_inputs_t s_last_in;

/* ultrasonic feed, guarded by s_lock */
static bool s_us_valid[FOLLOW_US_COUNT];
static float s_us_cm[FOLLOW_US_COUNT];
static int64_t s_us_time_us[FOLLOW_US_COUNT];

static const char *run_name(follow_run_t r)
{
    return r == FOLLOW_DRIVE ? "DRIVE" : (r == FOLLOW_SIM ? "SIM" : "OFF");
}

static void apply_wheels(float left_pct, float right_pct)
{
    const uint8_t l = (uint8_t)lroundf(fminf(fmaxf(left_pct, 0.0f), 100.0f));
    const uint8_t r = (uint8_t)lroundf(fminf(fmaxf(right_pct, 0.0f), 100.0f));
    if (l == 0 && r == 0) {
        (void)motor_driver_stop();
        return;
    }
    esp_err_t e1 = motor_driver_set(FOLLOW_LEFT_MOTOR, FOLLOW_INVERT_LEFT ? MOTOR_REVERSE : MOTOR_FORWARD, l);
    esp_err_t e2 = motor_driver_set(FOLLOW_RIGHT_MOTOR, FOLLOW_INVERT_RIGHT ? MOTOR_REVERSE : MOTOR_FORWARD, r);
    if (e1 != ESP_OK || e2 != ESP_OK) {
        (void)motor_driver_stop();
        s_run = FOLLOW_OFF;
        ESP_LOGE(TAG, "motor command failed (%s / %s): following OFF", esp_err_to_name(e1), esp_err_to_name(e2));
    }
}

void follow_controller_stop(const char *why)
{
    const follow_run_t was = s_run;
    s_run = FOLLOW_OFF;
    (void)motor_driver_stop();
    if (was != FOLLOW_OFF) ESP_LOGW(TAG, "following %s -> OFF (%s); motors stopped", run_name(was), why);
}

bool follow_controller_active(void)
{
    return s_run != FOLLOW_OFF;
}

void follow_controller_feed_ultrasonic(ultrasonic_id_t sensor, esp_err_t err,
                                       ultrasonic_failure_t failure, uint32_t distance_cm)
{
    if ((int)sensor < 0 || (int)sensor >= FOLLOW_US_COUNT) return;
    bool valid = false;
    float cm = 0.0f;
    if (err == ESP_OK) {
        valid = true;
        cm = (float)distance_cm;
    } else if (failure == ULTRASONIC_FAILURE_OUT_OF_RANGE || failure == ULTRASONIC_FAILURE_NO_FALLING_EDGE) {
        /* The HC-SR04 holds echo high (or returns > 4 m) when nothing reflects: path is clear. */
        valid = true;
        cm = 400.0f;
    }
    /* Other failures (no echo at all, trigger I/O, echo stuck) mean the sensor cannot be trusted. */
    portENTER_CRITICAL(&s_lock);
    s_us_valid[sensor] = valid;
    s_us_cm[sensor] = cm;
    s_us_time_us[sensor] = esp_timer_get_time();
    portEXIT_CRITICAL(&s_lock);
}

static void gather_inputs(follow_inputs_t *in, float dt_s)
{
    memset(in, 0, sizeof(*in));
    in->dt_s = dt_s;
    const int64_t now = esp_timer_get_time();

    uint32_t cm = 0, age = UINT32_MAX;
    in->uwb_valid = smartcart_uwb_service_distance_age(&cm, &age);
    in->uwb_cm = (float)cm;
    in->uwb_age_ms = age;

    uwb_oob_phone_pose_t pose;
    uint32_t pose_age = UINT32_MAX;
    if (smartcart_uwb_service_ble_ready() && gatt_uwb_oob_get_phone_pose(&pose, &pose_age)) {
        in->pose_valid = true;
        in->pose_age_ms = pose_age;
        in->pose_upright = (pose.flags & UWB_OOB_POSE_FLAG_HEADING_OK) != 0;
        in->az_valid = pose.azimuth_ddeg != UWB_OOB_ANGLE_INVALID;
        in->az_deg = pose.azimuth_ddeg / 10.0f;
        in->heading_valid = pose.heading_ddeg != UWB_OOB_HEADING_INVALID;
        in->heading_deg = pose.heading_ddeg / 10.0f;
    }

    portENTER_CRITICAL(&s_lock);
    for (int i = 0; i < FOLLOW_US_COUNT; ++i) {
        in->us_valid[i] = s_us_valid[i] && s_us_time_us[i] != 0;
        in->us_cm[i] = s_us_cm[i];
        const int64_t a = s_us_time_us[i] ? (now - s_us_time_us[i]) / 1000 : INT32_MAX;
        in->us_age_ms[i] = (uint32_t)(a > INT32_MAX ? INT32_MAX : a);
    }
    portEXIT_CRITICAL(&s_lock);
}

static void follow_task(void *arg)
{
    (void)arg;
    follow_state_t st;
    follow_logic_reset(&st);
    TickType_t wake = xTaskGetTickCount();
    int64_t last_us = esp_timer_get_time(), last_print_us = 0, last_log_us = 0, last_uwb_ok_us = 0;
    follow_run_t prev_run = FOLLOW_OFF;

    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(FOLLOW_PERIOD_MS));
        const int64_t now = esp_timer_get_time();
        const float dt = (float)(now - last_us) / 1e6f;
        last_us = now;

        const follow_run_t run = s_run;
        if (run == FOLLOW_OFF) {
            prev_run = run;
            continue;
        }
        follow_params_t p;
        bool restart;
        portENTER_CRITICAL(&s_lock);
        p = s_params;
        restart = s_restart;
        s_restart = false;
        portEXIT_CRITICAL(&s_lock);
        if (restart || prev_run == FOLLOW_OFF) {
            follow_logic_reset(&st);
            last_uwb_ok_us = now;
        }
        prev_run = run;

        follow_inputs_t in;
        gather_inputs(&in, dt);
        follow_output_t out;
        follow_logic_step(&p, &st, &in, &out);

        if (in.uwb_valid && in.uwb_age_ms <= p.uwb_timeout_ms) last_uwb_ok_us = now;
        if (run == FOLLOW_DRIVE) {
            if (!smartcart_uwb_service_ble_ready() || !smartcart_uwb_service_ranging()) {
                follow_controller_stop("phone session ended");
                continue;
            }
            if (now - last_uwb_ok_us > (int64_t)FOLLOW_DISARM_MS * 1000) {
                follow_controller_stop("no UWB distance for 3 s");
                continue;
            }
            if (s_run == FOLLOW_DRIVE) apply_wheels(out.left_pct, out.right_pct);
        }

        portENTER_CRITICAL(&s_lock);
        s_last_out = out;
        s_last_in = in;
        portEXIT_CRITICAL(&s_lock);

        if (now - last_print_us >= FOLLOW_PRINT_MS * 1000) {
            last_print_us = now;
            printf("[follow %s] %-7s d=%4.0fcm az=%s%5.1f hdg=%5.1f brg=%5.1f los=%5.1f clos=%5.1f US F/L/R=%3.0f/%3.0f/%3.0f -> L=%3.0f%% R=%3.0f%% (%s)\n",
                   run_name(run), follow_mode_name(out.mode), in.uwb_cm,
                   in.pose_upright ? "" : "~", in.az_deg, in.heading_deg,
                   isnan(out.bearing_deg) ? -1.0f : out.bearing_deg, out.los_rate_dps, out.closing_cm_s,
                   in.us_cm[0], in.us_cm[1], in.us_cm[2], out.left_pct, out.right_pct,
                   follow_reason_name(out.reason));
        }
        if (now - last_log_us >= FOLLOW_LOG_MS * 1000) {
            last_log_us = now;
            char line[128];
            (void)snprintf(line, sizeof(line),
                           "%s %s d=%.0f az=%.1f up=%d hdg=%.1f los=%.1f clos=%.1f us=%.0f/%.0f/%.0f L=%.0f R=%.0f",
                           run_name(run), follow_mode_name(out.mode), in.uwb_cm, in.az_deg,
                           in.pose_upright ? 1 : 0, in.heading_deg, out.los_rate_dps, out.closing_cm_s,
                           in.us_cm[0], in.us_cm[1], in.us_cm[2], out.left_pct, out.right_pct);
            (void)sd_logger_log_text("follow", line);
        }
    }
}

/* ------------------------------------------------------------------------------------------- */
/* Console                                                                                     */
/* ------------------------------------------------------------------------------------------- */

typedef struct { const char *name; size_t offset; const char *help; } param_entry_t;
#define PF(field) offsetof(follow_params_t, field)
static const param_entry_t k_params[] = {
    { "target",   PF(target_cm),          "desired gap, cm" },
    { "deadband", PF(deadband_cm),        "no motion within target +/- this, cm" },
    { "stop",     PF(stop_cm),            "stop if closer, cm" },
    { "lost",     PF(lost_cm),            "stop if farther, cm" },
    { "kp",       PF(kp_pct_per_cm),      "forward duty per cm of gap error" },
    { "min",      PF(min_drive_pct),      "minimum forward duty, %" },
    { "max",      PF(max_drive_pct),      "maximum forward duty, %" },
    { "front",    PF(front_stop_cm),      "front obstacle stop, cm" },
    { "side",     PF(side_avoid_cm),      "side obstacle avoid, cm" },
    { "azscale",  PF(az_scale),           "reported azimuth / true angle" },
    { "azmax",    PF(az_valid_deg),       "trust |azimuth| up to, deg" },
    { "navgain",  PF(nav_gain),           "ANGLE mode turn duty per deg/s" },
    { "maxturn",  PF(max_turn_pct),       "largest left/right difference, %" },
    { "seekmax",  PF(seek_max_drive_pct), "SEEK mode forward duty cap, %" },
    { "seekamp",  PF(seek_dither_pct),    "SEEK weave amplitude, %" },
    { "seekper",  PF(seek_period_s),      "SEEK weave period, s" },
    { "seekgain", PF(seek_gain),          "SEEK turn per correlation" },
};

static void print_params(void)
{
    follow_params_t p;
    portENTER_CRITICAL(&s_lock);
    p = s_params;
    portEXIT_CRITICAL(&s_lock);
    for (size_t i = 0; i < sizeof(k_params) / sizeof(k_params[0]); ++i) {
        const float v = *(const float *)((const uint8_t *)&p + k_params[i].offset);
        printf("  %-9s = %7.2f   %s\n", k_params[i].name, v, k_params[i].help);
    }
}

static void print_status(void)
{
    follow_output_t o;
    follow_inputs_t in;
    portENTER_CRITICAL(&s_lock);
    o = s_last_out;
    in = s_last_in;
    portEXIT_CRITICAL(&s_lock);
    printf("Following: %s\n", run_name(s_run));
    if (s_run == FOLLOW_OFF) {
        printf("  (OFF: motors are not driven by the follow logic)\n");
        return;
    }
    printf("  mode %s, %s\n", follow_mode_name(o.mode), follow_reason_name(o.reason));
    printf("  cart UWB %s %.0f cm (age %lu ms)\n", in.uwb_valid ? "" : "NONE", in.uwb_cm, (unsigned long)in.uwb_age_ms);
    if (in.pose_valid) {
        printf("  phone az %.1f deg, heading %.1f deg, %s, age %lu ms; bearing %.1f, LOS rate %.1f deg/s\n",
               in.az_deg, in.heading_deg, in.pose_upright ? "upright" : "flat",
               (unsigned long)in.pose_age_ms, isnan(o.bearing_deg) ? -1.0f : o.bearing_deg, o.los_rate_dps);
    } else {
        printf("  phone pose: none (SEEK mode only)\n");
    }
    printf("  ultrasonic front/left/right %.0f/%.0f/%.0f cm\n", in.us_cm[0], in.us_cm[1], in.us_cm[2]);
    printf("  wheels L %.0f%% R %.0f%% (speed %.0f, turn %+.0f), closing %.1f cm/s\n",
           o.left_pct, o.right_pct, o.speed_pct, o.turn_pct, o.closing_cm_s);
}

static int follow_command(int argc, char **argv)
{
    if (argc < 2 || strcmp(argv[1], "status") == 0) {
        print_status();
        return 0;
    }
    if (strcmp(argv[1], "stop") == 0) {
        follow_controller_stop("console");
        printf("Following OFF, motors stopped.\n");
        return 0;
    }
    if (strcmp(argv[1], "sim") == 0) {
        (void)motor_driver_stop();
        portENTER_CRITICAL(&s_lock);
        s_restart = true;
        portEXIT_CRITICAL(&s_lock);
        s_run = FOLLOW_SIM;
        printf("Following SIM: the logic runs and prints once a second; motors stay stopped. 'follow stop' to end.\n");
        return 0;
    }
    if (strcmp(argv[1], "start") == 0) {
        if (argc != 3 || strcmp(argv[2], "confirm") != 0) {
            printf("DRIVE moves the cart. First runs: wheels RAISED, motor supply on, hand near the power switch.\n"
                   "Needs: phone ranging (Start Live Ranging), front ultrasonic working.\n"
                   "Then type: follow start confirm      ('follow stop' or closing the app stops it)\n");
            return 1;
        }
        if (!smartcart_uwb_service_ranging()) {
            printf("Refused: no UWB session. Start Live Ranging in the app first.\n");
            return 1;
        }
        portENTER_CRITICAL(&s_lock);
        s_restart = true;
        portEXIT_CRITICAL(&s_lock);
        s_run = FOLLOW_DRIVE;
        ESP_LOGW(TAG, "following DRIVE: motors are live ('follow stop' to end)");
        return 0;
    }
    if (strcmp(argv[1], "params") == 0) {
        print_params();
        return 0;
    }
    if (strcmp(argv[1], "set") == 0 && argc == 4) {
        char *end = NULL;
        const float v = strtof(argv[3], &end);
        if (end == argv[3] || *end != '\0' || !isfinite(v)) {
            printf("Not a number: %s\n", argv[3]);
            return 1;
        }
        for (size_t i = 0; i < sizeof(k_params) / sizeof(k_params[0]); ++i) {
            if (strcmp(argv[2], k_params[i].name) == 0) {
                portENTER_CRITICAL(&s_lock);
                *(float *)((uint8_t *)&s_params + k_params[i].offset) = v;
                if (s_params.min_drive_pct > s_params.max_drive_pct) s_params.min_drive_pct = s_params.max_drive_pct;
                s_restart = true;
                portEXIT_CRITICAL(&s_lock);
                printf("%s = %.2f (until reboot)\n", k_params[i].name, v);
                return 0;
            }
        }
        printf("Unknown parameter '%s'. 'follow params' lists them.\n", argv[2]);
        return 1;
    }
    printf("Usage: follow [status] | sim | start confirm | stop | params | set <name> <value>\n");
    return 1;
}

esp_err_t follow_controller_register_console(void)
{
    const esp_console_cmd_t cmd = {
        .command = "follow",
        .help = "Follow-the-shopper: status | sim (no motors) | start confirm (motors) | stop | params | set <name> <value>",
        .hint = "[status|sim|start confirm|stop|params|set]",
        .func = follow_command,
    };
    return esp_console_cmd_register(&cmd);
}

esp_err_t follow_controller_init(void)
{
    follow_logic_default_params(&s_params);
    BaseType_t ok = xTaskCreatePinnedToCore(follow_task, "follow", FOLLOW_TASK_STACK, NULL,
                                            FOLLOW_TASK_PRIO, NULL, 0);
    return ok == pdPASS ? ESP_OK : ESP_ERR_NO_MEM;
}
