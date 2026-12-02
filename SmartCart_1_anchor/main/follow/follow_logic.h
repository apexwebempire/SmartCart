/*
 * follow_logic.h  --  SmartCart "follow the shopper" decision logic (Step 3).
 *
 * Pure C, no ESP-IDF calls: it can be compiled and unit-tested on a PC (test/follow_logic_test.c).
 * The ESP32 glue (follow_controller.c) gathers the inputs every tick, calls follow_logic_step()
 * and applies the two wheel commands.
 *
 * Inputs per tick
 *   - UWB distance measured by the cart (DS-TWR), and its age.
 *   - Phone pose from the app: azimuth of the cart seen by the phone, phone compass heading,
 *     "phone upright" flag, and its age.
 *   - Front / left / right ultrasonic distances and their ages.
 *
 * Speed: proportional to (distance - target gap), clamped between a minimum drive (motors stall
 * below it) and a maximum. Never reverses.
 *
 * Steering, two modes (chosen automatically every tick):
 *   ANGLE  phone pose is valid (fresh, upright, |azimuth| within the trusted range).
 *          Bearing from the phone to the cart in world (compass) terms:
 *              b = heading - azimuth / az_scale          (azimuth positive = cart to the LEFT
 *                                                          of the phone's back, measured 2026-12-01)
 *          The line of sight from the cart to the shopper is b + 180. If that line rotates while
 *          the cart moves, the cart is not heading at the shopper: turn with the rotation
 *          (proportional navigation). This needs no compass on the cart.
 *   SEEK   no usable angle (phone in a pocket, facing away, or flat).
 *          Extremum seeking on the closing speed (how fast the distance shrinks): the cart weaves
 *          gently (a small sinusoidal turn), the weave's heading offset is correlated with the
 *          closing speed, and the cart turns toward the side where the distance shrinks faster.
 *   Ultrasonic side readings add an avoidance turn; a front obstacle stops the cart.
 */
#ifndef FOLLOW_LOGIC_H
#define FOLLOW_LOGIC_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum { FOLLOW_US_FRONT = 0, FOLLOW_US_LEFT = 1, FOLLOW_US_RIGHT = 2, FOLLOW_US_COUNT = 3 };

typedef enum {
    FOLLOW_MODE_STOPPED = 0,   /* a safety rule stopped the cart this tick */
    FOLLOW_MODE_HOLD,          /* in the target gap: standing still is the right action */
    FOLLOW_MODE_ANGLE,         /* steering from the phone's angle + heading */
    FOLLOW_MODE_SEEK,          /* steering from the distance trend */
} follow_mode_t;

typedef enum {
    FOLLOW_REASON_OK = 0,
    FOLLOW_REASON_UWB_STALE,       /* no fresh cart UWB distance */
    FOLLOW_REASON_TOO_CLOSE,       /* closer than stop_cm */
    FOLLOW_REASON_LOST,            /* farther than lost_cm: do not chase */
    FOLLOW_REASON_FRONT_OBSTACLE,  /* front ultrasonic below front_stop_cm */
    FOLLOW_REASON_FRONT_UNKNOWN,   /* front ultrasonic missing/stale: cannot see ahead */
    FOLLOW_REASON_IN_GAP,          /* within target gap (mode HOLD) */
} follow_reason_t;

typedef struct {
    /* gap control */
    float target_cm;        /* desired distance to the shopper                        (100) */
    float deadband_cm;      /* no motion within target +/- deadband                    (15) */
    float stop_cm;          /* closer than this: stop                                   (60) */
    float lost_cm;          /* farther than this: stop, do not chase                   (600) */
    float kp_pct_per_cm;    /* forward duty per cm of gap error                       (0.25) */
    float min_drive_pct;    /* smallest forward duty that moves the cart               (35) */
    float max_drive_pct;    /* forward duty cap                                        (60) */
    float slew_pct_per_s;   /* max increase of a wheel duty per second (decrease is instant) (80) */
    /* timeouts */
    uint32_t uwb_timeout_ms;   /* (600) */
    uint32_t pose_timeout_ms;  /* (500) */
    uint32_t us_timeout_ms;    /* (600) */
    /* obstacles */
    float front_stop_cm;    /* (40) */
    float side_avoid_cm;    /* (30) */
    float avoid_turn_pct;   /* differential added away from a close side obstacle (20) */
    /* ANGLE mode */
    float az_valid_deg;     /* trust |azimuth| up to this                               (60) */
    float az_scale;         /* measured azimuth / true angle; 2026-12-01 hand test ~0.5   (0.5) */
    float nav_gain;         /* differential duty per deg/s of line-of-sight rotation     (1.0) */
    float los_filter_s;     /* time constant of the bearing filter                      (0.4) */
    /* SEEK mode (extremum seeking) */
    float seek_max_drive_pct; /* forward duty cap while steering without the angle      (45) */
    float seek_dither_pct;  /* weave amplitude, differential duty                        (20) */
    float seek_period_s;    /* weave period                                              (6) */
    float seek_gain;        /* turn duty per unit of correlation                         (1.0) */
    float seek_grad_tau_s;  /* averaging time of the correlation                         (2) */
    /* differential limit */
    float max_turn_pct;     /* largest left/right duty difference                       (30) */
} follow_params_t;

typedef struct {
    bool     uwb_valid;
    float    uwb_cm;
    uint32_t uwb_age_ms;

    bool     pose_valid;      /* a pose packet exists on this connection */
    bool     pose_upright;
    bool     az_valid;
    float    az_deg;          /* phone azimuth of the cart, + = cart left of the phone's back */
    bool     heading_valid;
    float    heading_deg;     /* 0..360, compass bearing of the phone's back */
    uint32_t pose_age_ms;

    bool     us_valid[FOLLOW_US_COUNT];
    float    us_cm[FOLLOW_US_COUNT];
    uint32_t us_age_ms[FOLLOW_US_COUNT];

    float    dt_s;            /* time since the previous step */
} follow_inputs_t;

typedef struct {
    /* filters / memory (zero-initialise with follow_logic_reset) */
    bool  have_bearing;
    float bearing_deg;        /* filtered phone->cart bearing */
    float los_rate_dps;       /* filtered rate of the bearing, deg/s */
    bool  have_dist;
    float dist_f_cm;          /* filtered distance */
    float closing_cm_s;       /* filtered closing speed (+ = getting closer) */
    float seek_t_s;           /* weave phase time */
    float seek_c_mean;        /* slow mean of the closing speed */
    float seek_grad;          /* correlation of closing speed with weave heading offset */
    float left_pct, right_pct;   /* last applied (for slew limiting) */
} follow_state_t;

typedef struct {
    float left_pct;           /* 0..100 forward duty */
    float right_pct;
    follow_mode_t mode;
    follow_reason_t reason;
    float speed_pct;          /* common forward part */
    float turn_pct;           /* + = turn right (left wheel faster) */
    float bearing_deg;        /* diagnostics */
    float los_rate_dps;
    float closing_cm_s;
} follow_output_t;

void follow_logic_default_params(follow_params_t *p);
void follow_logic_reset(follow_state_t *s);
void follow_logic_step(const follow_params_t *p, follow_state_t *s,
                       const follow_inputs_t *in, follow_output_t *out);

const char *follow_mode_name(follow_mode_t m);
const char *follow_reason_name(follow_reason_t r);

/* Wrap an angle to (-180, 180]. Exposed for tests. */
float follow_wrap180(float deg);

#ifdef __cplusplus
}
#endif

#endif /* FOLLOW_LOGIC_H */
