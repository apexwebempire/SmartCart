/*
 * follow_logic_test.c  --  PC test of main/follow/follow_logic.c (not part of the ESP-IDF build).
 *
 *   gcc -std=c11 -O2 -Wall -Wextra -I../main/follow follow_logic_test.c ../main/follow/follow_logic.c -lm -o flt
 *   ./flt
 *
 * A simple 2-D simulation: the cart is a differential-drive robot (speed and turn rate
 * proportional to wheel duty), the shopper stands or walks, the phone reports azimuth with the
 * scale and sign measured on 2026-12-01 (positive = cart left of the phone's back, ~0.5 of the
 * true angle) plus noise, and the cart's UWB distance has noise. Each scenario checks an outcome.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "follow_logic.h"

#define DEG (3.14159265f / 180.0f)

static int failures = 0;
#define CHECK(cond, ...) do { if (cond) { printf("  PASS: " __VA_ARGS__); printf("\n"); } \
                              else { printf("  FAIL: " __VA_ARGS__); printf("\n"); failures++; } } while (0)

static float frand(float a) { return a * (2.0f * (float)rand() / (float)RAND_MAX - 1.0f); }

/* compass bearing from (x1,y1) to (x2,y2); x = east, y = north */
static float bearing(float x1, float y1, float x2, float y2)
{
    float b = atan2f(x2 - x1, y2 - y1) / DEG;
    return b < 0 ? b + 360.0f : b;
}

typedef struct {
    float cx, cy, ch;        /* cart position (cm) and heading (deg) */
    float ux, uy;            /* shopper */
    float uvx, uvy;          /* shopper velocity cm/s */
    float walk_until_s;
    bool  phone_ok;          /* phone held facing the cart, upright */
    float phone_offset_deg;  /* how far off the shopper points the phone */
    float phone_wobble_deg;  /* hand rotation amplitude */
    float az_true_scale;     /* reported az = true az * this */
    float front_cm;          /* front ultrasonic reading */
} world_t;

typedef struct { float min_d, final_d, final_head_err; int hold_ticks, angle_ticks, seek_ticks;
                 float first_hold_s; float max_speed_cm_s; } result_t;

static result_t run(world_t w, follow_params_t p, float seconds, bool verbose)
{
    follow_state_t s;
    follow_logic_reset(&s);
    const float dt = 0.1f, kv = 1.5f, kw = 2.0f;   /* cm/s per %, deg/s per % of difference */
    result_t r = { 1e9f, 0, 0, 0, 0, 0, -1.0f, 0 };
    for (int i = 0; i < (int)(seconds / dt); ++i) {
        const float t = i * dt;
        if (t < w.walk_until_s) { w.ux += w.uvx * dt; w.uy += w.uvy * dt; }

        const float d_true = hypotf(w.ux - w.cx, w.uy - w.cy);
        const float b_true = bearing(w.ux, w.uy, w.cx, w.cy);           /* shopper -> cart */
        const float phone_h = b_true + w.phone_offset_deg + w.phone_wobble_deg * sinf(t * 1.3f);
        const float az_true = follow_wrap180(phone_h - b_true);          /* + = cart to the left */

        follow_inputs_t in;
        memset(&in, 0, sizeof(in));
        in.uwb_valid = true;
        in.uwb_cm = d_true + frand(8.0f);
        in.uwb_age_ms = 100;
        in.pose_valid = w.phone_ok;
        in.pose_upright = w.phone_ok;
        in.az_valid = w.phone_ok;
        in.az_deg = az_true * w.az_true_scale + frand(3.0f);
        in.heading_valid = w.phone_ok;
        in.heading_deg = fmodf(phone_h + 360.0f, 360.0f);
        in.pose_age_ms = 100;
        for (int k = 0; k < FOLLOW_US_COUNT; ++k) { in.us_valid[k] = true; in.us_cm[k] = 400; in.us_age_ms[k] = 100; }
        in.us_cm[FOLLOW_US_FRONT] = w.front_cm;
        in.dt_s = dt;

        follow_output_t o;
        follow_logic_step(&p, &s, &in, &o);

        const float v = kv * 0.5f * (o.left_pct + o.right_pct);
        const float omega = kw * (o.left_pct - o.right_pct);
        w.ch = fmodf(w.ch + omega * dt + 360.0f, 360.0f);
        w.cx += v * sinf(w.ch * DEG) * dt;
        w.cy += v * cosf(w.ch * DEG) * dt;
        if (v > r.max_speed_cm_s) r.max_speed_cm_s = v;

        if (d_true < r.min_d) r.min_d = d_true;
        if (o.mode == FOLLOW_MODE_HOLD) { r.hold_ticks++; if (r.first_hold_s < 0) r.first_hold_s = t; }
        if (o.mode == FOLLOW_MODE_ANGLE) r.angle_ticks++;
        if (o.mode == FOLLOW_MODE_SEEK) r.seek_ticks++;
        if (verbose && i % 10 == 0)
            printf("    t=%4.1f d=%5.0f head=%5.1f to_user=%5.1f mode=%-7s L=%4.1f R=%4.1f los=%6.1f clos=%5.1f\n",
                   t, d_true, w.ch, bearing(w.cx, w.cy, w.ux, w.uy), follow_mode_name(o.mode),
                   o.left_pct, o.right_pct, o.los_rate_dps, o.closing_cm_s);
    }
    r.final_d = hypotf(w.ux - w.cx, w.uy - w.cy);
    r.final_head_err = follow_wrap180(bearing(w.cx, w.cy, w.ux, w.uy) - w.ch);
    return r;
}

static world_t base_world(void)
{
    world_t w;
    memset(&w, 0, sizeof(w));
    w.uy = 300.0f;            /* shopper 3 m north of the cart */
    w.phone_ok = true;
    w.az_true_scale = 0.5f;
    w.front_cm = 400.0f;
    return w;
}

int main(void)
{
    srand(1234);
    follow_params_t p;
    follow_logic_default_params(&p);
    const bool verbose = getenv("VERBOSE") != NULL;

    printf("1. wrap180\n");
    CHECK(fabsf(follow_wrap180(190) + 170) < 1e-3f && fabsf(follow_wrap180(-190) - 170) < 1e-3f &&
          fabsf(follow_wrap180(180) - 180) < 1e-3f, "wrap180(190)=-170, (-190)=170, (180)=180");

    printf("2. ANGLE mode, shopper standing 3 m ahead, cart pointing 40 deg off to the right\n");
    { world_t w = base_world(); w.ch = 40.0f;
      result_t r = run(w, p, 20.0f, verbose);
      CHECK(r.angle_ticks > 10, "used ANGLE mode (%d ticks)", r.angle_ticks);
      CHECK(r.first_hold_s > 0 && r.first_hold_s < 12.0f, "reached the target gap after %.1f s", r.first_hold_s);
      CHECK(r.final_d > p.stop_cm && r.final_d < p.target_cm + p.deadband_cm + 10, "final distance %.0f cm", r.final_d);
      CHECK(r.min_d > p.stop_cm - 10, "never closer than %.0f cm", r.min_d); }

    printf("3. ANGLE mode, same start pointing 40 deg off to the LEFT\n");
    { world_t w = base_world(); w.ch = -40.0f + 360.0f;
      result_t r = run(w, p, 20.0f, verbose);
      CHECK(r.first_hold_s > 0 && r.first_hold_s < 12.0f, "reached the target gap after %.1f s", r.first_hold_s);
      CHECK(r.final_d < p.target_cm + p.deadband_cm + 10, "final distance %.0f cm", r.final_d); }

    printf("4. ANGLE mode, shopper walks east at 40 cm/s for 8 s, phone wobbling +/-15 deg in the hand\n");
    { world_t w = base_world(); w.uvx = 40.0f; w.walk_until_s = 8.0f; w.phone_wobble_deg = 15.0f;
      result_t r = run(w, p, 25.0f, verbose);
      CHECK(r.final_d < p.target_cm + p.deadband_cm + 15, "caught up: final distance %.0f cm", r.final_d);
      CHECK(r.min_d > p.stop_cm - 10, "never closer than %.0f cm", r.min_d); }

    printf("5. SEEK mode (phone in a pocket), shopper standing 3 m ahead, cart 30 deg off\n");
    { world_t w = base_world(); w.phone_ok = false; w.ch = 30.0f;
      result_t r = run(w, p, 40.0f, verbose);
      CHECK(r.seek_ticks > 10 && r.angle_ticks == 0, "used SEEK mode only");
      CHECK(r.first_hold_s > 0, "reached the target gap after %.1f s", r.first_hold_s);
      CHECK(r.min_d > p.stop_cm - 10, "never closer than %.0f cm", r.min_d); }

    printf("6. Front obstacle at 30 cm: the cart must not move\n");
    { world_t w = base_world(); w.front_cm = 30.0f;
      result_t r = run(w, p, 5.0f, false);
      CHECK(r.max_speed_cm_s == 0.0f, "max speed %.1f cm/s", r.max_speed_cm_s); }

    printf("7. Shopper already in the gap: HOLD, no motion\n");
    { world_t w = base_world(); w.uy = 100.0f;
      result_t r = run(w, p, 5.0f, false);
      CHECK(r.max_speed_cm_s == 0.0f && r.hold_ticks > 30, "held still (%d HOLD ticks)", r.hold_ticks); }

    printf("8. Rotating the phone alone must not look like the shopper moving (bearing compensation)\n");
    { follow_state_t s; follow_logic_reset(&s);
      float max_rate = 0;
      for (int i = 0; i < 100; ++i) {
          follow_inputs_t in; memset(&in, 0, sizeof(in));
          const float rot = 25.0f * sinf(i * 0.1f);          /* phone turned +/-25 deg */
          in.uwb_valid = true; in.uwb_cm = 300; in.uwb_age_ms = 50;
          in.pose_valid = in.pose_upright = in.az_valid = in.heading_valid = true;
          in.heading_deg = 180.0f + rot;                     /* cart is due south of the shopper */
          in.az_deg = rot * 0.5f;                            /* true az = rot, reported at 0.5 scale */
          for (int k = 0; k < FOLLOW_US_COUNT; ++k) { in.us_valid[k] = true; in.us_cm[k] = 400; }
          in.dt_s = 0.1f;
          follow_output_t o; follow_logic_step(&p, &s, &in, &o);
          if (i > 10 && fabsf(o.los_rate_dps) > max_rate) max_rate = fabsf(o.los_rate_dps);
      }
      CHECK(max_rate < 1.0f, "line-of-sight rate stayed below 1 deg/s (max %.2f)", max_rate); }

    printf("9. UWB stale: stop\n");
    { follow_state_t s; follow_logic_reset(&s); follow_inputs_t in; memset(&in, 0, sizeof(in));
      in.uwb_valid = true; in.uwb_cm = 300; in.uwb_age_ms = 2000; in.dt_s = 0.1f;
      for (int k = 0; k < FOLLOW_US_COUNT; ++k) { in.us_valid[k] = true; in.us_cm[k] = 400; }
      follow_output_t o; follow_logic_step(&p, &s, &in, &o);
      CHECK(o.left_pct == 0 && o.right_pct == 0 && o.reason == FOLLOW_REASON_UWB_STALE, "stopped: %s", follow_reason_name(o.reason)); }

    printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "ALL PASSED", failures, failures == 1 ? "" : "s");
    return failures ? 1 : 0;
}
