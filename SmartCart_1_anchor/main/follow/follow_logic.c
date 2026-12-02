/*
 * follow_logic.c  --  see follow_logic.h. Pure C (math.h only), unit-tested on a PC.
 *
 * Angle convention: compass degrees, clockwise from north. A turn "right" is clockwise.
 */
#include "follow_logic.h"

#include <math.h>
#include <stddef.h>

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

float follow_wrap180(float deg)
{
    float d = fmodf(deg, 360.0f);
    if (d <= -180.0f) d += 360.0f;
    if (d > 180.0f) d -= 360.0f;
    return d;
}

static float wrap360(float deg)
{
    float d = fmodf(deg, 360.0f);
    return d < 0.0f ? d + 360.0f : d;
}

void follow_logic_default_params(follow_params_t *p)
{
    p->target_cm = 100.0f;
    p->deadband_cm = 15.0f;
    p->stop_cm = 60.0f;
    p->lost_cm = 600.0f;
    p->kp_pct_per_cm = 0.25f;
    p->min_drive_pct = 35.0f;
    p->max_drive_pct = 60.0f;
    p->slew_pct_per_s = 80.0f;
    p->uwb_timeout_ms = 600;
    p->pose_timeout_ms = 500;
    p->us_timeout_ms = 600;
    p->front_stop_cm = 40.0f;
    p->side_avoid_cm = 30.0f;
    p->avoid_turn_pct = 20.0f;
    p->az_valid_deg = 60.0f;
    p->az_scale = 0.5f;
    p->nav_gain = 1.0f;
    p->los_filter_s = 0.4f;
    p->seek_max_drive_pct = 45.0f;
    p->seek_dither_pct = 20.0f;
    p->seek_period_s = 6.0f;
    p->seek_gain = 1.0f;
    p->seek_grad_tau_s = 2.0f;
    p->max_turn_pct = 30.0f;
}

void follow_logic_reset(follow_state_t *s)
{
    s->have_bearing = false;
    s->bearing_deg = 0.0f;
    s->los_rate_dps = 0.0f;
    s->have_dist = false;
    s->dist_f_cm = 0.0f;
    s->closing_cm_s = 0.0f;
    s->seek_t_s = 0.0f;
    s->seek_c_mean = 0.0f;
    s->seek_grad = 0.0f;
    s->left_pct = 0.0f;
    s->right_pct = 0.0f;
}

static void seek_period_reset(follow_state_t *s)
{
    s->seek_t_s = 0.0f;
    s->seek_c_mean = s->closing_cm_s;
    s->seek_grad = 0.0f;
}

static void stop_output(follow_state_t *s, follow_output_t *out, follow_mode_t mode,
                        follow_reason_t reason)
{
    s->left_pct = 0.0f;           /* stopping is never slew-limited */
    s->right_pct = 0.0f;
    seek_period_reset(s);         /* a stop invalidates the closing-speed comparison */
    out->left_pct = 0.0f;
    out->right_pct = 0.0f;
    out->speed_pct = 0.0f;
    out->turn_pct = 0.0f;
    out->mode = mode;
    out->reason = reason;
}

void follow_logic_step(const follow_params_t *p, follow_state_t *s,
                       const follow_inputs_t *in, follow_output_t *out)
{
    const float dt = clampf(in->dt_s, 0.01f, 0.5f);

    /* ---- 1. distance filter and closing speed ---------------------------------------------- */
    const bool uwb_fresh = in->uwb_valid && in->uwb_age_ms <= p->uwb_timeout_ms;
    if (uwb_fresh) {
        if (!s->have_dist) {
            s->dist_f_cm = in->uwb_cm;
            s->closing_cm_s = 0.0f;
            s->have_dist = true;
        } else {
            const float a = dt / (0.3f + dt);
            const float prev = s->dist_f_cm;
            s->dist_f_cm += a * (in->uwb_cm - s->dist_f_cm);
            const float closing = -(s->dist_f_cm - prev) / dt;
            const float b = dt / (0.5f + dt);
            s->closing_cm_s += b * (closing - s->closing_cm_s);
        }
    } else {
        s->have_dist = false;
    }

    /* ---- 2. phone bearing and line-of-sight rate ------------------------------------------- */
    const bool angle_usable = in->pose_valid && in->pose_age_ms <= p->pose_timeout_ms &&
                              in->pose_upright && in->az_valid && in->heading_valid &&
                              fabsf(in->az_deg) <= p->az_valid_deg && p->az_scale > 0.05f;
    if (angle_usable) {
        const float raw = wrap360(in->heading_deg - in->az_deg / p->az_scale);
        if (!s->have_bearing) {
            s->bearing_deg = raw;
            s->los_rate_dps = 0.0f;
            s->have_bearing = true;
        } else {
            const float a = dt / (p->los_filter_s + dt);
            const float step = a * follow_wrap180(raw - s->bearing_deg);
            s->bearing_deg = wrap360(s->bearing_deg + step);
            s->los_rate_dps += a * (step / dt - s->los_rate_dps);
        }
    } else {
        s->have_bearing = false;    /* never differentiate across a gap */
        s->los_rate_dps = 0.0f;
    }

    out->bearing_deg = s->have_bearing ? s->bearing_deg : NAN;
    out->los_rate_dps = s->los_rate_dps;
    out->closing_cm_s = s->closing_cm_s;

    /* ---- 3. safety rules (order = priority) ------------------------------------------------ */
    if (!uwb_fresh) {
        stop_output(s, out, FOLLOW_MODE_STOPPED, FOLLOW_REASON_UWB_STALE);
        return;
    }
    const bool front_known = in->us_valid[FOLLOW_US_FRONT] &&
                             in->us_age_ms[FOLLOW_US_FRONT] <= p->us_timeout_ms;
    if (!front_known) {
        stop_output(s, out, FOLLOW_MODE_STOPPED, FOLLOW_REASON_FRONT_UNKNOWN);
        return;
    }
    if (in->us_cm[FOLLOW_US_FRONT] < p->front_stop_cm) {
        stop_output(s, out, FOLLOW_MODE_STOPPED, FOLLOW_REASON_FRONT_OBSTACLE);
        return;
    }
    const float d = s->dist_f_cm;
    if (d < p->stop_cm) {
        stop_output(s, out, FOLLOW_MODE_STOPPED, FOLLOW_REASON_TOO_CLOSE);
        return;
    }
    if (d > p->lost_cm) {
        stop_output(s, out, FOLLOW_MODE_STOPPED, FOLLOW_REASON_LOST);
        return;
    }
    const float err = d - p->target_cm;
    if (err <= p->deadband_cm) {
        stop_output(s, out, FOLLOW_MODE_HOLD, FOLLOW_REASON_IN_GAP);
        return;
    }

    /* ---- 4. forward speed ------------------------------------------------------------------ */
    float speed = clampf(p->min_drive_pct + p->kp_pct_per_cm * (err - p->deadband_cm),
                         p->min_drive_pct, p->max_drive_pct);
    if (!(angle_usable && s->have_bearing)) {
        speed = fminf(speed, fmaxf(p->seek_max_drive_pct, p->min_drive_pct));
    }

    /* ---- 5. steering ----------------------------------------------------------------------- */
    float turn;
    if (angle_usable && s->have_bearing) {
        out->mode = FOLLOW_MODE_ANGLE;
        /* The cart->shopper line of sight is bearing + 180, so it rotates at the same rate.
         * Clockwise rotation (positive) means the shopper is drifting to the cart's right. */
        turn = p->nav_gain * s->los_rate_dps;
        seek_period_reset(s);
    } else {
        out->mode = FOLLOW_MODE_SEEK;
        /* Weave: turn = A sin(wt). The heading offset it creates is proportional to
         * -cos(wt) (its integral). Closing speed above its mean while that offset is positive
         * (to the right) means "right is better". The correlation is averaged and used as a
         * steady turn command; at the best heading the correlation, and the turn, go to zero. */
        const float w = 6.2831853f / p->seek_period_s;
        s->seek_t_s += dt;
        const float dither = p->seek_dither_pct * sinf(w * s->seek_t_s);
        const float offset = -cosf(w * s->seek_t_s);                    /* unit heading offset */
        const float am = dt / (p->seek_period_s + dt);
        s->seek_c_mean += am * (s->closing_cm_s - s->seek_c_mean);
        const float ag = dt / (p->seek_grad_tau_s + dt);
        s->seek_grad += ag * ((s->closing_cm_s - s->seek_c_mean) * offset - s->seek_grad);
        turn = p->seek_gain * s->seek_grad + dither;
    }

    /* ---- 6. side obstacles ----------------------------------------------------------------- */
    if (in->us_valid[FOLLOW_US_LEFT] && in->us_age_ms[FOLLOW_US_LEFT] <= p->us_timeout_ms &&
        in->us_cm[FOLLOW_US_LEFT] < p->side_avoid_cm) {
        turn += p->avoid_turn_pct;      /* obstacle on the left: steer right */
    }
    if (in->us_valid[FOLLOW_US_RIGHT] && in->us_age_ms[FOLLOW_US_RIGHT] <= p->us_timeout_ms &&
        in->us_cm[FOLLOW_US_RIGHT] < p->side_avoid_cm) {
        turn -= p->avoid_turn_pct;      /* obstacle on the right: steer left */
    }
    turn = clampf(turn, -p->max_turn_pct, p->max_turn_pct);

    /* ---- 7. wheels, slew limit on increases only ------------------------------------------- */
    const float want_l = clampf(speed + turn * 0.5f, 0.0f, 100.0f);
    const float want_r = clampf(speed - turn * 0.5f, 0.0f, 100.0f);
    const float up = p->slew_pct_per_s * dt;
    s->left_pct = want_l > s->left_pct ? fminf(want_l, s->left_pct + up) : want_l;
    s->right_pct = want_r > s->right_pct ? fminf(want_r, s->right_pct + up) : want_r;

    out->left_pct = s->left_pct;
    out->right_pct = s->right_pct;
    out->speed_pct = speed;
    out->turn_pct = turn;
    out->reason = FOLLOW_REASON_OK;
}

const char *follow_mode_name(follow_mode_t m)
{
    switch (m) {
    case FOLLOW_MODE_STOPPED: return "STOPPED";
    case FOLLOW_MODE_HOLD:    return "HOLD";
    case FOLLOW_MODE_ANGLE:   return "ANGLE";
    case FOLLOW_MODE_SEEK:    return "SEEK";
    default:                  return "?";
    }
}

const char *follow_reason_name(follow_reason_t r)
{
    switch (r) {
    case FOLLOW_REASON_OK:             return "ok";
    case FOLLOW_REASON_UWB_STALE:      return "no fresh UWB distance";
    case FOLLOW_REASON_TOO_CLOSE:      return "shopper too close";
    case FOLLOW_REASON_LOST:           return "shopper too far (lost)";
    case FOLLOW_REASON_FRONT_OBSTACLE: return "obstacle in front";
    case FOLLOW_REASON_FRONT_UNKNOWN:  return "front sensor not reporting";
    case FOLLOW_REASON_IN_GAP:         return "in target gap";
    default:                           return "?";
    }
}
