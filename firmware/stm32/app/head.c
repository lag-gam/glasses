#include "head.h"
#include "config.h"

#include <math.h>
#include <string.h>

#define RAD2DEG 57.29578f

static const int   map_idx[3]  = { AXIS_FWD_IDX,  AXIS_LEFT_IDX,  AXIS_UP_IDX  };
static const float map_sign[3] = { AXIS_FWD_SIGN, AXIS_LEFT_SIGN, AXIS_UP_SIGN };

void head_init(head_t *h)
{
    memset(h, 0, sizeof(*h));
}

int head_axis_mapping_ok(void)
{
    /* Each sensor axis used once, and the signed permutation has det +1,
     * otherwise gyro and accel would disagree about rotation direction. */
    float m[3][3] = { { 0 } };
    for (int r = 0; r < 3; r++) {
        if (map_idx[r] < 0 || map_idx[r] > 2)
            return 0;
        m[r][map_idx[r]] = map_sign[r];
    }
    float det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
              - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
              + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    return det > 0.5f;
}

void head_map(const imu_sample_t *s, float acc[3], float gyr[3])
{
    for (int i = 0; i < 3; i++) {
        acc[i] = map_sign[i] * s->acc[map_idx[i]];
        gyr[i] = map_sign[i] * s->gyr[map_idx[i]];
    }
}

float head_accel_pitch(const float a[3]) { return atan2f(-a[0], a[2]) * RAD2DEG; }
float head_accel_roll(const float a[3])  { return atan2f(a[1], a[2]) * RAD2DEG; }

float head_rel_pitch(const head_t *h) { return h->pitch - h->neutral_pitch; }
float head_rel_roll(const head_t *h)  { return h->roll - h->neutral_roll; }

void head_set_neutral(head_t *h, float pitch_deg, float roll_deg, const float bias[3])
{
    h->neutral_pitch = pitch_deg;
    h->neutral_roll = roll_deg;
    for (int i = 0; i < 3; i++)
        h->gyro_bias[i] = bias[i];
    h->pitch = pitch_deg;
    h->roll = roll_deg;
    head_clear_motion(h);
}

void head_clear_motion(head_t *h)
{
    h->acc_x = h->acc_y = h->acc_wheel = h->acc_pan = 0.0f;
}

/* ---------- swing detector ---------- */

static void swing_push(swing_t *w, int8_t sign, uint32_t now)
{
    for (int i = 3; i > 0; i--) {
        w->sign[i] = w->sign[i - 1];
        w->t[i] = w->t[i - 1];
    }
    w->sign[0] = sign;
    w->t[0] = now;
    if (w->n < 4)
        w->n++;
}

/* Returns 1 when a new swing starts. */
static int swing_update(swing_t *w, float rate, uint32_t now)
{
    float mag = fabsf(rate);
    int8_t sign = rate > 0 ? 1 : -1;

    if (w->active == 0) {
        if (mag > SWING_THRESH_DPS) {
            w->active = sign;
            swing_push(w, sign, now);
            return 1;
        }
    } else if (sign != w->active && mag > SWING_THRESH_DPS) {
        w->active = sign;                    /* fast reversal */
        swing_push(w, sign, now);
        return 1;
    } else if (mag < SWING_RELEASE_DPS) {
        w->active = 0;
    }
    return 0;
}

static int alternating(const swing_t *w, int count)
{
    if (w->n < count)
        return 0;
    for (int i = 1; i < count; i++)
        if (w->sign[i] == w->sign[i - 1])
            return 0;
    return 1;
}

static void swing_clear(swing_t *w)
{
    w->n = 0;
}

/* ---------- main update ---------- */

head_event_t head_update(head_t *h, const imu_sample_t *s, float dt, uint32_t now)
{
    float gyr[3];
    head_map(s, h->acc_head, gyr);
    for (int i = 0; i < 3; i++)
        h->rate[i] = gyr[i] - h->gyro_bias[i];

    float ap = head_accel_pitch(h->acc_head);
    float ar = head_accel_roll(h->acc_head);

    if (!h->init) {
        h->pitch = ap;
        h->roll = ar;
        h->init = 1;
    } else {
        const float a = TILT_FILTER_ALPHA;
        h->pitch = a * (h->pitch + h->rate[1] * dt) + (1.0f - a) * ap;
        h->roll  = a * (h->roll  + h->rate[0] * dt) + (1.0f - a) * ar;
    }

    int new_nod = swing_update(&h->nod, h->rate[1], now);
    int new_shake = swing_update(&h->shake, h->rate[2], now);
    if (h->nod.active || h->shake.active)
        h->last_swing_ms = now;

    if ((int32_t)(now - h->cooldown_until_ms) < 0) {
        swing_clear(&h->nod);
        swing_clear(&h->shake);
        return HEAD_EV_NONE;
    }

    if (new_shake && alternating(&h->shake, SHAKE_SWINGS) &&
        h->shake.t[0] - h->shake.t[SHAKE_SWINGS - 1] <= SHAKE_WINDOW_MS) {
        swing_clear(&h->nod);
        swing_clear(&h->shake);
        h->cooldown_until_ms = now + GESTURE_COOLDOWN_MS;
        return HEAD_EV_SHAKE;
    }

    if (new_nod && alternating(&h->nod, 4) &&
        h->nod.t[0] - h->nod.t[3] <= DOUBLE_NOD_WINDOW_MS &&
        h->nod.t[2] - h->nod.t[3] <= NOD_PAIR_MS &&
        h->nod.t[0] - h->nod.t[1] <= NOD_PAIR_MS) {
        swing_clear(&h->nod);
        swing_clear(&h->shake);
        h->cooldown_until_ms = now + GESTURE_COOLDOWN_MS;
        return HEAD_EV_DOUBLE_NOD;
    }

    return HEAD_EV_NONE;
}

int head_gesture_busy(const head_t *h, uint32_t now)
{
    if (h->nod.active || h->shake.active)
        return 1;
    if (h->last_swing_ms && (now - h->last_swing_ms) < CURSOR_HOLD_AFTER_GESTURE_MS)
        return 1;
    return (int32_t)(now - h->cooldown_until_ms) < 0;
}

/* ---------- tilt -> motion ---------- */

/* Signed speed fraction 0..1 for a tilt angle. */
static float speed_curve(float deg)
{
    float m = fabsf(deg) - TILT_DEADZONE_DEG;
    if (m <= 0.0f)
        return 0.0f;
    float n = m / (TILT_MAX_DEG - TILT_DEADZONE_DEG);
    if (n > 1.0f)
        n = 1.0f;
    n = powf(n, CURSOR_CURVE_EXP);
    return deg < 0 ? -n : n;
}

static int8_t take(float *acc, float add)
{
    *acc += add;
    float whole = truncf(*acc);
    if (whole > 127.0f)  whole = 127.0f;
    if (whole < -127.0f) whole = -127.0f;
    *acc -= whole;
    return (int8_t)whole;
}

void head_motion(head_t *h, float dt, int scroll_mode,
                 int8_t *dx, int8_t *dy, int8_t *wheel, int8_t *pan)
{
    float sp = speed_curve(head_rel_pitch(h));   /* chin down  -> + */
    float sr = speed_curve(head_rel_roll(h));    /* right ear down -> + */

    *dx = *dy = *wheel = *pan = 0;
    if (!scroll_mode) {
        *dx = take(&h->acc_x, sr * CURSOR_MAX_PX_PER_S * dt);
        *dy = take(&h->acc_y, sp * CURSOR_MAX_PX_PER_S * dt);
        h->acc_wheel = h->acc_pan = 0.0f;
    } else {
        /* HID wheel + is scroll up, so chin down (sp > 0) scrolls down. */
        *wheel = take(&h->acc_wheel, -sp * SCROLL_MAX_NOTCH_PER_S * dt);
        *pan   = take(&h->acc_pan,    sr * SCROLL_MAX_NOTCH_PER_S * dt);
        h->acc_x = h->acc_y = 0.0f;
    }
}
