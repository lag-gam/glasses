#include "app.h"
#include "config.h"
#include "proto.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define AUTO_NEUTRAL_SAMPLES 50      /* 0.5 s at boot */

/* Tones */
#define TONE_CLICK      3000
#define TONE_RCLICK     2400
#define TONE_DRAG_ON    1800
#define TONE_DRAG_OFF   1200
#define TONE_MODE       2000
#define TONE_PAUSE       800
#define TONE_ARM        2600
#define TONE_CAL_STEP   2000
#define TONE_CAL_CLOSE  1000
#define TONE_CAL_OK     2800
#define TONE_CAL_FAIL    400

static void say(app_t *a, const char *m)
{
    if (a->io->log)
        a->io->log(m);
}

static int after(uint32_t now, uint32_t t) { return (int32_t)(now - t) >= 0; }

static void send_buttons(app_t *a, uint8_t buttons)
{
    if (buttons != a->buttons) {
        a->buttons = buttons;
        a->io->send_mouse(buttons, 0, 0, 0, 0);
    }
}

static void stop_drag(app_t *a)
{
    if (a->dragging) {
        a->dragging = 0;
        send_buttons(a, (uint8_t)(a->buttons & ~MOUSE_BTN_LEFT));
    }
}

static void release_all(app_t *a)
{
    a->dragging = 0;
    a->left_release_ms = 0;
    a->right_release_ms = 0;
    send_buttons(a, 0);
    head_clear_motion(&a->head);
}

static void cal_clear(cal_accum_t *c) { memset(c, 0, sizeof(*c)); }

void app_init(app_t *a, const app_io_t *io)
{
    memset(a, 0, sizeof(*a));
    a->io = io;
    eye_init(&a->eye);
    head_init(&a->head);
    a->gate = GATE_ARMED;
    cal_clear(&a->cal_open);
}

const char *app_gate_name(gate_t g)
{
    switch (g) {
    case GATE_ARMED:       return "armed";
    case GATE_PAUSED:      return "paused";
    case GATE_CALIBRATING: return "calibrating";
    }
    return "?";
}

/* ---------- commands ---------- */

void app_toggle_pause(app_t *a, uint32_t now)
{
    (void)now;
    if (a->gate == GATE_CALIBRATING)
        return;
    if (a->gate == GATE_ARMED) {
        a->gate = GATE_PAUSED;
        release_all(a);
        a->io->beep(TONE_PAUSE, 150);
        say(a, "paused");
    } else {
        a->gate = GATE_ARMED;
        eye_reset_episode(&a->eye);
        head_clear_motion(&a->head);
        a->io->beep(TONE_ARM, 80);
        say(a, "armed");
    }
}

static void begin_calibration(app_t *a, uint32_t now, int stepped)
{
    release_all(a);
    a->gate = GATE_CALIBRATING;
    a->cal_stepped = (uint8_t)stepped;
    a->cal_phase = stepped ? CAL_WAIT_OPEN : CAL_OPEN;
    a->cal_phase_start_ms = now;
    cal_clear(&a->cal_open);
    cal_clear(&a->cal_closed);
    a->io->beep(TONE_CAL_STEP, 120);
}

void app_start_calibration(app_t *a, uint32_t now)
{
    begin_calibration(a, now, 0);
    say(a, "cal: eyes open, look straight ahead");
}

/* Key-driven calibration, one press per step:
 *   1st press: start; keep eyes open and look ahead
 *   2nd press: measure open for CAL_STEP_SAMPLE_MS (beep when done)
 *   3rd press: close both eyes, then press; measure closed (beep when done) */
void app_cal_step(app_t *a, uint32_t now)
{
    if (a->gate != GATE_CALIBRATING) {
        begin_calibration(a, now, 1);
        say(a, "cal: eyes OPEN, look straight ahead, press SPACE");
        return;
    }
    if (!a->cal_stepped)
        return;
    if (a->cal_phase == CAL_WAIT_OPEN) {
        a->cal_phase = CAL_OPEN;
        a->cal_phase_start_ms = now;
        say(a, "cal: measuring open...");
    } else if (a->cal_phase == CAL_WAIT_CLOSED) {
        a->cal_phase = CAL_CLOSED;
        a->cal_phase_start_ms = now;
        say(a, "cal: measuring closed, keep them shut until the beep...");
    }
    /* presses while measuring are ignored */
}

void app_cal_cancel(app_t *a, uint32_t now)
{
    (void)now;
    if (a->gate != GATE_CALIBRATING)
        return;
    a->gate = GATE_ARMED;
    a->cal_stepped = 0;
    eye_reset_episode(&a->eye);
    a->io->beep(TONE_CAL_FAIL, 200);
    say(a, "cal: cancelled, kept old calibration");
}

static float cal_mean(const cal_accum_t *c, int ch)
{
    return c->n_eye ? c->sum_eye[ch] / (float)c->n_eye : 0.0f;
}

static float cal_std(const cal_accum_t *c, int ch)
{
    if (c->n_eye < 2)
        return 0.0f;
    float m = cal_mean(c, ch);
    float v = c->sum_sq_eye[ch] / (float)c->n_eye - m * m;
    return v > 0.0f ? sqrtf(v) : 0.0f;
}

/* Smallest open/closed gap we trust for one eye: a fixed floor, or
 * EYE_MIN_SNR times the larger of its open and closed noise. */
static float cal_needed_gap(const cal_accum_t *o, const cal_accum_t *c, int ch)
{
    float n = fmaxf(cal_std(o, ch), cal_std(c, ch));
    return fmaxf((float)EYE_MIN_SPAN_COUNTS, EYE_MIN_SNR * n);
}

static void finish_calibration(app_t *a)
{
    cal_accum_t *o = &a->cal_open, *c = &a->cal_closed;
    int have = o->n_eye > 0 && c->n_eye > 0;
    int pass[2] = { 0, 0 };
    float open[2], closed[2], gap[2], need[2];

    for (int ch = 0; ch < 2; ch++) {
        open[ch]   = cal_mean(o, ch);
        closed[ch] = cal_mean(c, ch);
        gap[ch]    = open[ch] - closed[ch];
        need[ch]   = cal_needed_gap(o, c, ch);
        pass[ch]   = have && fabsf(gap[ch]) >= need[ch];
    }

    int ok = have && o->n_imu > 0 && pass[EYE_L] && pass[EYE_R];
    if (ok) {
        eye_t trial = a->eye;      /* only commit if both eyes pass */
        ok = eye_set_levels(&trial, EYE_L, open[EYE_L], closed[EYE_L]) &&
             eye_set_levels(&trial, EYE_R, open[EYE_R], closed[EYE_R]);
        if (ok)
            a->eye = trial;
    }

    if (o->n_imu > 0) {
        float acc[3], bias[3];
        for (int i = 0; i < 3; i++) {
            acc[i]  = o->sum_acc[i] / (float)o->n_imu;
            bias[i] = o->sum_gyr[i] / (float)o->n_imu;
        }
        head_set_neutral(&a->head, head_accel_pitch(acc), head_accel_roll(acc), bias);
    }

    if (have) {
        char m[128];
        for (int ch = 0; ch < 2; ch++) {
            snprintf(m, sizeof m, "cal: %s open=%d closed=%d gap=%d noise=%d need=%d  %s",
                     ch == EYE_L ? "L" : "R", (int)open[ch], (int)closed[ch], (int)gap[ch],
                     (int)fmaxf(cal_std(o, ch), cal_std(c, ch)), (int)need[ch],
                     pass[ch] ? "ok" : "TOO SMALL");
            say(a, m);
            const char *eye = ch == EYE_L ? "L" : "R";
            if (open[ch] < EYE_PINNED_LOW && closed[ch] < EYE_PINNED_LOW) {
                snprintf(m, sizeof m, "cal: %s reads near 0 open and closed: sensor is touching skin or too close, back it off", eye);
                say(a, m);
            } else if (open[ch] > EYE_PINNED_HIGH && closed[ch] > EYE_PINNED_HIGH) {
                snprintf(m, sizeof m, "cal: %s reads near max open and closed: sensor sees nothing, aim it closer at the eye", eye);
                say(a, m);
            }
        }
    }

    eye_reset_episode(&a->eye);
    a->gate = ok ? GATE_ARMED : GATE_PAUSED;    /* don't click on levels that just failed */
    a->cal_stepped = 0;
    if (ok) {
        a->calibrated = 1;
        a->io->beep(TONE_CAL_OK, 250);
        say(a, "cal: done");
    } else {
        a->io->beep(TONE_CAL_FAIL, 700);
        if (!pass[EYE_L] && !pass[EYE_R])
            say(a, "cal: neither eye changed enough, kept old eye calibration");
        else
            say(a, pass[EYE_L] ? "cal: RIGHT eye changed too little, kept old eye calibration"
                               : "cal: LEFT eye changed too little, kept old eye calibration");
        say(a, "cal: paused so nothing clicks; press p to arm with the old calibration");
    }
}

/* ---------- inputs ---------- */

void app_on_link(app_t *a, int linked, uint32_t now)
{
    a->linked = (uint8_t)(linked != 0);
    a->last_link_ms = now;
}

void app_on_button(app_t *a, int pressed, uint32_t now)
{
    if (pressed && !a->btn_down) {
        a->btn_down = 1;
        a->btn_down_ms = now;
        a->btn_hold_fired = 0;
    } else if (!pressed && a->btn_down) {
        a->btn_down = 0;
        if (!a->btn_hold_fired)
            app_toggle_pause(a, now);   /* short press */
    }
}

void app_on_imu(app_t *a, const imu_sample_t *s, uint32_t now)
{
    float dt = 1.0f / (float)IMU_RATE_HZ;
    if (a->last_imu_ms) {
        uint32_t d = now - a->last_imu_ms;
        if (d > 0 && d < 100)
            dt = (float)d / 1000.0f;
    }
    a->last_imu_ms = now;

    head_event_t ev = head_update(&a->head, s, dt, now);

    /* Boot: take the first half second as neutral until the user calibrates. */
    if (!a->calibrated && a->cal_open.n_imu < AUTO_NEUTRAL_SAMPLES && a->gate != GATE_CALIBRATING) {
        float acc[3], gyr[3];
        head_map(s, acc, gyr);
        for (int i = 0; i < 3; i++) {
            a->cal_open.sum_acc[i] += acc[i];
            a->cal_open.sum_gyr[i] += gyr[i];
        }
        if (++a->cal_open.n_imu == AUTO_NEUTRAL_SAMPLES) {
            float am[3], gm[3];
            for (int i = 0; i < 3; i++) {
                am[i] = a->cal_open.sum_acc[i] / AUTO_NEUTRAL_SAMPLES;
                gm[i] = a->cal_open.sum_gyr[i] / AUTO_NEUTRAL_SAMPLES;
            }
            head_set_neutral(&a->head, head_accel_pitch(am), head_accel_roll(am), gm);
            say(a, "boot neutral pose set (hold button to calibrate)");
        }
        return;
    }

    if (a->gate == GATE_CALIBRATING) {
        if (a->cal_phase == CAL_OPEN && after(now, a->cal_phase_start_ms + CAL_SETTLE_MS)) {
            float acc[3], gyr[3];
            head_map(s, acc, gyr);
            for (int i = 0; i < 3; i++) {
                a->cal_open.sum_acc[i] += acc[i];
                a->cal_open.sum_gyr[i] += gyr[i];
            }
            a->cal_open.n_imu++;
        }
        return;
    }

    if (ev == HEAD_EV_SHAKE) {
#if ENABLE_SHAKE_PAUSE
        app_toggle_pause(a, now);
#endif
        return;
    }

    if (a->gate != GATE_ARMED)
        return;

    if (ev == HEAD_EV_DOUBLE_NOD) {
#if !ENABLE_SCROLL_MODE
        return;
#endif
        a->scroll_mode ^= 1u;
        head_clear_motion(&a->head);
        a->io->beep(TONE_MODE, a->scroll_mode ? 200 : 80);
        say(a, a->scroll_mode ? "scroll mode" : "cursor mode");
        return;
    }

#if !ENABLE_CURSOR
    head_clear_motion(&a->head);
    return;
#endif
    int8_t dx, dy, wheel, pan;
    int hold = head_gesture_busy(&a->head, now);
#if CURSOR_HOLD_DURING_WINK
    hold = hold || eye_any_closed(&a->eye);
#endif
    if (hold) {
        head_clear_motion(&a->head);
        return;
    }
    head_motion(&a->head, dt, a->scroll_mode, &dx, &dy, &wheel, &pan);
    if (dx || dy || wheel || pan)
        a->io->send_mouse(a->buttons, dx, dy, wheel, pan);
}

/* One line per eye episode, so a test can see what was detected and why a
 * gesture missed: "eye: wink L 240ms peak L=95 R=32". */
static void log_eye(app_t *a, eye_event_t ev)
{
    static const char *names[] = { "", "wink L", "wink R", "both held", "blink" };
    eye_t *e = &a->eye;
    char m[96];
    if (ev != EYE_EV_NONE)
        snprintf(m, sizeof m, "eye: %s", names[ev]);
    else if (e->miss != EYE_MISS_NONE)
        snprintf(m, sizeof m, "eye: miss, %s", eye_miss_name(e->miss));
    else
        return;
    e->miss = EYE_MISS_NONE;
    size_t n = strlen(m);
    snprintf(m + n, sizeof m - n, " %lums peak L=%d R=%d", (unsigned long)e->ep_ms,
             (int)(e->peak[EYE_L] * 100.0f), (int)(e->peak[EYE_R] * 100.0f));
    say(a, m);
}

void app_on_eyes(app_t *a, uint16_t left, uint16_t right, uint32_t now)
{
    a->raw_eye[EYE_L] = left;
    a->raw_eye[EYE_R] = right;

    if (a->gate == GATE_CALIBRATING) {
        int measuring = a->cal_phase == CAL_OPEN || a->cal_phase == CAL_CLOSED;
        if (measuring && after(now, a->cal_phase_start_ms + CAL_SETTLE_MS)) {
            cal_accum_t *c = a->cal_phase == CAL_OPEN ? &a->cal_open : &a->cal_closed;
            c->sum_eye[EYE_L] += left;
            c->sum_eye[EYE_R] += right;
            c->sum_sq_eye[EYE_L] += (float)left * (float)left;
            c->sum_sq_eye[EYE_R] += (float)right * (float)right;
            c->n_eye++;
        }
        return;
    }

    eye_event_t ev = eye_process(&a->eye, left, right, now);
    log_eye(a, ev);
    if (a->gate != GATE_ARMED || ev == EYE_EV_NONE || ev == EYE_EV_BLINK)
        return;

    switch (ev) {
    case EYE_EV_WINK_LEFT:
        if (a->dragging) {               /* a left wink also ends a drag */
            stop_drag(a);
            a->io->beep(TONE_DRAG_OFF, 120);
            say(a, "drag released (wink)");
            break;
        }
        send_buttons(a, a->buttons | MOUSE_BTN_LEFT);
        a->left_release_ms = now + CLICK_PRESS_MS;
        a->io->beep(TONE_CLICK, 40);
        say(a, "left click");
        break;
    case EYE_EV_WINK_RIGHT:
        send_buttons(a, a->buttons | MOUSE_BTN_RIGHT);
        a->right_release_ms = now + CLICK_PRESS_MS;
        a->io->beep(TONE_RCLICK, 40);
        say(a, "right click");
        break;
    case EYE_EV_BOTH_HOLD:
#if !ENABLE_DRAG
        break;
#endif
        if (a->dragging) {
            stop_drag(a);
            a->io->beep(TONE_DRAG_OFF, 120);
            say(a, "drag released");
        } else {
            a->dragging = 1;
            a->left_release_ms = 0;
            send_buttons(a, a->buttons | MOUSE_BTN_LEFT);
            a->io->beep(TONE_DRAG_ON, 120);
            say(a, "drag held");
        }
        break;
    default:
        break;
    }
}

/* ---------- periodic ---------- */

static void update_led(app_t *a, uint32_t now)
{
    uint16_t r = 0, g = 0, b = 0;
    if (!a->linked) {
        if ((now / 1000u) % 2u == 0)          /* slow blink, 1 s on / 1 s off */
            b = LED_B_MAX;
    } else if (a->gate == GATE_CALIBRATING) {
        if ((now / 150u) % 2u == 0) {
            r = LED_R_MAX;
            g = LED_G_MAX / 2;
        }
    } else if (a->gate == GATE_PAUSED) {
        r = LED_R_MAX;
    } else if (a->scroll_mode) {
        g = LED_G_MAX;
        b = LED_B_MAX;
    } else {
        g = LED_G_MAX;
    }
    a->io->set_led(r, g, b);
}

void app_tick(app_t *a, uint32_t now)
{
    /* click releases */
    if (a->left_release_ms && after(now, a->left_release_ms)) {
        a->left_release_ms = 0;
        if (!a->dragging)
            send_buttons(a, (uint8_t)(a->buttons & ~MOUSE_BTN_LEFT));
    }
    if (a->right_release_ms && after(now, a->right_release_ms)) {
        a->right_release_ms = 0;
        send_buttons(a, (uint8_t)(a->buttons & ~MOUSE_BTN_RIGHT));
    }

    /* button hold -> calibrate */
    if (a->btn_down && !a->btn_hold_fired && after(now, a->btn_down_ms + BUTTON_HOLD_MS)) {
        a->btn_hold_fired = 1;
        app_start_calibration(a, now);
    }

    /* calibration phases */
    if (a->gate == GATE_CALIBRATING && a->cal_stepped) {
        uint32_t measure_ms = CAL_SETTLE_MS + CAL_STEP_SAMPLE_MS;
        int waiting = a->cal_phase == CAL_WAIT_OPEN || a->cal_phase == CAL_WAIT_CLOSED;
        if (waiting && after(now, a->cal_phase_start_ms + CAL_STEP_TIMEOUT_MS)) {
            app_cal_cancel(a, now);
        } else if (a->cal_phase == CAL_OPEN && after(now, a->cal_phase_start_ms + measure_ms)) {
            char m[96];
            snprintf(m, sizeof m, "cal: open measured  L=%d (noise %d)  R=%d (noise %d)",
                     (int)cal_mean(&a->cal_open, EYE_L), (int)cal_std(&a->cal_open, EYE_L),
                     (int)cal_mean(&a->cal_open, EYE_R), (int)cal_std(&a->cal_open, EYE_R));
            say(a, m);
            a->cal_phase = CAL_WAIT_CLOSED;
            a->cal_phase_start_ms = now;
            a->io->beep(TONE_CAL_CLOSE, 300);
            say(a, "cal: now CLOSE both eyes and press SPACE (open them at the next beep)");
        } else if (a->cal_phase == CAL_CLOSED && after(now, a->cal_phase_start_ms + measure_ms)) {
            finish_calibration(a);
        }
    } else if (a->gate == GATE_CALIBRATING) {
        if (a->cal_phase == CAL_OPEN && after(now, a->cal_phase_start_ms + CAL_OPEN_MS)) {
            a->cal_phase = CAL_CLOSED;
            a->cal_phase_start_ms = now;
            a->io->beep(TONE_CAL_CLOSE, 300);
            say(a, "cal: close both eyes");
        } else if (a->cal_phase == CAL_CLOSED && after(now, a->cal_phase_start_ms + CAL_CLOSED_MS)) {
            finish_calibration(a);
        }
    }

    /* link timeout */
    if (a->linked && (now - a->last_link_ms) > LINK_TIMEOUT_MS)
        a->linked = 0;

    update_led(a, now);
}
