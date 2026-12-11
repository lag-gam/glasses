#include "app.h"
#include "config.h"
#include "proto.h"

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
#define TONE_CENTER 2200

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
    a->reclick_ms=0;
    a->lhold=a->ldrag=0;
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
    a->opt=0;
    a->ptr=PTR_MODE;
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

void app_recenter(app_t *a)
{
    if(a->gate!=GATE_ARMED)return;
    head_recenter(&a->head);
    a->io->beep(TONE_CENTER,60);
    say(a,"recentered");
}
void app_learn_axis(app_t *a,uint32_t now)
{
    if(a->gate!=GATE_ARMED)return;
    head_learn_start(&a->head,now);
    a->io->beep(TONE_CAL_STEP,120);
    say(a,"axis: look up once, now");
}
void app_start_calibration(app_t *a, uint32_t now)
{
    release_all(a);
    a->gate = GATE_CALIBRATING;
    a->cal_phase = CAL_OPEN;
    a->cal_phase_start_ms = now;
    cal_clear(&a->cal_open);
    cal_clear(&a->cal_closed);
    a->io->beep(TONE_CAL_STEP, 120);
    say(a, "cal: eyes open, look straight ahead");
}

static void finish_calibration(app_t *a)
{
    cal_accum_t *o = &a->cal_open, *c = &a->cal_closed;
    int ok = o->n_eye > 0 && c->n_eye > 0 && o->n_imu > 0;
    float open_l = 0, open_r = 0, closed_l = 0, closed_r = 0;

    if (ok) {
        open_l   = o->sum_eye[EYE_L] / (float)o->n_eye;
        open_r   = o->sum_eye[EYE_R] / (float)o->n_eye;
        closed_l = c->sum_eye[EYE_L] / (float)c->n_eye;
        closed_r = c->sum_eye[EYE_R] / (float)c->n_eye;
        eye_t trial = a->eye;      /* only commit if both eyes pass */
        ok = eye_set_levels(&trial, EYE_L, open_l, closed_l) &&
             eye_set_levels(&trial, EYE_R, open_r, closed_r);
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

    eye_reset_episode(&a->eye);
    a->gate = GATE_ARMED;
    if (ok) {
        a->rdy=1;
        a->calibrated = 1;
        a->io->beep(TONE_CAL_OK, 250);
        say(a, "cal: done");
    } else {
        a->io->beep(TONE_CAL_FAIL, 700);
        say(a, "cal: eye levels too close, kept old eye calibration (head pose updated)");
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
    for(int i=0;i<3;i++)if(a->head.rate[i]>CLICK_STILL_DPS||a->head.rate[i]<-CLICK_STILL_DPS)a->move_ms=now;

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

    if(ev==HEAD_EV_AXIS_OK||ev==HEAD_EV_AXIS_FAIL){
        a->io->beep(ev==HEAD_EV_AXIS_OK?TONE_CAL_OK:TONE_CAL_FAIL,200);
        say(a,ev==HEAD_EV_AXIS_OK?"axis: up/down learned":"axis: no movement seen, kept old axis");
        return;
    }
    if (ev == HEAD_EV_SHAKE) {
        app_toggle_pause(a, now);
        return;
    }

    if (a->gate != GATE_ARMED)
        return;

    if (ev == HEAD_EV_DOUBLE_NOD) {
        a->scroll_mode ^= 1u;
        head_clear_motion(&a->head);
        a->io->beep(TONE_MODE, a->scroll_mode ? 200 : 80);
        say(a, a->scroll_mode ? "scroll mode" : "cursor mode");
        return;
    }

    int8_t dx, dy, wheel, pan;
    int hold = a->ptr?a->head.lrn!=0:head_gesture_busy(&a->head, now);
#if CURSOR_HOLD_DURING_WINK
    int drag=a->lhold&&!a->eye.ch[EYE_R].closed&&after(now,a->lpress_ms+WINK_DRAG_MS);
    if(drag&&!a->ldrag){
        a->ldrag=1;
        a->io->beep(TONE_DRAG_ON,30);
        say(a,"wink drag");
    }
    hold = hold || (eye_any_closed(&a->eye)&&!drag);
#endif
    if (hold) {
        head_clear_motion(&a->head);
        return;
    }
    if(a->ptr)head_point(&a->head,dt,a->scroll_mode,&dx,&dy,&wheel,&pan);
    else head_motion(&a->head, dt, a->scroll_mode, &dx, &dy, &wheel, &pan);
    if (dx || dy || wheel || pan)
        a->io->send_mouse(a->buttons, dx, dy, wheel, pan);
}

void app_on_eyes(app_t *a, uint16_t left, uint16_t right, uint32_t now)
{
    a->raw_eye[EYE_L] = left;
    a->raw_eye[EYE_R] = right;

    if (a->gate == GATE_CALIBRATING) {
        if (after(now, a->cal_phase_start_ms + CAL_SETTLE_MS)) {
            cal_accum_t *c = a->cal_phase == CAL_OPEN ? &a->cal_open : &a->cal_closed;
            c->sum_eye[EYE_L] += left;
            c->sum_eye[EYE_R] += right;
            c->n_eye++;
        }
        return;
    }

    eye_event_t ev = eye_process(&a->eye, left, right, now);
    if(!a->rdy&&eye_ready(&a->eye)){
        a->rdy=1;
        a->io->beep(TONE_CAL_OK,120);
        say(a,"eyes learned from blinks");
    }
    if(a->lhold&&!a->eye.ch[EYE_L].closed&&after(now,a->lpress_ms+CLICK_PRESS_MS)){
        a->lhold=a->ldrag=0;
        if(!a->dragging)send_buttons(a,(uint8_t)(a->buttons&~MOUSE_BTN_LEFT));
    }
    if(ev==EYE_EV_BOTH_LONG){
        if(a->opt){
            app_toggle_pause(a,now);
            eye_mute(&a->eye);
        }
        return;
    }
    if (a->gate != GATE_ARMED || ev == EYE_EV_NONE || ev == EYE_EV_BLINK)
        return;
    if(ev==EYE_EV_ARM_LEFT||ev==EYE_EV_ARM_RIGHT){
        a->io->beep(ev==EYE_EV_ARM_LEFT?TONE_CLICK:TONE_RCLICK,ev==EYE_EV_ARM_LEFT?25:60);
        return;
    }
    if((ev==EYE_EV_WINK_LEFT||ev==EYE_EV_WINK_RIGHT||ev==EYE_EV_BOTH_HOLD)&&a->move_ms&&after(a->move_ms+CLICK_STILL_MS,a->eye.ep_start_ms)){
        say(a,"eye closure ignored: head was moving");
        if(ev==EYE_EV_BOTH_HOLD)eye_mute(&a->eye);
        return;
    }

    switch (ev) {
    case EYE_EV_WINK_LEFT:
        if (a->dragging) {               /* a left wink also ends a drag */
            stop_drag(a);
            a->io->beep(TONE_DRAG_OFF, 120);
            say(a, "drag released (wink)");
            break;
        }
        send_buttons(a, a->buttons | MOUSE_BTN_LEFT);
        a->lhold=1;
        a->lpress_ms=now;
        say(a, "left click");
        break;
    case EYE_EV_WINK_RIGHT:
        send_buttons(a, a->buttons | MOUSE_BTN_RIGHT);
        a->right_release_ms = now + CLICK_PRESS_MS;
        say(a, "right click");
        break;
    case EYE_EV_BOTH_HOLD:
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
    case EYE_EV_BLINK2:
        if(!a->opt||a->dragging)break;
        send_buttons(a,a->buttons|MOUSE_BTN_LEFT);
        a->left_release_ms=now+CLICK_PRESS_MS;
        a->reclick_ms=now+CLICK_PRESS_MS+DBL_CLICK_GAP_MS;
        a->io->beep(TONE_CLICK,80);
        say(a,"double click");
        break;
    case EYE_EV_BLINK3:
        if(a->opt)app_recenter(a);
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
    } else if (!a->rdy) {
        r=LED_R_MAX;
        b=LED_B_MAX;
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
    if(a->reclick_ms&&after(now,a->reclick_ms)){
        a->reclick_ms=0;
        if(!a->dragging){
            send_buttons(a,a->buttons|MOUSE_BTN_LEFT);
            a->left_release_ms=now+CLICK_PRESS_MS;
        }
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
    if (a->gate == GATE_CALIBRATING) {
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
