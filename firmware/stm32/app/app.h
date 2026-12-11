/*
 * app.h - the top-level gesture state machine. No hardware access: the
 * board layer feeds samples in and gets mouse reports, tones and LED
 * colours out through app_io_t. This is what the host tests drive.
 */
#ifndef APP_H
#define APP_H

#include <stdint.h>
#include "eye.h"
#include "head.h"

typedef struct {
    void (*send_mouse)(uint8_t buttons, int8_t dx, int8_t dy, int8_t wheel, int8_t pan);
    void (*beep)(uint16_t freq_hz, uint16_t ms);           /* must not block */
    void (*set_led)(uint16_t r, uint16_t g, uint16_t b);   /* 0..1000 each */
    void (*log)(const char *msg);                          /* may be NULL */
} app_io_t;

typedef enum { GATE_ARMED, GATE_PAUSED, GATE_CALIBRATING } gate_t;
typedef enum { CAL_OPEN, CAL_CLOSED } cal_phase_t;

typedef struct {
    float    sum_eye[2];
    uint32_t n_eye;
    float    sum_acc[3];
    float    sum_gyr[3];
    uint32_t n_imu;
} cal_accum_t;

typedef struct {
    const app_io_t *io;
    eye_t    eye;
    head_t   head;

    gate_t   gate;
    uint8_t  scroll_mode;
    uint8_t  dragging;
    uint8_t  buttons;            /* last buttons sent */
    uint32_t left_release_ms;    /* 0 = no pending click release */
    uint32_t right_release_ms;
    uint32_t reclick_ms;
    uint8_t  opt;
    uint8_t  ptr;
    uint8_t  rdy;
    uint32_t move_ms;
    uint32_t eye_closed_ms;     /* when an eye last went from open to closed, 0 = open */

    /* link to the ESP32 */
    uint8_t  linked;
    uint32_t last_link_ms;

    /* user button */
    uint8_t  btn_down;
    uint8_t  btn_hold_fired;
    uint32_t btn_down_ms;

    /* calibration */
    cal_phase_t cal_phase;
    uint32_t cal_phase_start_ms;
    cal_accum_t cal_open, cal_closed;
    float    cal_open_eye[2];
    uint8_t  calibrated;

    /* last raw values, for the debug stream */
    uint16_t raw_eye[2];
    uint32_t last_imu_ms;
} app_t;

void app_init(app_t *a, const app_io_t *io);

void app_on_imu(app_t *a, const imu_sample_t *s, uint32_t now_ms);           /* 100 Hz */
void app_on_eyes(app_t *a, uint16_t left, uint16_t right, uint32_t now_ms);   /* 200 Hz */
void app_on_button(app_t *a, int pressed, uint32_t now_ms);                   /* debounced */
void app_on_link(app_t *a, int linked, uint32_t now_ms);
void app_tick(app_t *a, uint32_t now_ms);                                     /* every loop */

void app_toggle_pause(app_t *a, uint32_t now_ms);
void app_start_calibration(app_t *a, uint32_t now_ms);
void app_recenter(app_t *a);
void app_learn_axis(app_t *a,uint32_t now_ms);

const char *app_gate_name(gate_t g);

#endif
