/*
 * main.c - Head-Tilt and Blink Glasses, STM32 side.
 *
 * Interrupts only set flags; all processing happens here in the main loop:
 *   EXTI7 (MPU INT, 100 Hz)   -> I2C burst read -> app_on_imu
 *   ADC DMA half/full (20 Hz) -> 10 eye sample pairs -> app_on_eyes
 *   EXTI13 (button)           -> debounce -> app_on_button
 *   USART2 RX                 -> LINK packets -> app_on_link
 *   LPUART1 RX                -> console commands
 */
#include "board.h"
#include "console.h"
#include "link.h"
#include "mpu6050.h"
#include "app.h"
#include "config.h"

#include <stdlib.h>

static app_t app;
static uint8_t stream_raw;
static uint8_t stream_eye;
static mpu_raw_t last_raw;
static uint32_t imu_errors;

/* ---------- app IO ---------- */

static void io_send_mouse(uint8_t b, int8_t dx, int8_t dy, int8_t wh, int8_t pan)
{
    link_send_mouse(b, dx, dy, wh, pan);
}

static void io_log(const char *m)
{
    console_printf("[%lu] %s\r\n", (unsigned long)HAL_GetTick(), m);
}

static const app_io_t io = {
    .send_mouse = io_send_mouse,
    .beep = buzzer_beep,
    .set_led = led_set,
    .log = io_log,
};

/* ---------- console ---------- */

static void print_help(void)
{
    console_write("\r\nHead-Tilt and Blink Glasses\r\n"
                  "  h  help\r\n"
                  "  r  toggle raw sensor stream (50 Hz CSV)\r\n"
                  "  s  status\r\n"
                  "  p  pause / resume\r\n"
                  "  c  calibrate (same as holding B1)\r\n"
                  "  m  toggle cursor / scroll mode\r\n"
                  "  z  recenter the neutral head pose\r\n"
                  "  t  toggle pointer (follow head rotation) / tilt mode\r\n"
                  "  n  learn the up/down axis: press, then look up once\r\n"
                  "  y  flip up/down\r\n"
                  "  e  toggle eye stream (200 Hz: E,left,right)\r\n"
                  "  o  toggle multi-blink / long-close gestures\r\n"
                  "  k  toggle wink / timed clicks (close 0.35 s left, 0.9 s right)\r\n"
                  "  b  test beep\r\n");
}

static void print_status(void)
{
    console_printf("gate=%s mode=%s drag=%u linked=%u calibrated=%u opt=%u eyes=%u\r\n",
                   app_gate_name(app.gate), app.scroll_mode ? "scroll" : "cursor",
                   app.dragging,app.linked,app.calibrated,app.opt,app.rdy);
    console_printf("pitch=%d roll=%d (0.1 deg, relative)  eyeL=%u eyeR=%u\r\n",
                   (int)(head_rel_pitch(&app.head) * 10), (int)(head_rel_roll(&app.head) * 10),
                   app.raw_eye[0], app.raw_eye[1]);
    console_printf("eyeL open=%d closed=%d  eyeR open=%d closed=%d\r\n",
                   (int)app.eye.ch[0].open_level, (int)app.eye.ch[0].closed_level,
                   (int)app.eye.ch[1].open_level, (int)app.eye.ch[1].closed_level);
    for(int i=0;i<2;i++)
        console_printf("eye%c lrn=%u thr=%d noise=%d span=%d pk=%d closed=%u\r\n",i?'R':'L',app.eye.ch[i].lrn,
                       (int)app.eye.ch[i].thr,(int)(app.eye.ch[i].nz*10),(int)app.eye.ch[i].span,(int)app.eye.ch[i].pk,app.eye.ch[i].closed);
    console_printf("ptr=%u yaw=%d pitch=%d (0.1 dps) left=%d,%d,%d up=%d,%d,%d (x100) bias=%d,%d,%d (0.01 dps)\r\n",
                   app.ptr,(int)(app.head.yr*10),(int)(app.head.pr*10),
                   (int)(app.head.left[0]*100),(int)(app.head.left[1]*100),(int)(app.head.left[2]*100),
                   (int)(app.head.up[0]*100),(int)(app.head.up[1]*100),(int)(app.head.up[2]*100),
                   (int)(app.head.gyro_bias[0]*100),(int)(app.head.gyro_bias[1]*100),(int)(app.head.gyro_bias[2]*100));
    console_printf("imu_err=%lu link_tx=%lu link_crc_err=%lu\r\n",
                   (unsigned long)imu_errors, (unsigned long)link_tx_count(),
                   (unsigned long)link_crc_errors());
}

static void handle_console(uint32_t now)
{
    int c;
    while ((c = console_getc()) >= 0) {
        switch (c) {
        case 'h': case '?': print_help(); break;
        case 'r':
            stream_raw ^= 1u;
            if (stream_raw)
                console_write("t,ax,ay,az,gx,gy,gz,eyeL,eyeR,pitch,roll,closeL,closeR,gate,mode\r\n");
            break;
        case 's': print_status(); break;
        case 'p': app_toggle_pause(&app, now); break;
        case 'c': app_start_calibration(&app, now); break;
        case 'm': app.scroll_mode ^= 1u; break;
        case 'z': app_recenter(&app); break;
        case 't': app.ptr^=1u; console_printf("%s mode\r\n",app.ptr?"pointer":"tilt"); break;
        case 'n': app_learn_axis(&app,now); break;
        case 'e': stream_eye^=1u; break;
        case 'y': for(int i=0;i<3;i++)app.head.left[i]=-app.head.left[i]; console_write("up/down flipped\r\n"); break;
        case 'k': app.eye.tm^=1u; eye_reset_episode(&app.eye); console_printf("%s clicks\r\n",app.eye.tm?"timed":"wink"); break;
        case 'o': app.opt^=1u; console_printf("optical extras %s\r\n",app.opt?"on":"off"); break;
        case 'b': buzzer_beep(3000, 150); break;
        default: break;
        }
    }
}

/* One CSV line: raw counts, angles in 0.1 deg, closure in percent. */
static void stream_line(uint32_t now)
{
    console_printf("%lu,%d,%d,%d,%d,%d,%d,%u,%u,%d,%d,%d,%d,%d,%d\r\n",
                   (unsigned long)now,
                   last_raw.ax, last_raw.ay, last_raw.az, last_raw.gx, last_raw.gy, last_raw.gz,
                   app.raw_eye[0], app.raw_eye[1],
                   (int)(head_rel_pitch(&app.head) * 10), (int)(head_rel_roll(&app.head) * 10),
                   (int)(app.eye.ch[0].frac * 100), (int)(app.eye.ch[1].frac * 100),
                   (int)app.gate, app.scroll_mode);
}

/* ---------- main ---------- */

int main(void)
{
    board_init();
    console_init();
    link_init();
    app_init(&app, &io);

    print_help();
    if (!head_axis_mapping_ok())
        console_write("WARNING: IMU axis mapping in config.h is not a proper rotation\r\n");

    int who = mpu_init();
    if (who < 0)
        console_write("MPU-6050 not responding on I2C (check SCL=PB8, SDA=PB9, 3V3)\r\n");
    else
        console_printf("MPU-6050 WHO_AM_I=0x%02X%s\r\n", who, who == 0x68 ? "" : " (clone?)");

    board_start_eye_sampling();
    buzzer_beep(2600, 80);

    uint32_t last_imu_ms = HAL_GetTick();
    uint32_t last_ping_ms = 0;
    uint32_t last_mpu_retry_ms = 0;
    uint32_t last_stream_ms = 0;
    uint8_t  imu_lost = (who < 0);

    for (;;) {
        uint32_t now = HAL_GetTick();

        /* IMU: on data-ready, or poll if the INT line is quiet (wire off). */
        int imu_due = g_imu_ready || (now - last_imu_ms) >= (2000u / IMU_RATE_HZ);
        if (imu_due) {
            g_imu_ready = 0;
            last_imu_ms = now;
            if (mpu_read(&last_raw) == 0) {
                if (imu_lost) {             /* back on the bus: it powers up asleep */
                    imu_lost = 0;
                    who = mpu_init();
                    console_printf("MPU-6050 back, WHO_AM_I=0x%02X\r\n", who < 0 ? 0 : who);
                    continue;
                }
                imu_sample_t s;
                mpu_to_sample(&last_raw, &s);
                app_on_imu(&app, &s, now);
            } else {
                imu_errors++;
                imu_lost = 1;
                if (now - last_mpu_retry_ms > 1000) {   /* bus hiccup: re-init */
                    last_mpu_retry_ms = now;
                    HAL_I2C_DeInit(&hi2c1);
                    HAL_I2C_Init(&hi2c1);
                    mpu_init();
                }
            }
        }

        /* Raw stream on its own 50 Hz clock, so the eyes show even with the IMU off. */
        if (stream_raw && (now - last_stream_ms) >= 20u) {
            last_stream_ms = now;
            stream_line(now);
        }

        /* Eyes: a 50 ms block of 10 (left, right) pairs. */
        if (g_eye_ready) {
            g_eye_ready = 0;
            const uint16_t *blk = (const uint16_t *)g_eye_block;
            for (int i = 0; i < 10; i++) {
                uint32_t t = now - (uint32_t)(9 - i) * (1000u / EYE_RATE_HZ);
                app_on_eyes(&app, blk[2 * i], blk[2 * i + 1], t);
                if(stream_eye)console_printf("E,%u,%u\r\n",blk[2*i],blk[2*i+1]);
            }
        }

        /* Button, debounced from the EXTI edge. */
        if (g_button_edge && (now - g_button_edge_ms) >= BUTTON_DEBOUNCE_MS) {
            g_button_edge = 0;
            app_on_button(&app, button_pressed(), now);
        }

        /* ESP32 link. */
        uint8_t linked;
        while (link_poll(&linked))
            app_on_link(&app, linked, now);
        if (now - last_ping_ms >= PING_PERIOD_MS) {
            last_ping_ms = now;
            link_send_ping();
        }

        handle_console(now);
        app_tick(&app, now);
        buzzer_poll(now);

        __WFI();    /* SysTick wakes us every 1 ms at the latest */
    }
}
