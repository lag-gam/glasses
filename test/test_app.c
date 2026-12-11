/*
 * Host-side tests for the gesture logic. Simulates the 200 Hz eye sensors,
 * the 100 Hz IMU, and the main-loop tick, then checks what reaches the
 * "mouse". Build and run:  make -C test
 */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "app.h"
#include "config.h"
#include "proto.h"

/* ---------- mock IO ---------- */

typedef struct { uint32_t t; uint8_t b; int8_t dx, dy, wh, pan; } rep_t;
static rep_t reps[20000];
static int   nrep;
static int   nbeep;
static uint16_t led[3];
static uint32_t now;

static void m_send(uint8_t b, int8_t dx, int8_t dy, int8_t wh, int8_t pan)
{
    if (nrep < (int)(sizeof reps / sizeof reps[0]))
        reps[nrep++] = (rep_t){ now, b, dx, dy, wh, pan };
}
static void m_beep(uint16_t f, uint16_t ms) { (void)f; (void)ms; nbeep++; }
static void m_led(uint16_t r, uint16_t g, uint16_t b) { led[0] = r; led[1] = g; led[2] = b; }
static void m_log(const char *s) { if (getenv("VERBOSE")) printf("    [%6u] %s\n", now, s); }


static const app_io_t io = { m_send, m_beep, m_led, m_log };
static app_t app;

/* ---------- world model ---------- */

static float pitch_deg, roll_deg;          /* head pose */
static float yaw_rate;                     /* dps, for shakes */
static float prev_pitch, prev_roll;
static uint16_t open_lvl[2]   = { 2600, 2600 };
static uint16_t closed_lvl[2] = { 1400, 1400 };
static int eye_closed[2];
static float gb[3];
static int rot;
static int button;
static int linked = 1;

static void step_ms(uint32_t ms)
{
    for (uint32_t i = 0; i < ms; i++) {
        now++;
        if (now % 5 == 0) {
            uint16_t l = eye_closed[0] ? closed_lvl[0] : open_lvl[0];
            uint16_t r = eye_closed[1] ? closed_lvl[1] : open_lvl[1];
            l += (uint16_t)(rand() % 21) - 10;   /* a little noise */
            r += (uint16_t)(rand() % 21) - 10;
            app_on_eyes(&app, l, r, now);
        }
        if (now % 10 == 0) {
            float p = pitch_deg / 57.29578f, r = roll_deg / 57.29578f;
            imu_sample_t s;
            s.acc[0] = -sinf(p);
            s.acc[1] = sinf(r) * cosf(p);
            s.acc[2] = cosf(p) * cosf(r);
            s.gyr[0] = (roll_deg - prev_roll) / 0.01f;
            s.gyr[1] = (pitch_deg - prev_pitch) / 0.01f;
            s.gyr[2] = yaw_rate;
            if(rot){
                imu_sample_t q=s;
                for(int i=0;i<3;i++){s.acc[i]=q.acc[(i+2)%3];s.gyr[i]=q.gyr[(i+2)%3];}
            }
            for(int i=0;i<3;i++)s.gyr[i]+=gb[i];
            prev_pitch = pitch_deg;
            prev_roll = roll_deg;
            app_on_imu(&app, &s, now);
        }
        if (now % 500 == 0 && linked)
            app_on_link(&app, 1, now);
        app_on_button(&app, button, now);
        app_tick(&app, now);
    }
}

/* Smoothly move the head to a pose over ms. */
static void move_to(float p, float r, uint32_t ms)
{
    float p0 = pitch_deg, r0 = roll_deg;
    for (uint32_t i = 1; i <= ms; i++) {
        pitch_deg = p0 + (p - p0) * (float)i / (float)ms;
        roll_deg = r0 + (r - r0) * (float)i / (float)ms;
        step_ms(1);
    }
}

static void close_eyes(int l, int r, uint32_t ms)
{
    eye_closed[0] = l;
    eye_closed[1] = r;
    step_ms(ms);
    eye_closed[0] = eye_closed[1] = 0;
    step_ms(300);
}

/* ---------- report helpers ---------- */

static int count_presses(int from, uint8_t mask)
{
    int n = 0;
    uint8_t prev = from > 0 ? reps[from - 1].b : 0;
    for (int i = from; i < nrep; i++) {
        if ((reps[i].b & mask) && !(prev & mask))
            n++;
        prev = reps[i].b;
    }
    return n;
}

static void sum_motion(int from, int *dx, int *dy, int *wh, int *pan)
{
    *dx = *dy = *wh = *pan = 0;
    for (int i = from; i < nrep; i++) {
        *dx += reps[i].dx; *dy += reps[i].dy; *wh += reps[i].wh; *pan += reps[i].pan;
    }
}

static int fails;
#define CHECK(cond, ...) do { \
    if (cond) printf("  ok    "); else { printf("  FAIL  "); fails++; } \
    printf(__VA_ARGS__); printf("\n"); } while (0)

static uint8_t last_buttons(void) { return nrep ? reps[nrep - 1].b : 0; }

/* ---------- tests ---------- */

static void test_protocol(void)
{
    printf("protocol\n");
    uint8_t buf[PROTO_MAX_FRAME], pl[5] = { 1, (uint8_t)-5, 7, 0, (uint8_t)-1 };
    size_t n = proto_encode(PKT_MOUSE, pl, 5, buf);
    proto_parser_t p;
    proto_parser_init(&p);
    int got = 0;
    /* leading garbage, including a stray sync byte */
    uint8_t junk[] = { 0x00, 0xA5, 0xFF, 0x13 };
    for (size_t i = 0; i < sizeof junk; i++) got += proto_parser_feed(&p, junk[i]);
    for (size_t i = 0; i < n; i++) got += proto_parser_feed(&p, buf[i]);
    CHECK(got == 1 && p.pkt.type == PKT_MOUSE && p.pkt.len == 5 &&
          memcmp(p.pkt.payload, pl, 5) == 0, "round trip after garbage");

    buf[4] ^= 0x40;
    got = 0;
    for (size_t i = 0; i < n; i++) got += proto_parser_feed(&p, buf[i]);
    CHECK(got == 0 && p.crc_errors >= 1, "corrupted frame rejected");

    n = proto_encode(PKT_LINK, (uint8_t[]){ 1 }, 1, buf);
    got = 0;
    for (size_t i = 0; i < n; i++) got += proto_parser_feed(&p, buf[i]);
    CHECK(got == 1 && p.pkt.type == PKT_LINK && p.pkt.payload[0] == 1, "parser recovers on next frame");
}

static void test_boot(void)
{
    printf("boot\n");
    step_ms(1000);
    CHECK(app.head.neutral_pitch > -1 && app.head.neutral_pitch < 1, "neutral pose captured at boot");
    CHECK(led[1] == LED_G_MAX && led[0] == 0 && led[2] == 0, "linked + armed shows green");
    int s = nrep;
    step_ms(2000);
    int dx, dy, wh, pan;
    sum_motion(s, &dx, &dy, &wh, &pan);
    CHECK(dx == 0 && dy == 0, "head level: cursor still (dx=%d dy=%d)", dx, dy);
}

static void test_blinks(void)
{
    printf("blinks and winks\n");
    int s = nrep;
    for (int i = 0; i < 5; i++) close_eyes(1, 1, 120 + i * 25);
    CHECK(count_presses(s, 0xFF) == 0, "5 normal blinks (120-220 ms) ignored");
    CHECK(app.rdy&&led[1]==LED_G_MAX&&led[0]==0&&led[2]==0&&fabsf(app.eye.ch[0].closed_level-1400)<40&&fabsf(app.eye.ch[1].open_level-2600)<40,"eye levels learned from blinks, green (L %.0f/%.0f)",app.eye.ch[0].open_level,app.eye.ch[0].closed_level);

    s = nrep;
    eye_closed[0] = 1; step_ms(20); eye_closed[1] = 1; step_ms(150);   /* slightly staggered blink */
    eye_closed[0] = eye_closed[1] = 0; step_ms(300);
    CHECK(count_presses(s, 0xFF) == 0, "staggered blink (20 ms offset) ignored");

    s = nrep;
    close_eyes(1, 0, 350);
    CHECK(count_presses(s, MOUSE_BTN_LEFT) == 1 && last_buttons() == 0, "left wink -> one left click, released");

    s = nrep;
    close_eyes(0, 1, 350);
    CHECK(count_presses(s, MOUSE_BTN_RIGHT) == 1 && last_buttons() == 0, "right wink -> one right click, released");

    s = nrep;
    close_eyes(1, 0, 100);
    CHECK(count_presses(s, 0xFF) == 0, "100 ms one-eye twitch ignored");

    s = nrep;
    close_eyes(1, 0, 2500);
    CHECK(count_presses(s, MOUSE_BTN_LEFT) == 1, "long one-eye close still clicks once (fires at %d ms)", WINK_MIN_MS);
}

static void test_drag(void)
{
    printf("drag\n");
    int s = nrep;
    close_eyes(1, 1, 400);
    CHECK(count_presses(s, 0xFF) == 0, "both closed 400 ms: nothing");

    close_eyes(1, 1, 800);
    CHECK(app.dragging && (last_buttons() & MOUSE_BTN_LEFT), "both closed 800 ms: drag held");

    s = nrep;
    move_to(0, 15, 200);
    step_ms(500);
    int dx, dy, wh, pan;
    sum_motion(s, &dx, &dy, &wh, &pan);
    int held = 1;
    for (int i = s; i < nrep; i++) if (!(reps[i].b & MOUSE_BTN_LEFT)) held = 0;
    CHECK(dx > 0 && held, "cursor moves with button held (dx=%d)", dx);
    move_to(0, 0, 200);
    step_ms(300);

    close_eyes(1, 1, 800);
    CHECK(!app.dragging && last_buttons() == 0, "both closed again: drag released");
}

static void test_cursor(void)
{
    printf("cursor\n");
    int s = nrep, dx, dy, wh, pan;
    move_to(0, 3, 200); step_ms(1000);
    sum_motion(s, &dx, &dy, &wh, &pan);
    CHECK(dx == 0 && dy == 0, "3 deg tilt inside dead zone (dx=%d)", dx);

    s = nrep;
    move_to(0, 10, 200); step_ms(1000);
    sum_motion(s, &dx, &dy, &wh, &pan);
    int slow = dx;
    move_to(0, 0, 200); step_ms(300);

    s = nrep;
    move_to(0, 22, 300); step_ms(1000);
    sum_motion(s, &dx, &dy, &wh, &pan);
    CHECK(slow > 0 && dx > 3 * slow, "bigger tilt is faster (10 deg: %d px, 22 deg: %d px)", slow, dx);
    move_to(0, 0, 300); step_ms(300);

    s = nrep;
    move_to(12, 0, 300); step_ms(800);
    sum_motion(s, &dx, &dy, &wh, &pan);
    CHECK(dy > 0 && abs(dx) < 5, "chin down moves cursor down (dy=%d dx=%d)", dy, dx);
    move_to(0, 0, 300); step_ms(400);

    s = nrep;
    move_to(0, 15, 200); step_ms(200);
    eye_closed[0] = 1; step_ms(120);
    int before = nrep;
    step_ms(100);
    eye_closed[0] = 0;
    sum_motion(before, &dx, &dy, &wh, &pan);
    CHECK(dx == 0, "cursor frozen while an eye is closed");
    move_to(0, 0, 200); step_ms(500);
}

static void nod_twice(void)
{
    for (int k = 0; k < 2; k++) {
        move_to(15, 0, 90);
        move_to(0, 0, 90);
    }
    step_ms(1000);
}

static void test_scroll(void)
{
    printf("double nod / scroll\n");
    int s = nrep, dx, dy, wh, pan;
    nod_twice();
    CHECK(app.scroll_mode == 1, "double nod -> scroll mode");
    CHECK(led[1] == LED_G_MAX && led[2] == LED_B_MAX, "scroll mode shows cyan");

    s = nrep;
    move_to(15, 0, 300); step_ms(1000);
    sum_motion(s, &dx, &dy, &wh, &pan);
    CHECK(wh < 0 && dx == 0 && dy == 0, "chin down scrolls down, no cursor motion (wheel=%d)", wh);
    move_to(0, 0, 300); step_ms(500);

    s = nrep;
    move_to(8, 0, 400); step_ms(300); move_to(0, 0, 400); step_ms(500);
    CHECK(app.scroll_mode == 1, "slow look-down does not toggle");

    nod_twice();
    CHECK(app.scroll_mode == 0, "double nod again -> cursor mode");
}

static void shake(void)
{
    for (int k = 0; k < 4; k++) {
        yaw_rate = (k % 2) ? -150.0f : 150.0f;
        step_ms(120);
    }
    yaw_rate = 0;
    step_ms(1000);
}

static void test_pause(void)
{
    printf("pause\n");
    shake();
    CHECK(app.gate == GATE_PAUSED && led[0] == LED_R_MAX && led[1] == 0, "head shake -> paused, red");

    int s = nrep, dx, dy, wh, pan;
    close_eyes(1, 0, 350);
    move_to(0, 20, 200); step_ms(500);
    sum_motion(s, &dx, &dy, &wh, &pan);
    CHECK(count_presses(s, 0xFF) == 0 && dx == 0, "paused: no clicks, no motion");
    move_to(0, 0, 200); step_ms(300);

    shake();
    CHECK(app.gate == GATE_ARMED, "shake again -> armed");

    button = 1; step_ms(200); button = 0; step_ms(200);
    CHECK(app.gate == GATE_PAUSED, "short button press -> paused");
    button = 1; step_ms(200); button = 0; step_ms(200);
    CHECK(app.gate == GATE_ARMED, "short button press -> armed");
}

static void test_timed(void)
{
    printf("timed clicks\n");
    int s=nrep;
    for(int i=0;i<5;i++)close_eyes(1,1,120+i*25);
    CHECK(count_presses(s,0xFF)==0,"5 normal blinks (120-220 ms) ignored");
    s=nrep;
    eye_closed[0]=1;step_ms(20);eye_closed[1]=1;step_ms(150);
    eye_closed[0]=eye_closed[1]=0;step_ms(300);
    CHECK(count_presses(s,0xFF)==0,"staggered blink (20 ms offset) ignored");
    s=nrep;
    close_eyes(1,1,500);
    CHECK(count_presses(s,MOUSE_BTN_LEFT)==1&&count_presses(s,MOUSE_BTN_RIGHT)==0&&last_buttons()==0,"eyes closed 0.5 s -> one left click on reopen");
    s=nrep;
    close_eyes(1,0,500);
    close_eyes(0,1,500);
    CHECK(count_presses(s,MOUSE_BTN_LEFT)==2&&count_presses(s,MOUSE_BTN_RIGHT)==0,"one sensor seeing it is enough, either side");
    s=nrep;
    close_eyes(1,1,1200);
    CHECK(count_presses(s,MOUSE_BTN_RIGHT)==1&&count_presses(s,MOUSE_BTN_LEFT)==0&&last_buttons()==0,"eyes closed 1.2 s -> one right click");
    s=nrep;
    close_eyes(1,0,100);
    CHECK(count_presses(s,0xFF)==0,"100 ms twitch ignored");
    s=nrep;
    int b0=nbeep;
    eye_closed[0]=eye_closed[1]=1;step_ms(1000);
    CHECK(nbeep-b0==2&&count_presses(s,0xFF)==0,"two cue beeps while closed, nothing sent until the eyes open");
    eye_closed[0]=eye_closed[1]=0;step_ms(300);
}
static void test_tdrag(void)
{
    printf("timed drag\n");
    int s=nrep;
    close_eyes(1,1,2000);
    CHECK(app.dragging&&(last_buttons()&MOUSE_BTN_LEFT)&&count_presses(s,MOUSE_BTN_RIGHT)==0,"eyes closed 2 s: drag held");
    s=nrep;
    move_to(0,15,200);
    step_ms(500);
    int dx,dy,wh,pan;
    sum_motion(s,&dx,&dy,&wh,&pan);
    int held=1;
    for(int i=s;i<nrep;i++) if(!(reps[i].b&MOUSE_BTN_LEFT)) held=0;
    CHECK(dx>0&&held,"cursor moves with button held (dx=%d)",dx);
    move_to(0,0,200);
    step_ms(300);
    close_eyes(1,1,2000);
    CHECK(!app.dragging&&last_buttons()==0,"eyes closed 2 s again: drag released");
    close_eyes(1,1,2000);
    close_eyes(1,1,500);
    CHECK(!app.dragging&&last_buttons()==0,"a left-click close also ends a drag");
}
static void blinks(int n)
{
    for(int i=0;i<n;i++){
        eye_closed[0]=eye_closed[1]=1;step_ms(120);
        eye_closed[0]=eye_closed[1]=0;step_ms(150);
    }
    step_ms(500);
}
static void test_optical(void)
{
    printf("optical extras\n");
    app.opt=1;
    int s=nrep,dx,dy,wh,pan;
    blinks(2);
    uint32_t t0=0,t1=0;
    for(int i=s,k=0;i<nrep;i++)if((reps[i].b&MOUSE_BTN_LEFT)&&!(i?reps[i-1].b&MOUSE_BTN_LEFT:0)){if(k++)t1=reps[i].t;else t0=reps[i].t;}
    CHECK(count_presses(s,MOUSE_BTN_LEFT)==2&&count_presses(s,MOUSE_BTN_RIGHT)==0&&last_buttons()==0&&t1-t0<=150,"double blink -> double left click (%u ms apart)",t1-t0);
    s=nrep;
    blinks(4);
    CHECK(count_presses(s,0xFF)==0&&fabsf(app.head.neutral_pitch)<1,"four blinks in a row ignored");
    move_to(8,6,300);step_ms(300);
    s=nrep;
    blinks(3);
    CHECK(count_presses(s,0xFF)==0&&fabsf(head_rel_pitch(&app.head))<1&&fabsf(head_rel_roll(&app.head))<1,"triple blink recenters at 8/6 deg (rel %.1f/%.1f)",head_rel_pitch(&app.head),head_rel_roll(&app.head));
    s=nrep;step_ms(800);
    sum_motion(s,&dx,&dy,&wh,&pan);
    CHECK(dx==0&&dy==0,"cursor still at the new neutral (dx=%d dy=%d)",dx,dy);
    move_to(0,0,300);step_ms(300);
    blinks(3);
    CHECK(fabsf(app.head.neutral_pitch)<1&&fabsf(app.head.neutral_roll)<1,"triple blink recenters back at level");
    eye_closed[0]=eye_closed[1]=1;step_ms(SLEEP_HOLD_MS+200);
    CHECK(app.gate==GATE_PAUSED&&!app.dragging&&last_buttons()==0,"both closed 3.4 s -> paused, nothing held");
    step_ms(3000);
    CHECK(app.gate==GATE_PAUSED,"eyes still closed: stays paused");
    eye_closed[0]=eye_closed[1]=0;step_ms(500);
    s=nrep;
    blinks(2);close_eyes(1,1,800);
    CHECK(count_presses(s,0xFF)==0&&app.gate==GATE_PAUSED,"paused: double blink and drag hold do nothing");
    eye_closed[0]=eye_closed[1]=1;step_ms(SLEEP_HOLD_MS+200);
    CHECK(app.gate==GATE_ARMED,"both closed 3.4 s again -> armed");
    step_ms(3000);
    CHECK(app.gate==GATE_ARMED&&!app.dragging&&last_buttons()==0,"eyes still closed after resume: no drag, no re-pause");
    eye_closed[0]=eye_closed[1]=0;step_ms(500);
    s=nrep;
    close_eyes(1,0,500);
    CHECK(count_presses(s,MOUSE_BTN_LEFT)==1&&last_buttons()==0,"still clicks after resume");
    app.opt=0;
    s=nrep;
    blinks(2);blinks(3);
    eye_closed[0]=eye_closed[1]=1;step_ms(SLEEP_HOLD_MS+200);
    eye_closed[0]=eye_closed[1]=0;step_ms(500);
    CHECK(count_presses(s,MOUSE_BTN_LEFT)==1&&app.dragging&&app.gate==GATE_ARMED,"extras off: only the drag toggle remains");
    close_eyes(1,1,800);
    CHECK(!app.dragging&&last_buttons()==0,"drag released");
}
static void test_calibration(void)
{
    printf("calibration\n");
    /* New sensor placement: output now RISES when the lid closes. */
    open_lvl[0] = 900;  closed_lvl[0] = 2900;
    open_lvl[1] = 1100; closed_lvl[1] = 2500;

    button = 1; step_ms(BUTTON_HOLD_MS + 50);
    CHECK(app.gate == GATE_CALIBRATING, "holding button starts calibration");
    button = 0;
    step_ms(200);
    int s = nrep;
    step_ms(CAL_OPEN_MS);
    eye_closed[0] = eye_closed[1] = 1;
    step_ms(CAL_CLOSED_MS + 50);
    eye_closed[0] = eye_closed[1] = 0;
    step_ms(500);
    CHECK(app.gate == GATE_ARMED && app.calibrated, "calibration completes");
    CHECK(count_presses(s, 0xFF) == 0, "no clicks during calibration");
    CHECK(fabsf(app.eye.ch[0].open_level - 900) < 30 && fabsf(app.eye.ch[0].closed_level - 2900) < 30,
          "left levels learned (open %.0f, closed %.0f)", app.eye.ch[0].open_level, app.eye.ch[0].closed_level);

    s = nrep;
    close_eyes(0, 1, 350);
    close_eyes(1, 1, 150);
    CHECK(count_presses(s, MOUSE_BTN_RIGHT) == 1 && count_presses(s, MOUSE_BTN_LEFT) == 0,
          "inverted sensors: right wink clicks, blink ignored");

    /* Bad calibration: user forgot to close eyes. */
    button = 1; step_ms(BUTTON_HOLD_MS + 50); button = 0;
    step_ms(CAL_OPEN_MS + CAL_CLOSED_MS + 500);
    CHECK(app.gate == GATE_ARMED && fabsf(app.eye.ch[0].closed_level - 2900) < 60,
          "failed calibration keeps previous eye levels");
}

static void test_relearn(void)
{
    printf("learning on a fresh boot\n");
    app_init(&app,&io);
    app.ptr=0;
    app.eye.tm=1;
    open_lvl[0]=1200;closed_lvl[0]=1900;
    open_lvl[1]=3300;closed_lvl[1]=2700;
    eye_closed[0]=eye_closed[1]=1;step_ms(2500);
    eye_closed[0]=eye_closed[1]=0;step_ms(2500);
    int s=nrep;
    close_eyes(0,1,350);
    CHECK(!app.rdy&&count_presses(s,0xFF)==0,"booted with eyes closed: nothing learned, no clicks");
    close_eyes(1,1,150);close_eyes(1,1,150);
    CHECK(app.rdy&&fabsf(app.eye.ch[0].open_level-1200)<40&&fabsf(app.eye.ch[0].closed_level-1900)<40&&fabsf(app.eye.ch[1].open_level-3300)<40&&fabsf(app.eye.ch[1].closed_level-2700)<40,"two blinks learn both eyes, opposite polarity (L %.0f/%.0f R %.0f/%.0f)",app.eye.ch[0].open_level,app.eye.ch[0].closed_level,app.eye.ch[1].open_level,app.eye.ch[1].closed_level);
    s=nrep;
    close_eyes(1,1,500);close_eyes(1,1,1200);
    CHECK(count_presses(s,MOUSE_BTN_RIGHT)==1&&count_presses(s,MOUSE_BTN_LEFT)==1&&last_buttons()==0,"timed closes click on learned levels");
    closed_lvl[0]=2300;closed_lvl[1]=2400;
    for(int i=0;i<25;i++)close_eyes(1,1,150);
    CHECK(fabsf(app.eye.ch[0].closed_level-2300)<60&&fabsf(app.eye.ch[1].closed_level-2400)<60,"deeper blinks keep adapting the span (L %.0f R %.0f)",app.eye.ch[0].closed_level,app.eye.ch[1].closed_level);
    s=nrep;
    yaw_rate=60;eye_closed[0]=eye_closed[1]=1;step_ms(500);
    eye_closed[0]=eye_closed[1]=0;yaw_rate=0;step_ms(300);
    CHECK(count_presses(s,0xFF)==0,"eyes closed while the head is turning: ignored");
    s=nrep;
    close_eyes(1,1,500);
    CHECK(count_presses(s,MOUSE_BTN_LEFT)==1,"clicks again once the head is still");
}
static void test_one_eye(void)
{
    printf("small signals and one working eye\n");
    app_init(&app,&io);
    app.ptr=0;
    app.eye.tm=1;
    open_lvl[0]=3880;closed_lvl[0]=3810;
    open_lvl[1]=3978;closed_lvl[1]=3978;
    step_ms(2000);
    int s=nrep;
    close_eyes(1,1,150);close_eyes(1,1,150);
    CHECK(app.rdy&&!eye_both(&app.eye)&&fabsf(app.eye.ch[0].closed_level-app.eye.ch[0].open_level+70)<15,"70-count blinks on one eye are learned (span %.0f, thr %.0f)",app.eye.ch[0].closed_level-app.eye.ch[0].open_level,app.eye.ch[0].thr);
    for(int i=0;i<4;i++)close_eyes(1,1,130);
    CHECK(count_presses(s,0xFF)==0,"short blinks do not click");
    s=nrep;
    close_eyes(1,1,400);
    CHECK(count_presses(s,MOUSE_BTN_LEFT)==1&&count_presses(s,MOUSE_BTN_RIGHT)==0&&last_buttons()==0,"a long blink is one left click");
    s=nrep;
    for(int i=0;i<600;i++){open_lvl[0]+=(i<300)?1:-1;closed_lvl[0]=open_lvl[0]-70;step_ms(20);}
    CHECK(count_presses(s,0xFF)==0,"50 counts/s drift up and back does not click");
    s=nrep;
    close_eyes(1,1,400);
    CHECK(count_presses(s,MOUSE_BTN_LEFT)==1,"still clicks after the drift");
    app_init(&app,&io);
    app.ptr=0;
    app.eye.tm=1;
    open_lvl[0]=3978;closed_lvl[0]=3978;
    open_lvl[1]=1500;closed_lvl[1]=1560;
    step_ms(2000);
    close_eyes(1,1,150);close_eyes(1,1,150);
    s=nrep;
    close_eyes(1,1,400);
    CHECK(count_presses(s,MOUSE_BTN_LEFT)==1&&count_presses(s,MOUSE_BTN_RIGHT)==0,"only the right sensor works: long blink is still a left click");
    open_lvl[0]=open_lvl[1]=2600;closed_lvl[0]=closed_lvl[1]=1400;
}
static void test_pointer(void)
{
    printf("pointer mode\n");
    int s,dx,dy,wh,pan;
    pitch_deg=20;roll_deg=-30;prev_pitch=20;prev_roll=-30;
    gb[0]=-3.8f;gb[1]=-1.5f;gb[2]=-1.1f;
    app_init(&app,&io);
    app.ptr=1;
    step_ms(3000);
    s=nrep;step_ms(5000);
    sum_motion(s,&dx,&dy,&wh,&pan);
    CHECK(dx==0&&dy==0,"board tilted 20/-30 deg with gyro bias, held still: cursor still (dx=%d dy=%d)",dx,dy);
    pitch_deg=roll_deg=prev_pitch=prev_roll=0;
    step_ms(3000);
    s=nrep;yaw_rate=-30;step_ms(500);yaw_rate=0;step_ms(300);
    sum_motion(s,&dx,&dy,&wh,&pan);
    int r15=dx;
    CHECK(dx>150&&abs(dy)<8,"turn right 15 deg: cursor right (dx=%d dy=%d)",dx,dy);
    s=nrep;yaw_rate=30;step_ms(500);yaw_rate=0;step_ms(300);
    sum_motion(s,&dx,&dy,&wh,&pan);
    CHECK(abs(dx+r15)<20,"turn back: cursor returns (dx=%d)",dx);
    s=nrep;move_to(8,0,400);step_ms(300);
    sum_motion(s,&dx,&dy,&wh,&pan);
    CHECK(dy>60&&abs(dx)<8,"look down 8 deg: cursor down (dy=%d dx=%d)",dy,dx);
    s=nrep;step_ms(2000);
    sum_motion(s,&dx,&dy,&wh,&pan);
    CHECK(dx==0&&dy==0,"holding the look-down pose: cursor stays put");
    move_to(0,0,400);step_ms(300);
    s=nrep;yaw_rate=-4;step_ms(1000);yaw_rate=0;step_ms(200);
    sum_motion(s,&dx,&dy,&wh,&pan);
    int slow=dx;
    s=nrep;yaw_rate=-80;step_ms(50);yaw_rate=0;step_ms(200);
    sum_motion(s,&dx,&dy,&wh,&pan);
    CHECK(slow>0&&slow<40&&dx>slow*3,"4 deg slow is fine, 4 deg fast goes further (%d px vs %d px)",slow,dx);
    s=nrep;move_to(0,12,300);move_to(0,0,300);step_ms(300);
    sum_motion(s,&dx,&dy,&wh,&pan);
    CHECK(abs(dx)<8&&abs(dy)<8,"ear-to-shoulder tilt does not move the cursor (dx=%d dy=%d)",dx,dy);
    close_eyes(1,1,150);close_eyes(1,1,150);
    s=nrep;
    yaw_rate=-30;eye_closed[0]=eye_closed[1]=1;step_ms(150);eye_closed[0]=eye_closed[1]=0;yaw_rate=0;step_ms(300);
    sum_motion(s,&dx,&dy,&wh,&pan);
    CHECK(dx<40,"cursor holds during a blink (dx=%d)",dx);
    s=nrep;
    yaw_rate=-30;eye_closed[0]=1;step_ms(2000);eye_closed[0]=0;yaw_rate=0;step_ms(300);
    sum_motion(s,&dx,&dy,&wh,&pan);
    CHECK(dx>100,"an eye that reads closed for seconds stops freezing the cursor after 0.4 s (dx=%d)",dx);
    rot=1;
    app_init(&app,&io);
    app.ptr=1;
    step_ms(2000);
    app_learn_axis(&app,now);
    step_ms(500);
    move_to(-10,0,300);step_ms(300);move_to(0,0,400);step_ms(500);
    s=nrep;yaw_rate=-30;step_ms(500);yaw_rate=0;step_ms(300);
    sum_motion(s,&dx,&dy,&wh,&pan);
    int a=dx,b=dy;
    s=nrep;move_to(8,0,400);step_ms(300);
    sum_motion(s,&dx,&dy,&wh,&pan);
    CHECK(a>150&&abs(b)<8&&dy>60&&abs(dx)<8,"IMU mounted on a different axis: right is right, down is down after one look up (%d,%d / %d,%d)",a,b,dx,dy);
    move_to(0,0,400);step_ms(300);
    app_learn_axis(&app,now);
    step_ms(PTR_LEARN_TIMEOUT_MS+200);
    s=nrep;move_to(8,0,400);step_ms(300);
    sum_motion(s,&dx,&dy,&wh,&pan);
    CHECK(dy>60&&abs(dx)<8,"axis learning with no movement keeps the old axis");
    move_to(0,0,400);step_ms(300);
    close_eyes(1,1,150);close_eyes(1,1,150);
    app.scroll_mode=1;
    s=nrep;move_to(10,0,400);step_ms(300);
    sum_motion(s,&dx,&dy,&wh,&pan);
    CHECK(wh<0&&dx==0&&dy==0,"scroll mode: look down scrolls down (wheel=%d)",wh);
    move_to(0,0,400);step_ms(300);
    app.scroll_mode=0;
    for(int k=0;k<2;k++){move_to(15,0,90);move_to(0,0,90);}
    step_ms(1000);
    CHECK(app.scroll_mode==1,"double nod still toggles scroll on the rotated IMU");
    app.scroll_mode=0;
    for(int k=0;k<4;k++){yaw_rate=(k%2)?-150.0f:150.0f;step_ms(120);}
    yaw_rate=0;step_ms(1000);
    CHECK(app.gate==GATE_PAUSED,"shake still pauses on the rotated IMU");
    app_toggle_pause(&app,now);
    rot=0;gb[0]=gb[1]=gb[2]=0;
}
static void test_link(void)
{
    printf("link\n");
    linked = 0;
    step_ms(LINK_TIMEOUT_MS + 600);
    CHECK(!app.linked, "no LINK packets -> not linked");
    int on = 0, off = 0;
    for (int i = 0; i < 40; i++) { step_ms(100); if (led[2]) on++; else off++; }
    CHECK(on > 10 && off > 10 && led[0] == 0 && led[1] == 0, "blue slow blink while unlinked (%d on/%d off)", on, off);
    linked = 1;
    step_ms(600);
    CHECK(app.linked && led[1] == LED_G_MAX, "link restored -> green");
}

int main(void)
{
    srand(1);
    if (!head_axis_mapping_ok()) {
        printf("axis mapping in config.h is not a proper rotation\n");
        return 1;
    }
    app_init(&app, &io);
    app.ptr=0;
    test_protocol();
    test_boot();
    test_blinks();
    test_drag();
    test_cursor();
    test_scroll();
    test_pause();
    app.eye.tm=1;
    test_timed();
    test_tdrag();
    test_optical();
    app.eye.tm=0;
    test_calibration();
    test_relearn();
    test_one_eye();
    test_pointer();
    test_link();
    printf("\n%s (%d failure%s)\n", fails ? "FAILED" : "ALL PASSED", fails, fails == 1 ? "" : "s");
    return fails ? 1 : 0;
}
