#include "head.h"
#include "config.h"

#include <math.h>
#include <string.h>

#define RAD2DEG 57.29578f

static const int   map_idx[3]  = { AXIS_FWD_IDX,  AXIS_LEFT_IDX,  AXIS_UP_IDX  };
static const float map_sign[3] = { AXIS_FWD_SIGN, AXIS_LEFT_SIGN, AXIS_UP_SIGN };

/* Sensor -> head rotation. Rows are the head's forward, left and up axes in
 * sensor coordinates. Starts from the config.h guess, then is rebuilt from
 * measured gravity and the learned left axis (see reframe), so the IMU can
 * be glued on at any angle. */
static float R[3][3];

static float dot3(const float *a,const float *b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}

static void to_raw(const float m[3], float r[3])
{
    for (int j = 0; j < 3; j++)
        r[j] = R[0][j] * m[0] + R[1][j] * m[1] + R[2][j] * m[2];
}

static void to_head(const float r[3], float m[3])
{
    for (int i = 0; i < 3; i++)
        m[i] = dot3(R[i], r);
}

/* Rebuild the head frame: up from gravity (up_head, in the current head
 * frame), left from h->left with its up component removed, forward = left x up.
 * Head-frame state is carried across. Returns 0 and keeps the old frame if
 * gravity or the left axis is unusable. */
static int reframe(head_t *h, const float up_head[3])
{
    float g[3], lf[3], u[3], l[3], f[3], bias[3], up[3], gm[3];
    to_raw(up_head, g);
    to_raw(h->left, lf);
    if (h->vflip)                   /* frame from the unflipped left, or y would mirror left/right too */
        for (int i = 0; i < 3; i++)
            lf[i] = -lf[i];
    float n = sqrtf(dot3(g, g));
    if (n < 0.5f)
        return 0;
    for (int i = 0; i < 3; i++)
        u[i] = g[i] / n;
    float d = dot3(lf, u);
    for (int i = 0; i < 3; i++)
        l[i] = lf[i] - d * u[i];
    n = sqrtf(dot3(l, l));
    if (n < 0.3f)
        return 0;
    for (int i = 0; i < 3; i++)
        l[i] /= n;
    f[0] = l[1] * u[2] - l[2] * u[1];
    f[1] = l[2] * u[0] - l[0] * u[2];
    f[2] = l[0] * u[1] - l[1] * u[0];

    to_raw(h->gyro_bias, bias);
    to_raw(h->up, up);
    to_raw(h->gm, gm);
    for (int j = 0; j < 3; j++) {
        R[0][j] = f[j];
        R[1][j] = l[j];
        R[2][j] = u[j];
    }
    to_head(bias, h->gyro_bias);
    to_head(up, h->up);
    to_head(gm, h->gm);
    to_head(lf, h->left);
    if (h->vflip)
        for (int i = 0; i < 3; i++)
            h->left[i] = -h->left[i];
    h->init = 0;                    /* re-seed pitch and roll in the new frame */
    return 1;
}

void head_init(head_t *h)
{
    memset(h, 0, sizeof(*h));
    memset(R, 0, sizeof R);
    for (int r = 0; r < 3; r++)
        R[r][map_idx[r]] = map_sign[r];
    h->gain=1.0f;
    h->left[0]=PTR_LEFT_X;
    h->left[1]=PTR_LEFT_Y;
    h->left[2]=PTR_LEFT_Z;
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
    to_head(s->acc, acc);
    to_head(s->gyr, gyr);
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

void head_set_frame_neutral(head_t *h, const float acc[3], const float bias[3])
{
    float g[3], b[3], a2[3], b2[3];
    to_raw(acc, g);
    to_raw(bias, b);
    reframe(h, acc);
    to_head(g, a2);                 /* about (0, 0, 1) when reframe worked */
    to_head(b, b2);
    head_set_neutral(h, head_accel_pitch(a2), head_accel_roll(a2), b2);
}

void head_recenter(head_t *h)
{
    if (reframe(h, h->up)) {        /* look straight ahead: that's the new up */
        h->neutral_pitch = h->neutral_roll = 0.0f;
        h->pitch = h->roll = 0.0f;
    } else {
        h->neutral_pitch=h->pitch;
        h->neutral_roll=h->roll;
    }
    head_clear_motion(h);
}
void head_clear_motion(head_t *h)
{
    h->acc_x = h->acc_y = h->acc_wheel = h->acc_pan = 0.0f;
}

void head_flip_vertical(head_t *h)
{
    for (int i = 0; i < 3; i++)
        h->left[i] = -h->left[i];
    h->vflip ^= 1u;
}

void head_learn_start(head_t *h,uint32_t now)
{
    h->lrn=1;
    h->lrn_ms=now;
}
static head_event_t ptr_update(head_t *h,const float *g,float dt,uint32_t now)
{
    head_event_t ev=HEAD_EV_NONE;
    float u[3],l[3],w[3],n,d;
    int st=1;
    for(int i=0;i<3;i++){
        h->up[i]+=(h->acc_head[i]-h->up[i])*PTR_UP_ALPHA;
        h->gm[i]+=(g[i]-h->gm[i])*0.05f;
        if(fabsf(g[i]-h->gm[i])>PTR_STILL_DPS)st=0;
    }
    if(!st)h->still=0;
    else if(h->still<255)h->still++;
    if(h->still>=PTR_STILL_N)for(int i=0;i<3;i++){
        h->gyro_bias[i]+=(h->gm[i]-h->gyro_bias[i])*PTR_BIAS_ALPHA;
        h->rate[i]=g[i]-h->gyro_bias[i];
    }
    n=sqrtf(dot3(h->up,h->up));
    if(n<0.3f){h->yr=h->pr=0;return ev;}
    for(int i=0;i<3;i++)u[i]=h->up[i]/n;
    d=dot3(h->rate,u);
    for(int i=0;i<3;i++)w[i]=h->rate[i]-d*u[i];
    h->yr+=(d-h->yr)*PTR_SMOOTH;
    if(h->lrn==1){
        if(sqrtf(dot3(w,w))>PTR_LEARN_DPS){
            h->lrn=2;
            h->lrn_ms=now;
            h->lv[0]=h->lv[1]=h->lv[2]=0;
        }else if(now-h->lrn_ms>PTR_LEARN_TIMEOUT_MS){
            h->lrn=0;
            ev=HEAD_EV_AXIS_FAIL;
        }
    }
    if(h->lrn==2){
        for(int i=0;i<3;i++)h->lv[i]+=w[i]*dt;
        if(now-h->lrn_ms>=PTR_LEARN_MS){
            n=sqrtf(dot3(h->lv,h->lv));
            h->lrn=0;
            ev=HEAD_EV_AXIS_FAIL;
            if(n>3.0f){
                /* The nod gives the axis; keep the direction of the old one,
                 * so nodding down first doesn't turn up/down around. */
                float s=-1.0f/n;
                if(dot3(h->lv,h->left)*s<0.0f)s=-s;
                for(int i=0;i<3;i++)h->left[i]=h->lv[i]*s;
                ev=HEAD_EV_AXIS_OK;
            }
        }
    }
    d=dot3(h->left,u);
    for(int i=0;i<3;i++)l[i]=h->left[i]-d*u[i];
    n=sqrtf(dot3(l,l));
    h->pr+=((n>0.2f?dot3(w,l)/n:0.0f)-h->pr)*PTR_SMOOTH;
    return ev;
}
static float ptr_curve(float w)
{
    float m=fabsf(w)-PTR_DEAD_DPS;
    if(m<=0.0f)return 0.0f;
    float k=m/PTR_ACCEL_DPS;
    if(k>1.0f)k=1.0f;
    m*=PTR_GAIN_MIN+(PTR_GAIN_MAX-PTR_GAIN_MIN)*k;
    return w<0?-m:m;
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
        for(int i=0;i<3;i++){h->up[i]=h->acc_head[i];h->gm[i]=gyr[i];}
        h->pitch = ap;
        h->roll = ar;
        h->init = 1;
    } else {
        const float a = TILT_FILTER_ALPHA;
        h->pitch = a * (h->pitch + h->rate[1] * dt) + (1.0f - a) * ap;
        h->roll  = a * (h->roll  + h->rate[0] * dt) + (1.0f - a) * ar;
    }

    head_event_t pe=ptr_update(h,gyr,dt,now);
    if(pe==HEAD_EV_AXIS_OK)h->recenter_when_still=1;   /* rebuild the tilt frame once the head settles */
    if(h->recenter_when_still&&h->still>=AXIS_SETTLE_SAMPLES){
        h->recenter_when_still=0;
        for(int i=0;i<3;i++)h->up[i]=h->acc_head[i];   /* the smoothed up still lags the nod */
        head_recenter(h);
    }
    if(pe!=HEAD_EV_NONE)return pe;
    int new_nod=swing_update(&h->nod,h->ptr?h->pr:h->rate[1],now);
    int new_shake=swing_update(&h->shake,h->ptr?h->yr:h->rate[2],now);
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
    float sp=speed_curve(head_rel_pitch(h))*h->gain*(h->vflip?-1.0f:1.0f);
    float sr=speed_curve(head_rel_roll(h))*h->gain;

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
void head_point(head_t *h,float dt,int scroll_mode,int8_t *dx,int8_t *dy,int8_t *wheel,int8_t *pan)
{
    *dx=*dy=*wheel=*pan=0;
    if(!scroll_mode){
        *dx=take(&h->acc_x,-ptr_curve(h->yr)*h->gain*dt);
        *dy=take(&h->acc_y,ptr_curve(h->pr)*h->gain*dt);
        h->acc_wheel=h->acc_pan=0.0f;
    }else{
        float y=fabsf(h->yr)>PTR_DEAD_DPS?h->yr:0.0f,p=fabsf(h->pr)>PTR_DEAD_DPS?h->pr:0.0f;
        *wheel=take(&h->acc_wheel,-p*PTR_SCROLL_NOTCH_PER_DEG*h->gain*dt);
        *pan=take(&h->acc_pan,-y*PTR_SCROLL_NOTCH_PER_DEG*h->gain*dt);
        h->acc_x=h->acc_y=0.0f;
    }
}
