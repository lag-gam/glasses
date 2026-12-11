/*
 * head.h - head tilt tracking, tilt-to-cursor mapping, and nod / shake
 * detection from the MPU-6050.
 *
 * Head frame (right-handed): X forward, Y left, Z up.
 *   pitch > 0  chin down          (gyro Y positive)
 *   roll  > 0  right ear down     (gyro X positive)
 *   yaw rate   turning the head   (gyro Z), only used for shake
 */
#ifndef HEAD_H
#define HEAD_H

#include <stdint.h>

typedef struct {
    float acc[3];   /* sensor frame, g   */
    float gyr[3];   /* sensor frame, dps */
} imu_sample_t;

typedef enum {
    HEAD_EV_NONE = 0,
    HEAD_EV_DOUBLE_NOD,
    HEAD_EV_SHAKE,
    HEAD_EV_AXIS_OK,
    HEAD_EV_AXIS_FAIL,
} head_event_t;

typedef struct {
    int8_t   active;        /* sign of the swing in progress, 0 = none */
    uint8_t  n;             /* number of entries in history */
    int8_t   sign[4];       /* most recent swing at [0] */
    uint32_t t[4];
} swing_t;

typedef struct {
    /* calibration */
    float    neutral_pitch, neutral_roll;   /* deg */
    float    gyro_bias[3];                  /* head frame, dps */

    /* filter state */
    int      init;
    float    pitch, roll;                   /* absolute, deg */
    float    rate[3];                       /* head frame, bias removed, dps */
    float    acc_head[3];                   /* head frame, g */

    /* gestures */
    swing_t  nod, shake;
    uint32_t last_swing_ms;
    uint32_t cooldown_until_ms;

    /* cursor sub-pixel accumulators */
    float    acc_x, acc_y, acc_wheel, acc_pan;
    float    gain;
    float    up[3],left[3],gm[3],lv[3];
    float    yr,pr;
    uint8_t  still,lrn,ptr;
    uint8_t  vflip;
    uint8_t  recenter_when_still;           /* set after learning the axis */                         /* y key: left is negated, cursor up/down inverted */
    uint32_t lrn_ms;
} head_t;

void head_init(head_t *h);

/* Returns 0 if the axis mapping in config.h is not a proper rotation. */
int  head_axis_mapping_ok(void);

/* Map a raw sample into the head frame (exposed for calibration/debug). */
void head_map(const imu_sample_t *s, float acc[3], float gyr[3]);

/* Feed one IMU sample. dt in seconds. Returns a gesture event if one completed. */
head_event_t head_update(head_t *h, const imu_sample_t *s, float dt, uint32_t now_ms);

/* Set the neutral pose from a still head: acc and gyro bias are means in the
 * current head frame. Also rebuilds the head frame so gravity is "up". */
void head_set_frame_neutral(head_t *h, const float acc[3], const float bias[3]);

/* Invert up/down in both tilt and pointer mode (console y). */
void head_flip_vertical(head_t *h);

/* Tilt relative to neutral, deg. */
float head_rel_pitch(const head_t *h);
float head_rel_roll(const head_t *h);

/* Accel-only angles for a head-frame accel vector, deg. */
float head_accel_pitch(const float acc[3]);
float head_accel_roll(const float acc[3]);

/* Set neutral pose (absolute accel angles) and gyro bias (head frame). */
void head_set_neutral(head_t *h, float pitch_deg, float roll_deg, const float gyro_bias[3]);

void head_recenter(head_t *h);
void head_learn_start(head_t *h,uint32_t now_ms);
void head_point(head_t *h,float dt,int scroll_mode,int8_t *dx,int8_t *dy,int8_t *wheel,int8_t *pan);
/* True while a fast movement is happening or just ended: cursor should hold. */
int  head_gesture_busy(const head_t *h, uint32_t now_ms);

/* Turn the current tilt into one report's worth of motion.
 * scroll_mode = 0: out dx, dy.  scroll_mode = 1: out wheel, pan. */
void head_motion(head_t *h, float dt, int scroll_mode,
                 int8_t *dx, int8_t *dy, int8_t *wheel, int8_t *pan);

/* Drop any partial motion (e.g. when pausing). */
void head_clear_motion(head_t *h);

#endif
