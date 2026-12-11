/*
 * config.h - every tunable number in one place.
 * Start here when tuning with the debug stream.
 */
#ifndef CONFIG_H
#define CONFIG_H

/* ---------- sample rates (must match board.c timer setup) ---------- */
#define IMU_RATE_HZ            100
#define EYE_RATE_HZ            200
#define EYE_BLOCK_SAMPLES      10          /* 50 ms DMA half-buffer */

/* ---------- IMU axis mapping ----------
 * The MPU-6050 sits on the temple arm, so its axes do not line up with the
 * head. Pick which sensor axis (0 = X, 1 = Y, 2 = Z) and sign gives each head
 * axis. Head frame (right-handed): FWD points out of the face, LEFT out of
 * the left ear, UP out of the top of the head.
 *
 * How to set it: with the glasses on and your head level, type 'r' on the
 * console. Whichever accel axis reads about +1.00 g is UP. Look down: the
 * axis that goes negative is FWD. Turn the head left: the gyro axis that goes
 * positive is UP's gyro axis (same index). The mapping must be a proper
 * rotation; the console prints a warning at boot if it is not (flip one
 * sign or swap two indices to fix).
 */
#define AXIS_FWD_IDX     0
#define AXIS_FWD_SIGN    (+1)
#define AXIS_LEFT_IDX    1
#define AXIS_LEFT_SIGN   (+1)
#define AXIS_UP_IDX      2
#define AXIS_UP_SIGN     (+1)

/* ---------- MPU-6050 scale ---------- */
#define MPU_ACCEL_LSB_PER_G    16384.0f    /* +-2 g   */
#define MPU_GYRO_LSB_PER_DPS   65.5f       /* +-500 dps */

/* ---------- tilt -> cursor ---------- */
#define TILT_FILTER_ALPHA      0.98f       /* complementary filter gyro weight */
#define TILT_DEADZONE_DEG      4.0f        /* no motion inside this */
#define TILT_MAX_DEG           25.0f       /* speed saturates here */
#define CURSOR_MAX_PX_PER_S    1400.0f     /* at TILT_MAX_DEG */
#define CURSOR_CURVE_EXP       1.6f        /* >1 = finer control near centre */
#define SCROLL_MAX_NOTCH_PER_S 18.0f
#define CURSOR_HOLD_AFTER_GESTURE_MS 300   /* freeze cursor while nodding/shaking */
#define CURSOR_HOLD_DURING_WINK      1     /* freeze cursor while an eye is closed */
#define CURSOR_WINK_HOLD_MAX_MS      400   /* ...but only this long: moving the head shifts
                                              the eyelid and reads as a long closure */

#ifndef PTR_MODE
#define PTR_MODE 1          /* 1: turn / nod the head to point (gyro); 0: tilt (t toggles) */
#endif
#define PTR_DEAD_DPS 1.5f
#define PTR_GAIN_MIN 6.0f
#define PTR_GAIN_MAX 40.0f
#define PTR_ACCEL_DPS 80.0f
#define PTR_SMOOTH 0.5f
#define PTR_UP_ALPHA 0.02f
#define PTR_STILL_DPS 1.5f
#define PTR_STILL_N 100
#define PTR_BIAS_ALPHA 0.02f
#define PTR_LEARN_DPS 25.0f
#define PTR_LEARN_MS 250
#define PTR_LEARN_TIMEOUT_MS 5000
#define PTR_SCROLL_NOTCH_PER_DEG 0.4f
/* Head's left axis in sensor coordinates: the axis the head turns about when
 * nodding, measured from the gyro while wearing the glasses (Dec 10). Only
 * its direction matters; the head frame takes up from gravity. */
#ifndef PTR_LEFT_X
#define PTR_LEFT_X (-0.96f)
#define PTR_LEFT_Y (-0.06f)
#define PTR_LEFT_Z 0.27f
#endif
#define AXIS_SETTLE_SAMPLES 25             /* still 0.5 s after learning the axis, then recenter */
/* ---------- nod / shake (gyro) ---------- */
#define SWING_THRESH_DPS       90.0f       /* a fast head movement */
#define SWING_RELEASE_DPS      30.0f
#define NOD_PAIR_MS            450         /* down+up swings within this = one nod */
#define DOUBLE_NOD_WINDOW_MS   1100        /* two nods within this = double nod */
#define SHAKE_SWINGS           3           /* alternating yaw swings needed */
#define SHAKE_WINDOW_MS        1000
#define GESTURE_COOLDOWN_MS    800

/* ---------- eyes ---------- */
#define EYE_CLOSE_FRAC         0.60f       /* closure fraction to call "closed" */
#define EYE_OPEN_FRAC          0.40f       /* closure fraction to call "open" (hysteresis) */
#define EYE_DEBOUNCE_SAMPLES   2           /* 10 ms at 200 Hz */
#define EYE_BASELINE_SHIFT 6
#define EYE_MIN_SPAN_COUNTS    120         /* open/closed gap below this = bad calibration */

#define BLINK_SYNC_MS          80          /* both eyes closing within this = blink candidate */
#define BLINK_MAX_MS           250         /* blinks shorter than this are ignored */
#define WINK_MIN_MS            180         /* one eye closed this long, other open = wink */
#define WINK_MAX_MS            1500        /* longer = rubbing eye, cancel */
#define DRAG_HOLD_MS           600         /* both closed this long = drag toggle */
#define MULTI_BLINK_GAP_MS 250
#define EYE_REBASE_MS 1500
#define EYE_STUCK_MS 4000
#define EYE_LEARN_MIN_MS 30
#define EYE_LEARN_MAX_MS 600
#define EYE_DELTA_MIN 6.0f
#define EYE_DELTA_K 4.0f
#define EYE_NOISE_INIT 2.0f
#define EYE_RISE_MS 150
#define EYE_SKIP_MS 10000
#define EYE_FOLLOW_MS 500
#define EYE_RING 6
#define EYE_END_FRAC 0.5f
#define EYE_REFRACT_MS 100
#define LCLICK_MS 350
#define RCLICK_MS 900
#define CLICK_STILL_DPS 30.0f
#define CLICK_STILL_MS 100
#define TDRAG_MS 1800
#define SLEEP_HOLD_MS 3200

/* ---------- clicks ---------- */
#define CLICK_PRESS_MS         40          /* button-down time for a click */
#define DBL_CLICK_GAP_MS 60

/* ---------- user button ---------- */
#define BUTTON_DEBOUNCE_MS     30
#define BUTTON_HOLD_MS         1200        /* hold this long to start calibration */

/* ---------- calibration sequence ---------- */
#define CAL_OPEN_MS            2000        /* eyes open, look straight ahead */
#define CAL_CLOSED_MS          2000        /* eyes closed */
#define CAL_SETTLE_MS          400         /* ignore this much after each beep */

/* ---------- link ---------- */
#define LINK_TIMEOUT_MS        1500        /* no LINK packet for this long = not linked */
#define PING_PERIOD_MS         500

/* ---------- status LED duty (0..1000), per-channel balance ---------- */
#define LED_R_MAX              600
#define LED_G_MAX              1000
#define LED_B_MAX              1000

#endif
