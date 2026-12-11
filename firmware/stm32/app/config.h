/*
 * config.h - every tunable number in one place.
 * Start here when tuning with the debug stream.
 */
#ifndef CONFIG_H
#define CONFIG_H

/* ---------- which gestures are on ----------
 * GESTURES 0  clicks only: winks click, nothing else. For A/B tests of
 *             eye-sensor placement.
 * GESTURES 1  drag and drop: head tilt moves the cursor, winks click, both
 *             eyes held picks up and drops. Scroll and shake-pause are off so
 *             a stray nod or shake can't change mode mid-drag.
 * GESTURES 2  everything: adds double-nod scroll mode and shake to pause.
 * The B1 button and the console still pause and calibrate in every set.
 * Override on the command line: make GESTURES=0
 */
#ifndef GESTURES
#define GESTURES               1
#endif
#define ENABLE_CURSOR          (GESTURES >= 1)  /* head tilt moves the cursor */
#define ENABLE_DRAG            (GESTURES >= 1)  /* both eyes held toggles drag */
#define ENABLE_SCROLL_MODE     (GESTURES >= 2)  /* double nod toggles scroll */
#define ENABLE_SHAKE_PAUSE     (GESTURES >= 2)  /* head shake pauses */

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
#define EYE_BASELINE_SHIFT     9           /* open-level tracking, tau ~ 2.5 s */
#define EYE_MIN_SPAN_COUNTS    30          /* open/closed gap floor, in counts */
#define EYE_MIN_SNR            6.0f        /* and the gap must be this many times the noise */
#define EYE_PINNED_LOW         300         /* reading below this: sensor touching or too close */
#define EYE_PINNED_HIGH        3900        /* reading above this: sensor sees nothing */

#define BLINK_SYNC_MS          80          /* both eyes closing within this = blink candidate */
#define BLINK_MAX_MS           250         /* blinks shorter than this are ignored */
#define WINK_MIN_MS            180         /* one eye closed this long, other open = wink */
#define WINK_MAX_MS            1500        /* longer = rubbing eye, cancel */
#define DRAG_HOLD_MS           600         /* both closed this long = drag toggle */

/* ---------- clicks ---------- */
#define CLICK_PRESS_MS         40          /* button-down time for a click */

/* ---------- user button ---------- */
#define BUTTON_DEBOUNCE_MS     30
#define BUTTON_HOLD_MS         1200        /* hold this long to start calibration */

/* ---------- calibration sequence ---------- */
#define CAL_OPEN_MS            2000        /* eyes open, look straight ahead */
#define CAL_CLOSED_MS          2000        /* eyes closed */
#define CAL_SETTLE_MS          400         /* ignore this much after each beep */
#define CAL_STEP_SAMPLE_MS     1000        /* step calibration: measure this long per key press */
#define CAL_STEP_TIMEOUT_MS    60000       /* step calibration: give up waiting for a key */

/* ---------- link ---------- */
#define LINK_TIMEOUT_MS        1500        /* no LINK packet for this long = not linked */
#define PING_PERIOD_MS         500

/* ---------- status LED duty (0..1000), per-channel balance ---------- */
#define LED_R_MAX              600
#define LED_G_MAX              1000
#define LED_B_MAX              1000

#endif
