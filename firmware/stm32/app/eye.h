/*
 * eye.h - blink / wink classifier for the two QRE1113 eyelid sensors.
 *
 * Each eye is normalised against its calibrated open and closed levels, so it
 * does not matter whether the sensor output rises or falls when the lid
 * closes. Classification works on "episodes": an episode starts when either
 * eye closes and ends when both are open again.
 *
 *   wink   - one eye closed >= WINK_MIN_MS while the other stayed open
 *            (fires while the eye is still closed, so clicks feel immediate)
 *   blink  - both eyes closed within BLINK_SYNC_MS of each other and
 *            reopened within BLINK_MAX_MS  (reported, but ignored by app)
 *   hold   - both eyes closed together for DRAG_HOLD_MS
 */
#ifndef EYE_H
#define EYE_H

#include <stdint.h>

typedef enum {
    EYE_EV_NONE = 0,
    EYE_EV_WINK_LEFT,
    EYE_EV_WINK_RIGHT,
    EYE_EV_BOTH_HOLD,
    EYE_EV_BLINK,
} eye_event_t;

enum { EYE_L = 0, EYE_R = 1 };

/* Why an episode ended without an event (blinks are not misses). */
typedef enum {
    EYE_MISS_NONE = 0,
    EYE_MISS_WINK_SHORT,     /* one eye closed, but under WINK_MIN_MS */
    EYE_MISS_WINK_LONG,      /* one eye closed over WINK_MAX_MS */
    EYE_MISS_TOOK_TURNS,     /* each eye closed, never both at once */
    EYE_MISS_NOT_TOGETHER,   /* both closed, but not within BLINK_SYNC_MS */
    EYE_MISS_HOLD_SHORT,     /* both closed together, opened before DRAG_HOLD_MS */
} eye_miss_t;

typedef struct {
    float    open_level;     /* ADC counts with eye open (tracked slowly) */
    float    closed_level;   /* ADC counts with eye closed */
    float    frac;           /* last closure fraction, 0 = open, 1 = closed */
    uint8_t  closed;         /* debounced state */
    uint8_t  pending;        /* samples the raw state has disagreed with 'closed' */
    uint32_t changed_ms;     /* time of last debounced change */
} eye_ch_t;

typedef struct {
    eye_ch_t ch[2];
    uint8_t  in_episode;
    uint8_t  fired;          /* this episode already produced its event */
    uint8_t  both_seen;      /* both eyes have been closed at once */
    uint8_t  synced;         /* ...and they closed within BLINK_SYNC_MS */
    uint8_t  mask;           /* bit0 left, bit1 right: eyes closed at any point this episode */
    uint8_t  need_open;      /* after a reset, ignore closures until both eyes read open */
    uint32_t ep_start_ms;
    uint32_t both_start_ms;
    /* diagnostics for the episode that just fired or ended */
    uint8_t  miss;           /* eye_miss_t, set when an episode ends with no event */
    uint32_t ep_ms;          /* how long the episode has lasted */
    float    peak[2];        /* highest closure fraction of each eye this episode */
} eye_t;

void        eye_init(eye_t *e);

/* Set calibration for one eye. Returns 0 if the open/closed gap is too small. */
int         eye_set_levels(eye_t *e, int ch, float open_level, float closed_level);

/* Process one sample pair (12-bit ADC counts). Returns at most one event. */
eye_event_t eye_process(eye_t *e, uint16_t left, uint16_t right, uint32_t now_ms);

static inline int eye_any_closed(const eye_t *e) { return e->ch[0].closed || e->ch[1].closed; }

/* Clear episode state, e.g. after calibration. */
void        eye_reset_episode(eye_t *e);

const char *eye_miss_name(int miss);

#endif
