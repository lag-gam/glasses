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
    EYE_EV_BLINK2,
    EYE_EV_BLINK3,
    EYE_EV_BOTH_LONG,
    EYE_EV_ARM_LEFT,
    EYE_EV_ARM_RIGHT,
} eye_event_t;

enum { EYE_L = 0, EYE_R = 1 };

typedef struct {
    float    open_level;     /* ADC counts with eye open (tracked slowly) */
    float    closed_level;   /* ADC counts with eye closed */
    float    frac;           /* last closure fraction, 0 = open, 1 = closed */
    uint8_t  closed;         /* debounced state */
    uint8_t  pending;        /* samples the raw state has disagreed with 'closed' */
    uint32_t changed_ms;     /* time of last debounced change */
    uint8_t  lrn;
    int8_t   in,skip;
    float    pk,nz,thr,pv,span;
    float    rg[6];
    uint8_t  ri,rn;
    uint32_t x0,ref_ms,skip_ms,fol_ms;
} eye_ch_t;

typedef struct {
    eye_ch_t ch[2];
    uint8_t  in_episode;
    uint8_t  fired;          /* this episode already produced its event */
    uint8_t  both_seen;      /* both eyes have been closed at once */
    uint8_t  synced;         /* ...and they closed within BLINK_SYNC_MS */
    uint8_t  mask;           /* bit0 left, bit1 right: eyes closed at any point this episode */
    uint32_t ep_start_ms;
    uint32_t both_start_ms;
    uint8_t  seq,tm;
    uint32_t seq_ms;
} eye_t;

void        eye_init(eye_t *e);

/* Set calibration for one eye. Returns 0 if the open/closed gap is too small. */
int         eye_set_levels(eye_t *e, int ch, float open_level, float closed_level);

/* Process one sample pair (12-bit ADC counts). Returns at most one event. */
eye_event_t eye_process(eye_t *e, uint16_t left, uint16_t right, uint32_t now_ms);

static inline int eye_any_closed(const eye_t *e) { return e->ch[0].closed || e->ch[1].closed; }
static inline int eye_ready(const eye_t *e){return e->ch[0].lrn>=2||e->ch[1].lrn>=2;}
static inline int eye_both(const eye_t *e){return e->ch[0].lrn>=2&&e->ch[1].lrn>=2;}
static inline void eye_mute(eye_t *e){e->in_episode=1;e->fired=4;e->seq=0;}

/* Clear episode state, e.g. after calibration. */
void        eye_reset_episode(eye_t *e);

#endif
