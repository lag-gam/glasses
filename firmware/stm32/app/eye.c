#include "eye.h"
#include "config.h"

#include <math.h>
#include <string.h>

/* Placeholder levels until the user calibrates: assumes the output drops
 * when the lid closes, as seen on the bench. Calibrate before real use. */
#define DEFAULT_OPEN    2600.0f
#define DEFAULT_CLOSED  1400.0f

void eye_init(eye_t *e)
{
    memset(e, 0, sizeof(*e));
    for (int i = 0; i < 2; i++) {
        e->ch[i].open_level = DEFAULT_OPEN;
        e->ch[i].closed_level = DEFAULT_CLOSED;
    }
    e->need_open = 1;
}

int eye_set_levels(eye_t *e, int ch, float open_level, float closed_level)
{
    if (fabsf(open_level - closed_level) < (float)EYE_MIN_SPAN_COUNTS)
        return 0;
    e->ch[ch].open_level = open_level;
    e->ch[ch].closed_level = closed_level;
    e->ch[ch].closed = 0;
    e->ch[ch].pending = 0;
    return 1;
}

const char *eye_miss_name(int miss)
{
    switch (miss) {
    case EYE_MISS_WINK_SHORT:   return "wink too short";
    case EYE_MISS_WINK_LONG:    return "wink too long";
    case EYE_MISS_TOOK_TURNS:   return "eyes took turns";
    case EYE_MISS_NOT_TOGETHER: return "both closed, not together";
    case EYE_MISS_HOLD_SHORT:   return "both closed, opened before hold";
    default:                    return "none";
    }
}

void eye_reset_episode(eye_t *e)
{
    e->miss = EYE_MISS_NONE;
    e->need_open = 1;
    e->in_episode = 0;
    e->fired = 0;
    e->both_seen = 0;
    e->synced = 0;
}

static void update_channel(eye_ch_t *c, uint16_t raw, uint32_t now)
{
    float v = (float)raw;
    float span = c->closed_level - c->open_level;
    float frac = (v - c->open_level) / span;
    c->frac = frac;

    int want;
    if (c->closed)
        want = frac > EYE_OPEN_FRAC;          /* stay closed until clearly open */
    else
        want = frac > EYE_CLOSE_FRAC;

    if (want != c->closed) {
        if (++c->pending >= EYE_DEBOUNCE_SAMPLES) {
            c->closed = (uint8_t)want;
            c->pending = 0;
            c->changed_ms = now;
        }
    } else {
        c->pending = 0;
    }

    /* Track slow drift (ambient IR, frame shifting) while clearly open.
     * Shift both levels so the span is kept. */
    if (!c->closed && frac < 0.25f && frac > -0.5f) {
        float d = (v - c->open_level) / (float)(1u << EYE_BASELINE_SHIFT);
        c->open_level += d;
        c->closed_level += d;
    }
}

eye_event_t eye_process(eye_t *e, uint16_t left, uint16_t right, uint32_t now)
{
    update_channel(&e->ch[EYE_L], left, now);
    update_channel(&e->ch[EYE_R], right, now);

    const int L = e->ch[EYE_L].closed;
    const int R = e->ch[EYE_R].closed;

    /* After arming or calibrating, a sensor that reads "closed" (mis-aimed,
     * or the eyes still shut from calibration) must not click: wait until
     * both eyes have read open once. */
    if (e->need_open) {
        if (L || R)
            return EYE_EV_NONE;
        e->need_open = 0;
    }

    if (!e->in_episode) {
        if (!L && !R)
            return EYE_EV_NONE;
        e->in_episode = 1;
        e->fired = 0;
        e->both_seen = 0;
        e->synced = 0;
        e->mask = 0;
        e->ep_start_ms = now;
        e->peak[0] = e->peak[1] = 0.0f;
    }
    e->mask |= (uint8_t)(L | (R << 1));
    e->ep_ms = now - e->ep_start_ms;
    for (int i = 0; i < 2; i++)
        if (e->ch[i].frac > e->peak[i])
            e->peak[i] = e->ch[i].frac;

    if (L && R && !e->both_seen) {
        e->both_seen = 1;
        e->both_start_ms = now;
        e->synced = (now - e->ep_start_ms) <= BLINK_SYNC_MS;
    }

    if (!L && !R) {                           /* episode over */
        eye_event_t ev = EYE_EV_NONE;
        if (!e->fired && e->both_seen && e->synced &&
            (now - e->ep_start_ms) <= BLINK_MAX_MS)
            ev = EYE_EV_BLINK;
        else if (!e->fired)
            e->miss = e->both_seen ? (e->synced ? EYE_MISS_HOLD_SHORT : EYE_MISS_NOT_TOGETHER)
                    : e->mask == 3u ? EYE_MISS_TOOK_TURNS : EYE_MISS_WINK_SHORT;
        e->in_episode = 0;
        return ev;
    }

    if (e->fired)
        return EYE_EV_NONE;

    uint32_t dur = now - e->ep_start_ms;

    if (e->both_seen) {
        if (e->synced && L && R && (now - e->both_start_ms) >= DRAG_HOLD_MS) {
            e->fired = 1;
            return EYE_EV_BOTH_HOLD;
        }
        return EYE_EV_NONE;                   /* blink, or a messy wink: no event */
    }

    /* Wink: exactly one eye has been closed this episode, and it still is. */
    if (e->mask == 3u)
        return EYE_EV_NONE;                   /* eyes took turns: ambiguous */
    if (dur > WINK_MAX_MS) {
        e->fired = 1;                         /* rubbing an eye, etc. */
        e->miss = EYE_MISS_WINK_LONG;
        return EYE_EV_NONE;
    }
    if (dur >= WINK_MIN_MS) {
        e->fired = 1;
        return L ? EYE_EV_WINK_LEFT : EYE_EV_WINK_RIGHT;
    }
    return EYE_EV_NONE;
}
