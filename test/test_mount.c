/* Head tracking with the IMU mounted the way it is on the glasses, from a
 * recording while wearing them (Dec 10): gravity at rest along sensor
 * (0.27, -0.37, 0.89), and nodding turns the head about sensor
 * (-0.95, 0.06, 0.31) chin down / (0.96, 0.17, -0.22) chin up.
 * The firmware only gets config.h's PTR_LEFT; these are the true axes. */
#include "head.h"
#include "config.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static int failures;
#define CHECK(c, ...) do { if (!(c)) { failures++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static float U[3], L[3], F[3];      /* true head axes in sensor coordinates */

static void norm(float v[3]) { float n = sqrtf(v[0]*v[0]+v[1]*v[1]+v[2]*v[2]); for (int i = 0; i < 3; i++) v[i] /= n; }

static void axes(void)
{
    float g[3] = { 0.24f, -0.33f, 0.80f };     /* measured at rest, glasses on */
    float l[3] = { -0.955f, -0.055f, 0.265f }; /* measured nod axis */
    norm(g);
    float d = l[0]*g[0] + l[1]*g[1] + l[2]*g[2];
    for (int i = 0; i < 3; i++) { U[i] = g[i]; L[i] = l[i] - d * g[i]; }
    norm(L);
    F[0] = L[1]*U[2] - L[2]*U[1];
    F[1] = L[2]*U[0] - L[0]*U[2];
    F[2] = L[0]*U[1] - L[1]*U[0];
}

/* Sample for a head pitched (chin down +) and rolled (right ear down +),
 * turning at the given head-frame rates (dps). */
static imu_sample_t pose(float pitch, float roll, const float rate_head[3])
{
    float p = pitch / 57.29578f, r = roll / 57.29578f;
    float a[3] = { -sinf(p), sinf(r) * cosf(p), cosf(r) * cosf(p) };  /* world up in head frame */
    imu_sample_t s;
    for (int i = 0; i < 3; i++) {
        s.acc[i] = F[i]*a[0] + L[i]*a[1] + U[i]*a[2];
        s.gyr[i] = F[i]*rate_head[0] + L[i]*rate_head[1] + U[i]*rate_head[2] + 0.8f;  /* + gyro bias */
    }
    return s;
}

static void hold(head_t *h, float pitch, float roll, float secs, uint32_t *now)
{
    static const float still[3] = { 0, 0, 0 };
    for (int i = 0; i < secs * 50; i++) {
        imu_sample_t s = pose(pitch, roll, still);
        *now += 20;
        head_update(h, &s, 0.02f, *now);
    }
}

static void neutral(head_t *h, float pitch, float roll)
{
    static const float still[3] = { 0, 0, 0 };
    imu_sample_t s = pose(pitch, roll, still);
    float acc[3], gyr[3];
    head_map(&s, acc, gyr);
    head_set_frame_neutral(h, acc, gyr);
}

int main(void)
{
    axes();
    head_t h;
    uint32_t now = 1000;
    head_init(&h);
    neutral(&h, 0, 0);
    hold(&h, 0, 0, 2, &now);
    CHECK(fabsf(head_rel_pitch(&h)) < 1 && fabsf(head_rel_roll(&h)) < 1,
          "at rest: pitch %.1f roll %.1f, want 0 0", head_rel_pitch(&h), head_rel_roll(&h));

    hold(&h, 12, 0, 5, &now);
    CHECK(fabsf(head_rel_pitch(&h) - 12) < 1.5f && fabsf(head_rel_roll(&h)) < 1.5f,
          "chin down 12: pitch %.1f roll %.1f", head_rel_pitch(&h), head_rel_roll(&h));
    hold(&h, -12, 0, 5, &now);
    CHECK(fabsf(head_rel_pitch(&h) + 12) < 1.5f, "chin up 12: pitch %.1f", head_rel_pitch(&h));
    hold(&h, 0, 15, 5, &now);
    CHECK(fabsf(head_rel_roll(&h) - 15) < 1.5f && fabsf(head_rel_pitch(&h)) < 1.5f,
          "right ear down 15: pitch %.1f roll %.1f", head_rel_pitch(&h), head_rel_roll(&h));
    hold(&h, 0, -15, 5, &now);
    CHECK(fabsf(head_rel_roll(&h) + 15) < 1.5f, "left ear down 15: roll %.1f", head_rel_roll(&h));

    /* Gyro axes: nodding is rate[1], turning is rate[2]. */
    float nod[3] = { 0, 50, 0 }, turn[3] = { 0, 0, 50 };
    imu_sample_t s = pose(0, 0, nod);
    head_update(&h, &s, 0.02f, now += 20);
    CHECK(fabsf(h.rate[1] - 50) < 2 && fabsf(h.rate[2]) < 2, "nod: rate %.1f %.1f %.1f", h.rate[0], h.rate[1], h.rate[2]);
    s = pose(0, 0, turn);
    head_update(&h, &s, 0.02f, now += 20);
    CHECK(fabsf(h.rate[2] - 50) < 2 && fabsf(h.rate[1]) < 2, "turn: rate %.1f %.1f %.1f", h.rate[0], h.rate[1], h.rate[2]);

    /* Calibrated while slouched 20 deg chin down: that becomes zero, and
     * a further 10 deg reads as 10, with no wrap. */
    head_init(&h);
    neutral(&h, 20, 0);
    hold(&h, 20, 0, 2, &now);
    CHECK(fabsf(head_rel_pitch(&h)) < 1, "slouched rest: pitch %.1f", head_rel_pitch(&h));
    hold(&h, 30, 0, 5, &now);
    CHECK(fabsf(head_rel_pitch(&h) - 10) < 1.5f, "slouched +10: pitch %.1f", head_rel_pitch(&h));

    /* z (recenter) while tilted makes that pose the new zero. */
    hold(&h, 5, 8, 5, &now);
    head_recenter(&h);
    hold(&h, 5, 8, 2, &now);
    CHECK(fabsf(head_rel_pitch(&h)) < 1 && fabsf(head_rel_roll(&h)) < 1,
          "after recenter: pitch %.1f roll %.1f", head_rel_pitch(&h), head_rel_roll(&h));

    /* y flips up/down only, before and after a recenter rebuilds the frame. */
    head_init(&h);
    neutral(&h, 0, 0);
    hold(&h, 0, 0, 2, &now);
    head_flip_vertical(&h);
    head_recenter(&h);
    hold(&h, 12, 15, 5, &now);
    CHECK(fabsf(head_rel_pitch(&h) - 12) < 1.5f && fabsf(head_rel_roll(&h) - 15) < 1.5f,
          "flipped frame: pitch %.1f roll %.1f, want 12 15", head_rel_pitch(&h), head_rel_roll(&h));
    {
        int8_t dx, dy, wh, pn;
        h.acc_x = h.acc_y = 0;
        head_motion(&h, 0.1f, 0, &dx, &dy, &wh, &pn);
        CHECK(dx > 0 && dy < 0, "flipped: chin down + right ear gave dx %d dy %d, want right and up", dx, dy);
        head_flip_vertical(&h);
        h.acc_x = h.acc_y = 0;
        head_motion(&h, 0.1f, 0, &dx, &dy, &wh, &pn);
        CHECK(dx > 0 && dy > 0, "unflipped: dx %d dy %d, want right and down", dx, dy);
    }

    /* Shaking pauses and double-nodding toggles scroll; on this mounting
     * the old axis map swapped the two. */
    {
        int shakes = 0, nods = 0;
        head_init(&h);
        neutral(&h, 0, 0);
        hold(&h, 0, 0, 2, &now);
        for (int k = 0; k < 6; k++) {
            float turn2[3] = { 0, 0, (k & 1) ? -150.0f : 150.0f };
            for (int i = 0; i < 8; i++) {
                imu_sample_t s2 = pose(0, 0, turn2);
                head_event_t ev = head_update(&h, &s2, 0.02f, now += 20);
                shakes += ev == HEAD_EV_SHAKE;
                nods += ev == HEAD_EV_DOUBLE_NOD;
            }
        }
        CHECK(shakes >= 1 && nods == 0, "head shake: %d shakes, %d double nods", shakes, nods);

        shakes = nods = 0;
        hold(&h, 0, 0, 2, &now);
        for (int k = 0; k < 4; k++) {
            float nod2[3] = { 0, (k & 1) ? -150.0f : 150.0f, 0 };
            for (int i = 0; i < 8; i++) {
                imu_sample_t s2 = pose(0, 0, nod2);
                head_event_t ev = head_update(&h, &s2, 0.02f, now += 20);
                shakes += ev == HEAD_EV_SHAKE;
                nods += ev == HEAD_EV_DOUBLE_NOD;
            }
        }
        CHECK(nods >= 1 && shakes == 0, "double nod: %d shakes, %d double nods", shakes, nods);
    }

    /* n: learning the axis while nodding DOWN first must not turn up/down
     * around, and the recenter waits until the head is still. */
    {
        head_init(&h);
        neutral(&h, 0, 0);
        hold(&h, 0, 0, 3, &now);
        head_learn_start(&h, now);
        int ok = 0;
        float p = 0;
        for (int i = 0; i < 30; i++) {          /* chin down at 60 dps for 0.6 s */
            float r[3] = { 0, 60, 0 };
            p += 60 * 0.02f;
            imu_sample_t s2 = pose(p, 0, r);
            ok |= head_update(&h, &s2, 0.02f, now += 20) == HEAD_EV_AXIS_OK;
        }
        for (int i = 0; i < 30; i++) {          /* and back up */
            float r[3] = { 0, -60, 0 };
            p -= 60 * 0.02f;
            imu_sample_t s2 = pose(p, 0, r);
            head_update(&h, &s2, 0.02f, now += 20);
        }
        CHECK(ok, "axis not learned from a nod");
        CHECK(h.recenter_when_still, "recentered mid-nod");
        hold(&h, 0, 0, 3, &now);
        CHECK(!h.recenter_when_still, "never recentered after the nod");
        hold(&h, 12, 0, 5, &now);
        CHECK(fabsf(head_rel_pitch(&h) - 12) < 1.5f && fabsf(head_rel_roll(&h)) < 1.5f,
              "after learning: chin down 12 gave pitch %.1f roll %.1f", head_rel_pitch(&h), head_rel_roll(&h));
    }

    /* Pointer mode (the default): turning right moves right, chin down moves down. */
    {
        struct { float r[3]; int wx, wy; const char *what; } cases[] = {
            { { 0, 0, -60 },  1,  0, "turn right" },
            { { 0, 0,  60 }, -1,  0, "turn left" },
            { { 0, 60, 0 },   0,  1, "chin down" },
            { { 0, -60, 0 },  0, -1, "chin up" },
        };
        for (int c = 0; c < 4; c++) {
            head_init(&h);
            h.ptr = 1;
            neutral(&h, 0, 0);
            hold(&h, 0, 0, 3, &now);
            int sx = 0, sy = 0;
            for (int i = 0; i < 10; i++) {
                imu_sample_t s2 = pose(0, 0, cases[c].r);
                head_update(&h, &s2, 0.02f, now += 20);
                int8_t dx, dy, wh, pn;
                head_point(&h, 0.02f, 0, &dx, &dy, &wh, &pn);
                sx += dx;
                sy += dy;
            }
            int ok = (cases[c].wx ? sx * cases[c].wx > 20 : abs(sx) < 10) &&
                     (cases[c].wy ? sy * cases[c].wy > 20 : abs(sy) < 10);
            CHECK(ok, "pointer %s: dx %d dy %d", cases[c].what, sx, sy);
        }
    }

    printf(failures ? "%d FAILED\n" : "mount: ALL PASSED\n", failures);
    return failures != 0;
}
