/*
 * ringtrak.c -- RingTrak 0.01: pitch-tracking ring modulator, MS-70CDR.
 *
 * The input is multiplied by a carrier. With Track On the carrier follows the
 * played note at the interval set by Pitch (unison, fifths, octaves...), so
 * the ring sidebands stay in key; with Track Off it sits at a fixed note.
 * 5 knobs:
 *   Track  (params[5]) - Off / On
 *   Pitch  (params[6]) - On: value-36 semitones from the played note.
 *                        Off: C1 (32.7 Hz) + value semitones, up to C7.
 *   Wave   (params[7]) - Square / Triangle / Saw / Sine
 *   Dry    (params[8]) - dry level
 *   Effect (params[9]) - ring level
 *
 * Pitch detector: mono sum -> DC blocker -> two one-pole low-passes whose
 * cutoff follows the tracked note (keeps harmonics from adding crossings) ->
 * rising zero-crossings with hysteresis at a quarter of the envelope, timed to
 * a fraction of a sample by interpolation. A new period is accepted when it
 * agrees with the tracked one within 12%, or when two candidates in a row
 * agree with each other (rejects single octave slips). Below the gate the
 * last note is held.
 *
 * Safe-DSP: no math lib (sine is Klang's polynomial, 2^x is an IEEE-754
 * exponent plus a polynomial), no runtime divide (bit-trick reciprocal plus
 * Newton steps), no switch or int jump tables (the wave is a weighted sum of
 * all four shapes), no static or stack arrays. State lives in the ctx[3]
 * arena. ctx[11]/ctx[12] magic shuttle preserved.
 */

#include <stdint.h>

#include "../../airwindows/common/zoom_params.h"
#include "ringtrak_params.h"

#ifndef RINGTRAK_AUDIO_FUNC
#define RINGTRAK_AUDIO_FUNC Fx_DLY_RingTrak
#endif

#define RINGTRAK_DO_PRAGMA(x) _Pragma(#x)
#define RINGTRAK_EXPAND_PRAGMA(x) RINGTRAK_DO_PRAGMA(x)
#define RINGTRAK_CODE_SECTION(f) RINGTRAK_EXPAND_PRAGMA(CODE_SECTION(f, ".audio"))

RINGTRAK_CODE_SECTION(RINGTRAK_AUDIO_FUNC)

#define ZDL_PTR(type, word) ((type)(uintptr_t)(word))

#define RT_MAGIC   0x52545243u   /* 'RTRC' */
#define RT_VERSION 1u

#define RT_SR          44100.0f
#define RT_TWO_PI      6.28318530718f
#define RT_PI          3.14159265359f
#define RT_FIXED_BASE  (32.7031956626f / 44100.0f)  /* C1, cycles per sample */
#define RT_PITCH_MID   36.0f                        /* Track On: unison */
#define RT_PERIOD_MIN  27.5f                        /* ~1600 Hz */
#define RT_PERIOD_MAX  1575.0f                      /* ~28 Hz */
#define RT_PERIOD_INIT 400.9f                       /* 110 Hz until a note is heard */
#define RT_AGREE       0.12f                        /* period agreement window */
#define RT_GATE        0.002f                       /* envelope below this: hold */
#define RT_HYST        0.25f                        /* hysteresis, fraction of envelope */
#define RT_ENV_DECAY   0.9995f
#define RT_DC_COEF     0.995f                       /* ~35 Hz DC blocker */
#define RT_GLIDE       0.002f                       /* carrier glide, ~11 ms */
#define RT_INC_MAX     0.45f                        /* carrier below Nyquist */

typedef union { float f; uint32_t u; } RtBits;

typedef struct RingTrakState {
    uint32_t magic;
    uint32_t version;
    uint32_t initialized;
    uint32_t pad;
    float phase;        /* carrier phase, 0..1 */
    float inc;          /* carrier cycles per sample, glided */
    float dcX, dcY;     /* detector DC blocker */
    float lp1, lp2;     /* detector low-passes */
    float env;          /* detector envelope */
    float prev;         /* previous filtered detector sample */
    float elapsed;      /* samples since the last accepted crossing */
    float armed;        /* 1 once the signal has gone below -threshold */
    float period;       /* tracked period, samples */
    float cand;         /* last candidate that disagreed with period */
    float wlX, wlY;     /* wet DC blockers (ring at unison makes DC) */
    float wrX, wrY;
} RingTrakState;

static inline float rt_abs(float x) { return x < 0.0f ? -x : x; }

/* 1/x for x > 0: bit-trick seed, three Newton steps (full float precision). */
static inline float rt_recip(float x)
{
    RtBits b;
    b.f = x;
    b.u = 0x7EF311C3u - b.u;
    float y = b.f;
    y = y * (2.0f - x * y);
    y = y * (2.0f - x * y);
    y = y * (2.0f - x * y);
    return y;
}

/* 2^x for |x| < 100: integer part in the exponent field, fraction by polynomial. */
static inline float rt_exp2(float x)
{
    int i = (int)x;
    if ((float)i > x) i -= 1;
    float f = x - (float)i;
    float p = 1.0f + f * (0.69314718f + f * (0.24022651f + f * (0.05550411f + f * 0.00961813f)));
    RtBits b;
    b.u = (uint32_t)(i + 127) << 23;
    return p * b.f;
}

/* sine of 2*pi*ph for ph in 0..1 (Klang's parabola, one correction step). */
static inline float rt_sine(float ph)
{
    float x = RT_TWO_PI * ph - RT_PI;
    float y = 1.2732395447f * x - 0.4052847346f * x * rt_abs(x);
    return -(y + 0.225f * (y * rt_abs(y) - y));
}

/* polyBLEP residual at phase t (0..1) for a step of size 2, increment dt. */
static inline float rt_blep(float t, float dt, float invDt)
{
    float x;
    if (t < dt) {
        x = t * invDt;
        return x + x - x * x - 1.0f;
    }
    if (t > 1.0f - dt) {
        x = (t - 1.0f) * invDt;
        return x * x + x + x + 1.0f;
    }
    return 0.0f;
}

static inline int rt_step(float raw, float fallbackNorm)
{
    return (int)(zoom_param_norm01(raw, fallbackNorm) * 100.0f + 0.5f);
}

void RINGTRAK_AUDIO_FUNC(unsigned int *ctx)
{
    float *params = ZDL_PTR(float *, ctx[1]);
    float *fxBuf  = ZDL_PTR(float *, ctx[5]);

    unsigned int *magicSrc = ZDL_PTR(unsigned int *, ctx[12]);
    unsigned int *magicDst = ZDL_PTR(unsigned int *, *(unsigned int *)ZDL_PTR(unsigned int *, ctx[11]));
    *magicDst = *magicSrc;

    if (params[0] < 0.5f) return;

    volatile unsigned int *desc = ZDL_PTR(volatile unsigned int *, ctx[3]);
    if (!desc) return;
    uintptr_t base = (uintptr_t)desc[0];
    uintptr_t end  = (uintptr_t)desc[1];
    if (base == 0u || end <= base) return;
    if ((base & 3u) != 0u) return;
    if (end - base < (uintptr_t)sizeof(RingTrakState)) return;

    RingTrakState *st = (RingTrakState *)base;
    if (st->magic != RT_MAGIC || st->version != RT_VERSION || !st->initialized) {
        st->magic = RT_MAGIC;
        st->version = RT_VERSION;
        st->phase = 0.0f;
        st->inc = RT_FIXED_BASE * 8.0f;
        st->dcX = st->dcY = 0.0f;
        st->lp1 = st->lp2 = 0.0f;
        st->env = 0.0f;
        st->prev = 0.0f;
        st->elapsed = 0.0f;
        st->armed = 0.0f;
        st->period = RT_PERIOD_INIT;
        st->cand = 0.0f;
        st->wlX = st->wlY = st->wrX = st->wrY = 0.0f;
        st->initialized = 1u;
    }

    /* Controls. Stepped knobs read round(norm * 100), like Stasis. */
    float trackOn = rt_step(params[RINGTRAK_TRACK_SLOT], RINGTRAK_TRACK_DEFAULT_NORM) >= 1 ? 1.0f : 0.0f;
    float pitch   = (float)rt_step(params[RINGTRAK_PITCH_SLOT], RINGTRAK_PITCH_DEFAULT_NORM);
    int wave      = rt_step(params[RINGTRAK_WAVE_SLOT], RINGTRAK_WAVE_DEFAULT_NORM);
    float dry     = zoom_param_norm01(params[RINGTRAK_DRY_SLOT], RINGTRAK_DRY_DEFAULT_NORM);
    float effect  = zoom_param_norm01(params[RINGTRAK_EFFECT_SLOT], RINGTRAK_EFFECT_DEFAULT_NORM);
    if (pitch > 72.0f) pitch = 72.0f;

    float wSq  = (float)(wave <= 0);
    float wTri = (float)(wave == 1);
    float wSaw = (float)(wave == 2);
    float wSin = (float)(wave >= 3);

    float ratio    = rt_exp2((pitch - RT_PITCH_MID) * (1.0f / 12.0f));
    float fixedInc = RT_FIXED_BASE * rt_exp2(pitch * (1.0f / 12.0f));

    /* Detector low-pass follows the tracked note: cutoff ~1.4 x f0, 60..1200 Hz. */
    float f0 = RT_SR * rt_recip(st->period);
    float fc = 1.4f * f0;
    if (fc < 60.0f) fc = 60.0f;
    if (fc > 1200.0f) fc = 1200.0f;
    float lpG = fc * (RT_TWO_PI / RT_SR);

    float phase = st->phase, inc = st->inc;
    float dcX = st->dcX, dcY = st->dcY, lp1 = st->lp1, lp2 = st->lp2;
    float env = st->env, prev = st->prev, elapsed = st->elapsed, armed = st->armed;
    float period = st->period, cand = st->cand;
    float wlX = st->wlX, wlY = st->wlY, wrX = st->wrX, wrY = st->wrY;

    float dt = inc > 0.0005f ? inc : 0.0005f;
    float invDt = rt_recip(dt);

    int i;
    for (i = 0; i < 8; i++) {
        float inL = fxBuf[i];
        float inR = fxBuf[i + 8];

        /* --- detector --- */
        float m = 0.5f * (inL + inR);
        dcY = RT_DC_COEF * (dcY + m - dcX);
        dcX = m;
        lp1 += lpG * (dcY - lp1);
        lp2 += lpG * (lp1 - lp2);
        float d = lp2;

        float a = rt_abs(d);
        env = a > env ? a : env * RT_ENV_DECAY;
        float thr = RT_HYST * env;

        elapsed += 1.0f;
        if (elapsed > 2000.0f) elapsed = 2000.0f;
        if (d < -thr) armed = 1.0f;

        if (armed > 0.5f && prev < 0.0f && d >= 0.0f && env > RT_GATE) {
            float frac = prev * rt_recip(prev - d);        /* 0..1 past the previous sample */
            float p = elapsed - (1.0f - frac);
            elapsed = 1.0f - frac;
            armed = 0.0f;
            if (p >= RT_PERIOD_MIN && p <= RT_PERIOD_MAX) {
                if (rt_abs(p - period) < RT_AGREE * period) {
                    period += 0.5f * (p - period);
                    cand = 0.0f;
                } else if (cand > 0.0f && rt_abs(p - cand) < RT_AGREE * cand) {
                    period = p;                             /* two in a row agree: new note */
                    cand = 0.0f;
                } else {
                    cand = p;
                }
            }
        }
        prev = d;

        /* --- carrier --- */
        float trackInc = ratio * rt_recip(period);
        float target = trackOn * trackInc + (1.0f - trackOn) * fixedInc;
        if (target > RT_INC_MAX) target = RT_INC_MAX;
        inc += RT_GLIDE * (target - inc);

        float ph2 = phase + 0.5f;
        if (ph2 >= 1.0f) ph2 -= 1.0f;
        float sq  = (phase < 0.5f ? 1.0f : -1.0f) + rt_blep(phase, dt, invDt) - rt_blep(ph2, dt, invDt);
        float saw = 2.0f * phase - 1.0f - rt_blep(phase, dt, invDt);
        float tri = 4.0f * rt_abs(phase - 0.5f) - 1.0f;
        float sn  = rt_sine(phase);
        float c = wSq * sq + wTri * tri + wSaw * saw + wSin * sn;

        phase += inc;
        if (phase >= 1.0f) phase -= 1.0f;

        /* --- ring, DC-blocked, then levels --- */
        float rL = inL * c, rR = inR * c;
        wlY = RT_DC_COEF * (wlY + rL - wlX); wlX = rL;
        wrY = RT_DC_COEF * (wrY + rR - wrX); wrX = rR;
        fxBuf[i]     = dry * inL + effect * wlY;
        fxBuf[i + 8] = dry * inR + effect * wrY;
    }

    st->phase = phase; st->inc = inc;
    st->dcX = dcX; st->dcY = dcY; st->lp1 = lp1; st->lp2 = lp2;
    st->env = env; st->prev = prev; st->elapsed = elapsed; st->armed = armed;
    st->period = period; st->cand = cand;
    st->wlX = wlX; st->wlY = wlY; st->wrX = wrX; st->wrY = wrY;
}
