/*
 * ringtrak.c -- RingTrak 0.03: pitch-tracking ring modulator, MS-70CDR.
 *
 * The input is multiplied by two carriers that follow the played note, each
 * at its own interval, so the ring sidebands stay in key.
 * 9 knobs (params[5..13]):
 *   Effect1 - level of carrier 1's ring signal
 *   Pitch1  - carrier 1: value-36 semitones from the played note
 *   Fine1   - 50 = no offset. Right: 0..+50 cents (stays in tune). Left: a
 *             constant 0.02..10 Hz above the carrier (the same beat rate on
 *             every note).
 *   Effect2, Pitch2, Fine2 - the same for carrier 2 (off at Effect2 0)
 *   Wave    - Sqr / Tri / Saw / Sine / Sub / Fold / S&H / Self, both carriers
 *   Shape   - bends the wave; 50 is the plain wave (see the wave code):
 *             Sqr pulse width, Tri skew, Saw square <- saw -> octave saw,
 *             Sine phase distortion, Sub sine <- mix -> sub-octave square,
 *             Fold fold depth, S&H steps <- smoothing, Self square <- smooth.
 *   Dry     - dry level
 * Self takes the carrier straight from the input (a comparator on the filtered
 * input), so it ignores Fine; Pitch picks octave down (<= -6 semitones),
 * unison, or octave up (>= +6).
 *
 * Pitch detector (the 0.01 tracker): mono sum -> DC blocker -> two one-pole
 * low-passes whose cutoff follows the tracked note (keeps harmonics from adding
 * crossings) -> rising zero-crossings with hysteresis at a quarter of the
 * envelope, timed to a fraction of a sample by interpolation. A reading within
 * 12% of the note moves it half way; a new note needs two readings in a row
 * that agree. Below the gate the last note is held. Each carrier glides to its
 * note in about 11 ms.
 *
 * Safe-DSP: no math lib (sine is Klang's polynomial, 2^x and log2 are IEEE-754
 * exponent tricks plus polynomials), no runtime divide (bit-trick reciprocal
 * plus Newton steps), no switch or int jump tables, no static or stack arrays.
 * State lives in the ctx[3] arena. ctx[11]/ctx[12] magic shuttle preserved.
 */

#include <stdint.h>

#include "ringtrak_params.h"

#ifndef RINGTRAK_AUDIO_FUNC
#define RINGTRAK_AUDIO_FUNC Fx_DLY_RingTrak
#endif

#define RINGTRAK_DO_PRAGMA(x) _Pragma(#x)
#define RINGTRAK_EXPAND_PRAGMA(x) RINGTRAK_DO_PRAGMA(x)
#define RINGTRAK_CODE_SECTION(f) RINGTRAK_EXPAND_PRAGMA(CODE_SECTION(f, ".audio"))

RINGTRAK_CODE_SECTION(RINGTRAK_AUDIO_FUNC)

/* Keep the audio path call-free, as 0.01/0.02 were (SAFE-DSP-RULES: helper-
 * heavy DSP paths): with two carriers the compiler starts outlining helpers
 * into .text, so force them inline. build.py refuses calls out of .audio. */
#pragma FUNC_ALWAYS_INLINE(rt_abs)
#pragma FUNC_ALWAYS_INLINE(rt_recip)
#pragma FUNC_ALWAYS_INLINE(rt_exp2)
#pragma FUNC_ALWAYS_INLINE(rt_log2)
#pragma FUNC_ALWAYS_INLINE(rt_sine)
#pragma FUNC_ALWAYS_INLINE(rt_blep)
#pragma FUNC_ALWAYS_INLINE(rt_ui)
#pragma FUNC_ALWAYS_INLINE(rt_step)
#pragma FUNC_ALWAYS_INLINE(rt_wrap)
#pragma FUNC_ALWAYS_INLINE(rt_voice)
#pragma FUNC_ALWAYS_INLINE(rt_osc)
#pragma FUNC_ALWAYS_INLINE(rt_osc_init)

#define ZDL_PTR(type, word) ((type)(uintptr_t)(word))

#define RT_MAGIC   0x52545243u   /* 'RTRC' */
#define RT_VERSION 3u            /* change whenever RingTrakState changes */

#define RT_SR          44100.0f
#define RT_TWO_PI      6.28318530718f
#define RT_PI          3.14159265359f
#define RT_PITCH_MID   36.0f                        /* unison */
#define RT_PERIOD_MIN  27.5f                        /* ~1600 Hz */
#define RT_PERIOD_MAX  1575.0f                      /* ~28 Hz */
#define RT_PERIOD_INIT 400.9f                       /* 110 Hz until a note is heard */
#define RT_AGREE       0.12f                        /* period agreement window */
#define RT_PULL        0.5f                         /* a reading moves a held note half way */
#define RT_GATE        0.002f                       /* envelope below this: hold */
#define RT_HYST        0.25f                        /* hysteresis, fraction of envelope */
#define RT_ENV_DECAY   0.9995f
#define RT_DC_COEF     0.995f                       /* ~35 Hz DC blocker */
#define RT_INC_MAX     0.45f                        /* carrier below Nyquist */
#define RT_INC_MIN     0.00001f
#define RT_FINE_HZ_MIN 0.02f                        /* Fine 49 */
#define RT_FINE_HZ_K   0.182975189f                 /* log2(500)/49: Fine 0 = 10 Hz */
#define RT_GLIDE_COEF  0.0157256153f                /* per 8-sample block: ~11 ms, the 0.01 glide */
#define RT_2_OVER_PI   0.636619772f

typedef union { float f; uint32_t u; } RtBits;

/* One carrier's running state. */
typedef struct RtOsc {
    float phase;        /* 0..1 */
    float subPh;        /* Sub: half-speed phase, 0..1 */
    float lgInc;        /* log2 of the glided increment */
    float inc;          /* cycles per sample */
    float sh, shT;      /* S&H level and target */
} RtOsc;

/* One carrier's per-block settings. */
typedef struct RtVoice {
    float level;
    float dt, invDt;
    float fold, shCoef;
    float selfUp, selfDown;
} RtVoice;

typedef struct RingTrakState {
    uint32_t magic;
    uint32_t version;
    uint32_t initialized;
    uint32_t rng;       /* S&H random state */
    float dcX, dcY;     /* detector DC blocker */
    float lp1, lp2;     /* detector low-passes */
    float env;          /* detector envelope */
    float prev;         /* previous filtered detector sample */
    float elapsed;      /* samples since the last crossing */
    float armed;        /* 1 once the signal has gone below -threshold */
    float period;       /* tracked period, samples */
    float cand;         /* last candidate that disagreed with period */
    float cnt;          /* agreeing candidates so far */
    float selfQ;        /* Self: comparator, +-1 */
    float selfDiv;      /* Self: comparator / 2, +-1 */
    float wlX, wlY;     /* wet DC blockers (ring at unison makes DC) */
    float wrX, wrY;
    RtOsc o1, o2;
    RtVoice v1, v2;     /* rebuilt every block; here, not on the stack (300 B limit) */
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

/* 2^x for |x| < 100: integer part in the exponent field, fraction by a
 * polynomial exact at 0 and 1 (0.01 cent; 0.01's Taylor one jumped 1.3 cents
 * just below whole numbers, which threw off small glide steps). */
static inline float rt_exp2(float x)
{
    int i = (int)x;
    if ((float)i > x) i -= 1;
    float f = x - (float)i;
    float p = 1.0f + f * (0.692995655f + f * (0.241565598f + f * (0.0517522761f + f * 0.0136864712f)));
    RtBits b;
    b.u = (uint32_t)(i + 127) << 23;
    return p * b.f;
}

/* log2(x) for normal x > 0: exponent field plus a polynomial (0.03 cent). */
static inline float rt_log2(float x)
{
    RtBits b;
    b.f = x;
    int e = (int)((b.u >> 23) & 255u) - 127;
    b.u = (b.u & 0x007FFFFFu) | 0x3F800000u;
    float f = b.f - 1.0f;
    float p = f * (1.4418258f + f * (-0.708682101f + f * (0.415421949f + f * (-0.194422672f + f * 0.0458855267f))));
    return (float)e + p;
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

/* Knob as its pedal value (0..max); out-of-range raw values use the default. */
static inline float rt_ui(float raw, float def)
{
    if (!(raw >= 0.0f && raw <= 100.0f)) return def;
    return raw <= 1.0f ? raw * 100.0f : raw;
}

static inline int rt_step(float raw, float def)
{
    return (int)(rt_ui(raw, def) + 0.5f);
}

static inline float rt_wrap(float ph)
{
    return ph >= 1.0f ? ph - 1.0f : (ph < 0.0f ? ph + 1.0f : ph);
}

/* One carrier's block settings: the tracked note at the Pitch interval, then
 * Fine (cents multiply, Hz add), glided in log2 so it is exact once settled. */
static inline void rt_voice(RtVoice *v, RtOsc *o, float level, float pitch, int fine,
                            float recipPeriod, float shape)
{
    if (pitch > 72.0f) pitch = 72.0f;
    float target = rt_exp2((pitch - RT_PITCH_MID) * (1.0f / 12.0f)) * recipPeriod;
    if (fine > 50) target *= rt_exp2((float)(fine - 50) * (1.0f / 1200.0f));
    if (fine < 50) target += (RT_FINE_HZ_MIN / RT_SR) * rt_exp2((float)(49 - fine) * RT_FINE_HZ_K);
    if (target > RT_INC_MAX) target = RT_INC_MAX;
    if (target < RT_INC_MIN) target = RT_INC_MIN;

    float lgT = rt_log2(target);
    o->lgInc += RT_GLIDE_COEF * (lgT - o->lgInc);
    float inc = target * rt_exp2(o->lgInc - lgT);
    if (inc > RT_INC_MAX) inc = RT_INC_MAX;
    o->inc = inc;

    v->level = level;
    v->dt = inc > 0.0005f ? inc : 0.0005f;
    v->invDt = rt_recip(v->dt);
    float fold = 1.0f + 7.0f * shape;                  /* Fold: less at high carriers (aliasing) */
    float foldMax = 0.08f * v->invDt;
    if (fold > foldMax) fold = foldMax;
    if (fold < 1.0f) fold = 1.0f;
    v->fold = fold;
    float shCoef = inc * rt_exp2(8.0f * (1.0f - shape));
    v->shCoef = shCoef > 1.0f ? 1.0f : shCoef;
    float semis = pitch - RT_PITCH_MID;
    v->selfUp = (float)(semis >= 6.0f);
    v->selfDown = (float)(semis <= -6.0f);
}

/* One carrier sample times its level, then advance the carrier. duty..sawK
 * depend on Shape only; d, env, selfQ, selfDiv come from the detector. */
static inline float rt_osc(RtOsc *o, const RtVoice *v, int wave, float shape,
                           float duty, float invP, float invQ, float pulseDc, float pdDc, float sawK,
                           float d, float env, float selfQ, float selfDiv, uint32_t *rng)
{
    float phase = o->phase, dt = v->dt, invDt = v->invDt;
    float c;
    if (wave == 0) {                                    /* Sqr: pulse, DC removed */
        float t2 = rt_wrap(phase - duty);
        c = (phase < duty ? 1.0f : -1.0f) + rt_blep(phase, dt, invDt) - rt_blep(t2, dt, invDt) - pulseDc;
    } else if (wave == 1) {                             /* Tri: peak moves with Shape */
        c = phase < duty ? 1.0f - 2.0f * phase * invP : -1.0f + 2.0f * (phase - duty) * invQ;
    } else if (wave == 2) {                             /* Saw +- the saw half a cycle on */
        float ph2 = rt_wrap(phase + 0.5f);
        c = 2.0f * phase - 1.0f - rt_blep(phase, dt, invDt)
          + sawK * (2.0f * ph2 - 1.0f - rt_blep(ph2, dt, invDt));
    } else if (wave == 3) {                             /* Sine, phase distorted */
        float w = phase < duty ? 0.5f * phase * invP : 0.5f + 0.5f * (phase - duty) * invQ;
        c = rt_sine(w) - pdDc;
    } else if (wave == 4) {                             /* Sub: sine and a square an octave down */
        float subPh = o->subPh;
        float s2 = rt_wrap(subPh + 0.5f);
        float hdt = 0.5f * dt, hinv = invDt + invDt;
        float sq = (subPh < 0.5f ? 1.0f : -1.0f) + rt_blep(subPh, hdt, hinv) - rt_blep(s2, hdt, hinv);
        c = (1.0f - shape) * rt_sine(phase) + shape * sq;
    } else if (wave == 5) {                             /* Fold: sin(pi/2 * fold * sine) */
        float x = 0.25f * v->fold * rt_sine(phase) + 4.0f;
        int xi = (int)x;
        c = rt_sine(x - (float)xi);
    } else if (wave == 6) {                             /* S&H: a new level each cycle */
        o->sh += v->shCoef * (o->shT - o->sh);
        c = o->sh;
    } else {                                            /* Self */
        float s = d * rt_recip(env > RT_GATE ? env : RT_GATE);
        float u = s, sq = selfQ;
        if (v->selfUp > 0.5f) {
            u = 2.0f * s * s - 1.0f;
            sq = u >= 0.0f ? 1.0f : -1.0f;
        }
        if (v->selfDown > 0.5f) {
            u = selfDiv * rt_abs(s);
            sq = selfDiv;
        }
        c = sq + shape * (u - sq);
    }

    phase += o->inc;
    if (phase >= 1.0f) {
        phase -= 1.0f;
        *rng = *rng * 1664525u + 1013904223u;
        o->shT = (float)(int)(*rng >> 9) * (1.0f / 4194304.0f) - 1.0f;
    }
    o->phase = phase;
    float subPh = o->subPh + 0.5f * o->inc;
    o->subPh = subPh >= 1.0f ? subPh - 1.0f : subPh;
    return v->level * c;
}

static inline void rt_osc_init(RtOsc *o)
{
    o->phase = 0.0f;
    o->subPh = 0.0f;
    o->inc = 1.0f / RT_PERIOD_INIT;
    o->lgInc = rt_log2(o->inc);
    o->sh = o->shT = 0.0f;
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
        st->rng = 0x2545F491u;
        st->dcX = st->dcY = 0.0f;
        st->lp1 = st->lp2 = 0.0f;
        st->env = 0.0f;
        st->prev = 0.0f;
        st->elapsed = 0.0f;
        st->armed = 0.0f;
        st->period = RT_PERIOD_INIT;
        st->cand = 0.0f;
        st->cnt = 0.0f;
        st->selfQ = 1.0f;
        st->selfDiv = 1.0f;
        st->wlX = st->wlY = st->wrX = st->wrY = 0.0f;
        rt_osc_init(&st->o1);
        rt_osc_init(&st->o2);
        st->initialized = 1u;
    }

    /* Controls, once per block. Stepped knobs read the pedal value, like Stasis. */
    float effect1 = 0.01f * rt_ui(params[RINGTRAK_EFFECT1_SLOT], (float)RINGTRAK_EFFECT1_UI_DEFAULT);
    float pitch1  = (float)rt_step(params[RINGTRAK_PITCH1_SLOT], (float)RINGTRAK_PITCH1_UI_DEFAULT);
    int fine1     = rt_step(params[RINGTRAK_FINE1_SLOT], (float)RINGTRAK_FINE1_UI_DEFAULT);
    float effect2 = 0.01f * rt_ui(params[RINGTRAK_EFFECT2_SLOT], (float)RINGTRAK_EFFECT2_UI_DEFAULT);
    float pitch2  = (float)rt_step(params[RINGTRAK_PITCH2_SLOT], (float)RINGTRAK_PITCH2_UI_DEFAULT);
    int fine2     = rt_step(params[RINGTRAK_FINE2_SLOT], (float)RINGTRAK_FINE2_UI_DEFAULT);
    int wave      = rt_step(params[RINGTRAK_WAVE_SLOT], (float)RINGTRAK_WAVE_UI_DEFAULT);
    float shape   = 0.01f * rt_ui(params[RINGTRAK_SHAPE_SLOT], (float)RINGTRAK_SHAPE_UI_DEFAULT);
    float dry     = 0.01f * rt_ui(params[RINGTRAK_DRY_SLOT], (float)RINGTRAK_DRY_UI_DEFAULT);
    if (wave > 7) wave = 7;

    /* Both carriers glide every block, so one that is off comes back in tune. */
    float recipPeriod = rt_recip(st->period);
    rt_voice(&st->v1, &st->o1, effect1, pitch1, fine1, recipPeriod, shape);
    rt_voice(&st->v2, &st->o2, effect2, pitch2, fine2, recipPeriod, shape);
    int on1 = effect1 > 0.0f, on2 = effect2 > 0.0f;

    /* Wave shaping that depends on Shape only. */
    float duty = 0.05f + 0.9f * shape;                 /* Sqr, Tri, Sine */
    float invP = rt_recip(duty), invQ = rt_recip(1.0f - duty);
    float pulseDc = duty + duty - 1.0f;
    float pdDc = pulseDc * RT_2_OVER_PI;
    float sawK = shape + shape - 1.0f;

    /* Detector low-pass follows the tracked note: cutoff ~1.4 x f0, 60..1200 Hz. */
    float f0 = RT_SR * recipPeriod;
    float fc = 1.4f * f0;
    if (fc < 60.0f) fc = 60.0f;
    if (fc > 1200.0f) fc = 1200.0f;
    float lpG = fc * (RT_TWO_PI / RT_SR);

    float dcX = st->dcX, dcY = st->dcY, lp1 = st->lp1, lp2 = st->lp2;
    float env = st->env, prev = st->prev, elapsed = st->elapsed, armed = st->armed;
    float period = st->period, cand = st->cand, cnt = st->cnt;
    float selfQ = st->selfQ, selfDiv = st->selfDiv;
    uint32_t rng = st->rng;
    float wlX = st->wlX, wlY = st->wlY, wrX = st->wrX, wrY = st->wrY;
    RtOsc o1 = st->o1, o2 = st->o2;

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
                    period += RT_PULL * (p - period);
                    cand = 0.0f;
                    cnt = 0.0f;
                } else if (cnt > 0.5f && rt_abs(p - cand) < RT_AGREE * cand) {
                    period = p;                             /* two readings agree: new note */
                    cand = 0.0f;
                    cnt = 0.0f;
                } else {
                    cand = p;
                    cnt = 1.0f;
                }
            }
        }
        prev = d;

        /* Self: comparator on the filtered input, and the same divided by two. */
        float q = selfQ;
        if (d > thr) q = 1.0f;
        if (d < -thr) q = -1.0f;
        if (q > selfQ) selfDiv = -selfDiv;
        selfQ = q;

        /* --- carriers, each scaled by its Effect level --- */
        float c = 0.0f;
        if (on1) c += rt_osc(&o1, &st->v1, wave, shape, duty, invP, invQ, pulseDc, pdDc, sawK, d, env, selfQ, selfDiv, &rng);
        if (on2) c += rt_osc(&o2, &st->v2, wave, shape, duty, invP, invQ, pulseDc, pdDc, sawK, d, env, selfQ, selfDiv, &rng);

        /* --- ring, DC-blocked, then levels --- */
        float rL = inL * c, rR = inR * c;
        wlY = RT_DC_COEF * (wlY + rL - wlX); wlX = rL;
        wrY = RT_DC_COEF * (wrY + rR - wrX); wrX = rR;
        fxBuf[i]     = dry * inL + wlY;
        fxBuf[i + 8] = dry * inR + wrY;
    }

    st->o1 = o1; st->o2 = o2;
    st->dcX = dcX; st->dcY = dcY; st->lp1 = lp1; st->lp2 = lp2;
    st->env = env; st->prev = prev; st->elapsed = elapsed; st->armed = armed;
    st->period = period; st->cand = cand; st->cnt = cnt;
    st->selfQ = selfQ; st->selfDiv = selfDiv;
    st->rng = rng;
    st->wlX = wlX; st->wlY = wlY; st->wrX = wrX; st->wrY = wrY;
}

/* --- knob value text (stock GetString ABI: value, 8-byte buffer; returns length) --- */

/* Decimal digits of 0 <= n <= 9999, no division. */
static inline int rt_put_uint(int n, char *out)
{
    int k = 0, d, started = 0, place;
    for (place = 1000; place >= 1; ) {
        d = 0;
        while (n >= place) { n -= place; d++; }
        if (d || started || place == 1) { out[k++] = (char)('0' + d); started = 1; }
        place = place == 1000 ? 100 : (place == 100 ? 10 : (place == 10 ? 1 : 0));
    }
    return k;
}

/* Fine: "0", "+12c", or the Hz offset ".05Hz", "2.8Hz", "10Hz". */
static inline int rt_fine_label(unsigned int value, char *out)
{
    int v = (int)value, k = 0;
    if (v == 50) {
        out[k++] = '0';
    } else if (v > 50) {
        out[k++] = '+';
        k += rt_put_uint(v - 50, out + k);
        out[k++] = 'c';
    } else {
        float hz = RT_FINE_HZ_MIN * rt_exp2((float)(49 - v) * RT_FINE_HZ_K);
        int h100 = (int)(hz * 100.0f + 0.5f);
        if (h100 < 100) {
            out[k++] = '.';
            if (h100 < 10) out[k++] = '0';
            k += rt_put_uint(h100, out + k);
        } else if (h100 < 995) {
            int h10 = (int)(hz * 10.0f + 0.5f), w = 0;
            while (h10 >= 10) { h10 -= 10; w++; }
            k += rt_put_uint(w, out + k);
            out[k++] = '.';
            out[k++] = (char)('0' + h10);
        } else {
            out[k++] = '1';
            out[k++] = '0';
        }
        out[k++] = 'H';
        out[k++] = 'z';
    }
    out[k] = 0;
    return k;
}

int ZDL_GetLabel_2(unsigned int value, char *out) { return rt_fine_label(value, out); }   /* Fine1 */
int ZDL_GetLabel_5(unsigned int value, char *out) { return rt_fine_label(value, out); }   /* Fine2 */
