/*
 * ringtrak.c -- RingTrak 0.02: pitch-tracking ring modulator, MS-70CDR.
 *
 * The input is multiplied by a carrier. With Track on the carrier follows the
 * played note at the interval set by Pitch, so the ring sidebands stay in key;
 * with Track Off it sits at a fixed note.
 * 9 knobs (params[5..13]):
 *   Track  - Off / Smth / Jump. Smth is the 0.01 tracker. Jump starts over at
 *            every pick and takes the first whole cycle of the new note.
 *   Pitch  - tracking: value-36 semitones from the played note.
 *            Off: C1 (32.7 Hz) + value semitones, up to C7.
 *   Fine   - 50 = no offset. Right: 0..+50 cents (stays in tune). Left: a
 *            constant 0.02..10 Hz above the carrier (the same beat rate on
 *            every note).
 *   Wave   - Sqr / Tri / Saw / Sine / Sub / Fold / S&H / Self
 *   Shape  - bends the wave; 50 is the plain wave (see the wave code):
 *            Sqr pulse width, Tri skew, Saw square <- saw -> octave saw,
 *            Sine phase distortion, Sub sine <- mix -> sub-octave square,
 *            Fold fold depth, S&H steps <- smoothing, Self square <- smooth.
 *   Glide  - 0 = instant, then 2 ms .. 2 s, even in pitch (portamento).
 *            26 (~11 ms) is the 0.01 glide.
 *   Lock   - evidence for a new note: 0..33 one reading, 34..67 two in a row
 *            agree (0.01), 68..100 three. Also how much one reading moves a
 *            held note: 2^(-Lock/50), 50 = half (0.01).
 *   Dry    - dry level
 *   Effect - ring level
 * Self takes the carrier straight from the input (a comparator on the filtered
 * input), so it ignores Track, Fine, Glide and Lock; Pitch picks octave down
 * (<= -6 semitones), unison, or octave up (>= +6).
 *
 * Pitch detector: mono sum -> DC blocker -> two one-pole low-passes whose
 * cutoff follows the tracked note (keeps harmonics from adding crossings) ->
 * rising zero-crossings with hysteresis at a quarter of the envelope, timed to
 * a fraction of a sample by interpolation. Below the gate the last note is
 * held. Jump adds a pick detector (a fast peak envelope jumping past a slow
 * one): the detector envelope restarts from the new note's level, the next
 * crossing restarts the period timer and the one after it sets
 * the note outright; the reading after that is skipped, because retuning the
 * low-pass to the new note shifts that one crossing.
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

#define ZDL_PTR(type, word) ((type)(uintptr_t)(word))

#define RT_MAGIC   0x52545243u   /* 'RTRC' */
#define RT_VERSION 2u            /* change whenever RingTrakState changes */

#define RT_SR          44100.0f
#define RT_TWO_PI      6.28318530718f
#define RT_PI          3.14159265359f
#define RT_FIXED_BASE  (32.7031956626f / 44100.0f)  /* C1, cycles per sample */
#define RT_PITCH_MID   36.0f                        /* tracking: unison */
#define RT_PERIOD_MIN  27.5f                        /* ~1600 Hz */
#define RT_PERIOD_MAX  1575.0f                      /* ~28 Hz */
#define RT_PERIOD_INIT 400.9f                       /* 110 Hz until a note is heard */
#define RT_AGREE       0.12f                        /* period agreement window */
#define RT_GATE        0.002f                       /* envelope below this: hold */
#define RT_HYST        0.25f                        /* hysteresis, fraction of envelope */
#define RT_ENV_DECAY   0.9995f
#define RT_DC_COEF     0.995f                       /* ~35 Hz DC blocker */
#define RT_INC_MAX     0.45f                        /* carrier below Nyquist */
#define RT_INC_MIN     0.00001f
#define RT_FINE_HZ_MIN 0.02f                        /* Fine 49 */
#define RT_FINE_HZ_K   0.182975189f                 /* log2(500)/49: Fine 0 = 10 Hz */
#define RT_GLIDE_L     0.100664487f                 /* log2(1000)/99: Glide 1..100 = 2 ms..2 s */
#define RT_GLIDE_K     0.000261713f                 /* 8 samples * log2(e) / 44100 */
#define RT_PICK_REL    0.9995f                      /* pick detector: fast peak release */
#define RT_PICK_SLOW   0.002f                       /* slow envelope, ~11 ms */
#define RT_PICK_RATIO  1.6f                         /* fast/slow jump that counts as a pick */
#define RT_PICK_MIN    0.01f                        /* and only above this level */
#define RT_PICK_HOLD   1323.0f                      /* 30 ms between picks */
#define RT_2_OVER_PI   0.636619772f

typedef union { float f; uint32_t u; } RtBits;

typedef struct RingTrakState {
    uint32_t magic;
    uint32_t version;
    uint32_t initialized;
    uint32_t rng;       /* S&H random state */
    float phase;        /* carrier phase, 0..1 */
    float subPh;        /* Sub: half-speed phase, 0..1 */
    float lgInc;        /* log2 of the glided carrier increment */
    float inc;          /* carrier cycles per sample */
    float dcX, dcY;     /* detector DC blocker */
    float lp1, lp2;     /* detector low-passes */
    float env;          /* detector envelope */
    float prev;         /* previous filtered detector sample */
    float elapsed;      /* samples since the last crossing */
    float armed;        /* 1 once the signal has gone below -threshold */
    float period;       /* tracked period, samples */
    float cand;         /* last candidate that disagreed with period */
    float cnt;          /* agreeing candidates so far */
    float fresh;        /* Jump: 2 = wait for a crossing, 1 = take the next period, -1 = skip one */
    float pickF, pickS; /* pick detector envelopes */
    float since;        /* samples since the last pick */
    float sh, shT;      /* S&H level and target */
    float selfQ;        /* Self: comparator, +-1 */
    float selfDiv;      /* Self: comparator / 2, +-1 */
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
        st->phase = 0.0f;
        st->subPh = 0.0f;
        st->inc = RT_FIXED_BASE * 8.0f;
        st->lgInc = rt_log2(st->inc);
        st->dcX = st->dcY = 0.0f;
        st->lp1 = st->lp2 = 0.0f;
        st->env = 0.0f;
        st->prev = 0.0f;
        st->elapsed = 0.0f;
        st->armed = 0.0f;
        st->period = RT_PERIOD_INIT;
        st->cand = 0.0f;
        st->cnt = 0.0f;
        st->fresh = 0.0f;
        st->pickF = st->pickS = 0.0f;
        st->since = 0.0f;
        st->sh = st->shT = 0.0f;
        st->selfQ = 1.0f;
        st->selfDiv = 1.0f;
        st->wlX = st->wlY = st->wrX = st->wrY = 0.0f;
        st->initialized = 1u;
    }

    /* Controls, once per block. Stepped knobs read the pedal value, like Stasis. */
    int track   = rt_step(params[RINGTRAK_TRACK_SLOT], (float)RINGTRAK_TRACK_UI_DEFAULT);
    float pitch = (float)rt_step(params[RINGTRAK_PITCH_SLOT], (float)RINGTRAK_PITCH_UI_DEFAULT);
    int fine    = rt_step(params[RINGTRAK_FINE_SLOT], (float)RINGTRAK_FINE_UI_DEFAULT);
    int wave    = rt_step(params[RINGTRAK_WAVE_SLOT], (float)RINGTRAK_WAVE_UI_DEFAULT);
    float shape = 0.01f * rt_ui(params[RINGTRAK_SHAPE_SLOT], (float)RINGTRAK_SHAPE_UI_DEFAULT);
    int glide   = rt_step(params[RINGTRAK_GLIDE_SLOT], (float)RINGTRAK_GLIDE_UI_DEFAULT);
    float lock  = rt_ui(params[RINGTRAK_LOCK_SLOT], (float)RINGTRAK_LOCK_UI_DEFAULT);
    float dry    = 0.01f * rt_ui(params[RINGTRAK_DRY_SLOT], (float)RINGTRAK_DRY_UI_DEFAULT);
    float effect = 0.01f * rt_ui(params[RINGTRAK_EFFECT_SLOT], (float)RINGTRAK_EFFECT_UI_DEFAULT);
    if (track > 2) track = 2;
    if (pitch > 72.0f) pitch = 72.0f;
    if (wave > 7) wave = 7;
    float jump = (float)(track == 2);

    /* Lock: readings needed for a new note, and how far one reading moves a held one. */
    float need = 1.0f + (float)(lock >= 34.0f) + (float)(lock >= 68.0f);
    float pull = rt_exp2(-lock * 0.02f);

    /* Carrier target: tracked or fixed, then Fine (cents multiply, Hz add). */
    float ratio = rt_exp2((pitch - RT_PITCH_MID) * (1.0f / 12.0f));
    float target = track > 0 ? ratio * rt_recip(st->period)
                             : RT_FIXED_BASE * rt_exp2(pitch * (1.0f / 12.0f));
    if (fine > 50) target *= rt_exp2((float)(fine - 50) * (1.0f / 1200.0f));
    if (fine < 50) target += (RT_FINE_HZ_MIN / RT_SR) * rt_exp2((float)(49 - fine) * RT_FINE_HZ_K);
    if (target > RT_INC_MAX) target = RT_INC_MAX;
    if (target < RT_INC_MIN) target = RT_INC_MIN;

    /* Glide in log2 of the increment; the carrier is target * 2^(offset), exact once settled. */
    float lgT = rt_log2(target);
    float gcoef = 1.0f;
    if (glide > 0) {
        float tsec = 0.002f * rt_exp2((float)(glide - 1) * RT_GLIDE_L);
        gcoef = 1.0f - rt_exp2(-RT_GLIDE_K * rt_recip(tsec));
    }
    st->lgInc += gcoef * (lgT - st->lgInc);
    float inc = target * rt_exp2(st->lgInc - lgT);
    if (inc > RT_INC_MAX) inc = RT_INC_MAX;

    /* Wave shaping, per block. */
    float duty = 0.05f + 0.9f * shape;                 /* Sqr, Tri, Sine */
    float invP = rt_recip(duty), invQ = rt_recip(1.0f - duty);
    float pulseDc = duty + duty - 1.0f;
    float pdDc = pulseDc * RT_2_OVER_PI;
    float sawK = shape + shape - 1.0f;
    float dt = inc > 0.0005f ? inc : 0.0005f;
    float invDt = rt_recip(dt);
    float fold = 1.0f + 7.0f * shape;                  /* Fold: less at high carriers (aliasing) */
    float foldMax = 0.08f * invDt;
    if (fold > foldMax) fold = foldMax;
    if (fold < 1.0f) fold = 1.0f;
    float shCoef = inc * rt_exp2(8.0f * (1.0f - shape));
    if (shCoef > 1.0f) shCoef = 1.0f;
    float semis = pitch - RT_PITCH_MID;
    float selfUp = (float)(semis >= 6.0f), selfDown = (float)(semis <= -6.0f);

    /* Detector low-pass follows the tracked note: cutoff ~1.4 x f0, 60..1200 Hz. */
    float f0 = RT_SR * rt_recip(st->period);
    float fc = 1.4f * f0;
    if (fc < 60.0f) fc = 60.0f;
    if (fc > 1200.0f) fc = 1200.0f;
    float lpG = fc * (RT_TWO_PI / RT_SR);

    float phase = st->phase, subPh = st->subPh;
    float dcX = st->dcX, dcY = st->dcY, lp1 = st->lp1, lp2 = st->lp2;
    float env = st->env, prev = st->prev, elapsed = st->elapsed, armed = st->armed;
    float period = st->period, cand = st->cand, cnt = st->cnt, fresh = st->fresh;
    float pickF = st->pickF, pickS = st->pickS, since = st->since;
    float sh = st->sh, shT = st->shT, selfQ = st->selfQ, selfDiv = st->selfDiv;
    uint32_t rng = st->rng;
    float wlX = st->wlX, wlY = st->wlY, wrX = st->wrX, wrY = st->wrY;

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

        /* Pick detector (Jump): the fast peak leaps past the slow envelope. */
        float ab = rt_abs(dcY);
        pickF = ab > pickF ? ab : pickF * RT_PICK_REL;
        pickS += RT_PICK_SLOW * (pickF - pickS);
        since += 1.0f;
        if (since > 100000.0f) since = 100000.0f;
        if (jump > 0.5f && since > RT_PICK_HOLD && pickF > RT_PICK_MIN && pickF > RT_PICK_RATIO * pickS) {
            fresh = 2.0f;
            env = a;                                        /* the old note's level would hide a quieter new one */
            armed = 0.0f;
            cand = 0.0f;
            cnt = 0.0f;
            since = 0.0f;
        }

        elapsed += 1.0f;
        if (elapsed > 2000.0f) elapsed = 2000.0f;
        if (d < -thr) armed = 1.0f;

        if (armed > 0.5f && prev < 0.0f && d >= 0.0f && env > RT_GATE) {
            float frac = prev * rt_recip(prev - d);        /* 0..1 past the previous sample */
            float p = elapsed - (1.0f - frac);
            elapsed = 1.0f - frac;
            armed = 0.0f;
            if (fresh > 1.5f) {
                fresh = 1.0f;                               /* first crossing of the new note: start timing */
            } else if (fresh < -0.5f) {
                fresh = 0.0f;                               /* skip the cycle the retuned low-pass shifts */
            } else if (p >= RT_PERIOD_MIN && p <= RT_PERIOD_MAX) {
                if (fresh > 0.5f) {
                    period = p;                             /* Jump: one whole cycle sets the note */
                    fresh = -1.0f;
                    cand = 0.0f;
                    cnt = 0.0f;
                } else if (rt_abs(p - period) < RT_AGREE * period) {
                    period += pull * (p - period);
                    cand = 0.0f;
                    cnt = 0.0f;
                } else {
                    if (cnt > 0.5f && rt_abs(p - cand) < RT_AGREE * cand) cnt += 1.0f;
                    else cnt = 1.0f;
                    cand = p;
                    if (cnt >= need) {
                        period = p;                         /* enough readings agree: new note */
                        cand = 0.0f;
                        cnt = 0.0f;
                    }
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

        /* --- carrier --- */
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
            float s2 = rt_wrap(subPh + 0.5f);
            float hdt = 0.5f * dt, hinv = invDt + invDt;
            float sq = (subPh < 0.5f ? 1.0f : -1.0f) + rt_blep(subPh, hdt, hinv) - rt_blep(s2, hdt, hinv);
            c = (1.0f - shape) * rt_sine(phase) + shape * sq;
        } else if (wave == 5) {                             /* Fold: sin(pi/2 * fold * sine) */
            float x = 0.25f * fold * rt_sine(phase) + 4.0f;
            int xi = (int)x;
            c = rt_sine(x - (float)xi);
        } else if (wave == 6) {                             /* S&H: a new level each cycle */
            sh += shCoef * (shT - sh);
            c = sh;
        } else {                                            /* Self */
            float s = d * rt_recip(env > RT_GATE ? env : RT_GATE);
            float u = s, sq = selfQ;
            if (selfUp > 0.5f) {
                u = 2.0f * s * s - 1.0f;
                sq = u >= 0.0f ? 1.0f : -1.0f;
            }
            if (selfDown > 0.5f) {
                u = selfDiv * rt_abs(s);
                sq = selfDiv;
            }
            c = sq + shape * (u - sq);
        }

        phase += inc;
        if (phase >= 1.0f) {
            phase -= 1.0f;
            rng = rng * 1664525u + 1013904223u;
            shT = (float)(int)(rng >> 9) * (1.0f / 4194304.0f) - 1.0f;
        }
        subPh += 0.5f * inc;
        if (subPh >= 1.0f) subPh -= 1.0f;

        /* --- ring, DC-blocked, then levels --- */
        float rL = inL * c, rR = inR * c;
        wlY = RT_DC_COEF * (wlY + rL - wlX); wlX = rL;
        wrY = RT_DC_COEF * (wrY + rR - wrX); wrX = rR;
        fxBuf[i]     = dry * inL + effect * wlY;
        fxBuf[i + 8] = dry * inR + effect * wrY;
    }

    st->phase = phase; st->subPh = subPh; st->inc = inc;
    st->dcX = dcX; st->dcY = dcY; st->lp1 = lp1; st->lp2 = lp2;
    st->env = env; st->prev = prev; st->elapsed = elapsed; st->armed = armed;
    st->period = period; st->cand = cand; st->cnt = cnt; st->fresh = fresh;
    st->pickF = pickF; st->pickS = pickS; st->since = since;
    st->sh = sh; st->shT = shT; st->selfQ = selfQ; st->selfDiv = selfDiv;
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
int ZDL_GetLabel_2(unsigned int value, char *out)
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

/* Glide: "0", "11ms", "350ms", "1.2s". */
int ZDL_GetLabel_5(unsigned int value, char *out)
{
    int v = (int)value, k = 0;
    if (v <= 0) {
        out[k++] = '0';
    } else {
        float ms = 2.0f * rt_exp2((float)(v - 1) * RT_GLIDE_L);
        if (ms < 999.5f) {
            k += rt_put_uint((int)(ms + 0.5f), out + k);
            out[k++] = 'm';
            out[k++] = 's';
        } else {
            int t = (int)(ms * 0.01f + 0.5f), w = 0;   /* tenths of a second */
            while (t >= 10) { t -= 10; w++; }
            k += rt_put_uint(w, out + k);
            out[k++] = '.';
            out[k++] = (char)('0' + t);
            out[k++] = 's';
        }
    }
    out[k] = 0;
    return k;
}
