/*
 * test_ringtrak.c -- host tests for RingTrak, run by test_ringtrak.py (which
 * builds kernel.c: ringtrak.c with the pedal pointer prologue swapped for host
 * memory). Knob values are pedal values; params[5 + k] = value * 0.01 as on
 * the pedal.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "kernel.c"

#define SR 44100
enum { K_TRACK, K_PITCH, K_FINE, K_WAVE, K_SHAPE, K_GLIDE, K_LOCK, K_DRY, K_EFFECT };

static float arena[16384];
static float params[32];
static float buf[16];
static int failed;
static RingTrakState *S = (RingTrakState *)arena;

#define CHECK(c, ...) do { if (!(c)) { failed++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static void knob(int k, float v) { params[5 + k] = v * 0.01f; }

static void defaults(void)
{
    memset(params, 0, sizeof params);
    params[0] = 1.0f;
    knob(K_TRACK, 1); knob(K_PITCH, 36); knob(K_FINE, 50); knob(K_WAVE, 3); knob(K_SHAPE, 50);
    knob(K_GLIDE, 26); knob(K_LOCK, 50); knob(K_DRY, 30); knob(K_EFFECT, 80);
}

static void fresh(void) { memset(arena, 0, sizeof arena); defaults(); }

static float carrier_hz(void) { return S->inc * SR; }

/* A plucked note: 8 harmonics at 1/k, 2 ms attack, exponential decay. */
static double note_t;
static float note_f, note_amp, note_tau;
static void pluck(float f, float amp, float tau) { note_t = 0.0; note_f = f; note_amp = amp; note_tau = tau; }
static float note_sample(void)
{
    double t = note_t, s = 0.0;
    int k;
    note_t += 1.0 / SR;
    for (k = 1; k <= 8; k++) s += sin(2.0 * M_PI * k * note_f * t) / k;
    double env = (t < 0.002 ? t / 0.002 : 1.0) * exp(-t / note_tau);
    return (float)(0.5 * note_amp * s * env);
}

/* Run n samples of the current note; returns the last output sample (left). */
static float run_note(int n)
{
    float out = 0.0f;
    int i, k;
    for (i = 0; i < n; i += 8) {
        for (k = 0; k < 8; k++) { buf[k] = buf[k + 8] = note_sample(); }
        host_process(params, buf, arena);
        out = buf[0];
    }
    return out;
}

static float cents(float a, float b) { return 1200.0f * log2f(a / b); }

/* Samples after a pick until the carrier is within tol cents of f and stays there 50 ms. */
static int lock_time(float f, float tol, int maxn)
{
    int n, inside = -1;
    for (n = 0; n < maxn; n += 8) {
        run_note(8);
        if (fabsf(cents(carrier_hz(), f)) < tol) { if (inside < 0) inside = n; if (n - inside >= SR / 20) return inside; }
        else inside = -1;
    }
    return -1;
}

static void test_labels(void)
{
    char s[8];
    int v, n;
    for (v = 0; v <= 100; v++) {
        n = ZDL_GetLabel_2((unsigned)v, s); CHECK(n >= 1 && n <= 5 && (int)strlen(s) == n, "Fine %d label '%s'", v, s);
        n = ZDL_GetLabel_5((unsigned)v, s); CHECK(n >= 1 && n <= 5 && (int)strlen(s) == n, "Glide %d label '%s'", v, s);
    }
    ZDL_GetLabel_2(50, s); CHECK(!strcmp(s, "0"), "Fine 50 '%s'", s);
    ZDL_GetLabel_2(62, s); CHECK(!strcmp(s, "+12c"), "Fine 62 '%s'", s);
    ZDL_GetLabel_2(100, s); CHECK(!strcmp(s, "+50c"), "Fine 100 '%s'", s);
    ZDL_GetLabel_2(49, s); CHECK(!strcmp(s, ".02Hz"), "Fine 49 '%s'", s);
    ZDL_GetLabel_2(10, s); CHECK(!strcmp(s, "2.8Hz"), "Fine 10 '%s'", s);
    ZDL_GetLabel_2(0, s); CHECK(!strcmp(s, "10Hz"), "Fine 0 '%s'", s);
    ZDL_GetLabel_5(0, s); CHECK(!strcmp(s, "0"), "Glide 0 '%s'", s);
    ZDL_GetLabel_5(1, s); CHECK(!strcmp(s, "2ms"), "Glide 1 '%s'", s);
    ZDL_GetLabel_5(26, s); CHECK(!strcmp(s, "11ms"), "Glide 26 '%s'", s);
    ZDL_GetLabel_5(100, s); CHECK(!strcmp(s, "2.0s"), "Glide 100 '%s'", s);
    printf("labels: Fine");
    for (v = 0; v <= 100; v += 10) { ZDL_GetLabel_2((unsigned)v, s); printf(" %d=%s", v, s); }
    printf("\n        Glide");
    for (v = 0; v <= 100; v += 10) { ZDL_GetLabel_5((unsigned)v, s); printf(" %d=%s", v, s); }
    printf("\n");
}

static void test_steady(void)
{
    static const float fs[] = { 82.41f, 110.0f, 196.0f, 329.63f, 440.0f, 659.26f, 987.77f };
    int mode, j;
    for (mode = 1; mode <= 2; mode++) {
        printf("steady %s:", mode == 1 ? "Smth" : "Jump");
        for (j = 0; j < 7; j++) {
            fresh(); knob(K_TRACK, (float)mode);
            pluck(fs[j], 0.6f, 1.0f);
            run_note(SR / 2);
            float c = cents(carrier_hz(), fs[j]);
            printf(" %.0fHz %+.1fc", fs[j], c);
            CHECK(fabsf(c) < 5.0f, "%s %.2f Hz off by %.1f cents", mode == 1 ? "Smth" : "Jump", fs[j], c);
        }
        printf("\n");
    }
}

/* Note changes: Smth (defaults) against Jump with Glide 0. */
static void test_changes(void)
{
    static const float pairs[][2] = { {110, 164.81f}, {110, 220}, {220, 110}, {659.26f, 110}, {110, 659.26f}, {82.41f, 87.31f} };
    int j;
    printf("lock time after a pick (ms, carrier within 20 cents):\n");
    for (j = 0; j < 6; j++) {
        int t[2], mode;
        for (mode = 0; mode < 2; mode++) {
            fresh();
            if (mode) { knob(K_TRACK, 2); knob(K_GLIDE, 0); }
            pluck(pairs[j][0], 0.6f, 0.5f);
            run_note(SR / 2);
            pluck(pairs[j][1], 0.6f, 0.5f);
            t[mode] = lock_time(pairs[j][1], 20.0f, SR / 2);
        }
        printf("  %4.0f -> %4.0f Hz   Smth %5.1f   Jump %5.1f\n", pairs[j][0], pairs[j][1],
               t[0] * 1000.0 / SR, t[1] * 1000.0 / SR);
        CHECK(t[0] >= 0 && t[1] >= 0, "%.0f -> %.0f never locked (Smth %d, Jump %d)", pairs[j][0], pairs[j][1], t[0], t[1]);
        CHECK(t[1] <= t[0], "%.0f -> %.0f: Jump (%d) slower than Smth (%d)", pairs[j][0], pairs[j][1], t[1], t[0]);
    }
}

/* Lock: a steady 110 Hz sine with k stray 73.4 Hz cycles in it (lower: the
 * detector's low-pass, which follows the note, already smears higher strays).
 * The carrier follows the strays only when k reaches the readings Lock needs. */
static float cyc_pos, cyc_period;
static int cyc_left;
static float cycle_sample(float steady, float stray)
{
    float s = 0.3f * sinf(2.0f * (float)M_PI * cyc_pos);
    cyc_pos += 1.0f / cyc_period;
    if (cyc_pos >= 1.0f) {
        cyc_pos -= 1.0f;
        if (cyc_left > 0) cyc_left--;
        cyc_period = cyc_left > 0 ? stray : steady;
    }
    return s;
}

static void test_lock(void)
{
    static const float locks[] = { 0, 50, 100 };
    const float steady = SR / 110.0f, stray = SR / 73.42f;
    int j, strays, i, k;
    printf("lock: stray cycles followed (Lock 0 / 50 / 100):");
    for (strays = 1; strays <= 3; strays++) {
        printf(" %d strays", strays);
        for (j = 0; j < 3; j++) {
            fresh(); knob(K_GLIDE, 0); knob(K_LOCK, locks[j]);
            cyc_pos = 0.0f; cyc_period = steady; cyc_left = 0;
            int moved = 0; float far = 0.0f;
            for (i = 0; i < SR; i += 8) {
                if (i == 22048) cyc_left = strays + 1;   /* ~0.5 s; the current cycle finishes first */
                for (k = 0; k < 8; k++) buf[k] = buf[k + 8] = cycle_sample(steady, stray);
                host_process(params, buf, arena);
                if (i >= 22048 && fabsf(cents(carrier_hz(), 110.0f)) > far) far = fabsf(cents(carrier_hz(), 110.0f));
            }
            int need = j + 1;
            moved = far > 400.0f;                          /* most of the 700 cents down to the strays */
            printf(" %s(%.0fc)", moved ? "yes" : "no", far);
            CHECK(moved == (strays >= need), "Lock %.0f with %d stray cycles: %s", locks[j], strays, moved ? "followed" : "ignored");
        }
        printf(";");
    }
    printf("\n");
}

static void test_fine(void)
{
    static const struct { int v; float want; } cases[] = { {50, 0}, {62, 12}, {100, 50}, {0, 10}, {10, 2.8131f}, {49, 0.02f} };
    const float c4 = 261.6256f;
    int j;
    for (j = 0; j < 6; j++) {
        fresh(); knob(K_TRACK, 0); knob(K_GLIDE, 0); knob(K_FINE, (float)cases[j].v);
        pluck(220, 0.0f, 1.0f);
        run_note(64);
        float f = carrier_hz();
        if (cases[j].v >= 50) CHECK(fabsf(cents(f, c4) - cases[j].want) < 0.1f, "Fine %d: %.2f cents", cases[j].v, cents(f, c4));
        else CHECK(fabsf((f - c4) - cases[j].want) < 0.002f + 0.001f * cases[j].want, "Fine %d: +%.4f Hz", cases[j].v, f - c4);
    }
}

/* Glide 100 (2 s): half of the move in pitch takes ln2 * 2 s, whatever the interval. */
static void test_glide(void)
{
    static const float to[] = { 48, 38 };
    int j;
    for (j = 0; j < 2; j++) {
        fresh(); knob(K_TRACK, 0); knob(K_GLIDE, 100);
        pluck(220, 0.0f, 1.0f);
        run_note(SR * 20);                                 /* settle at C4 */
        float f0 = carrier_hz(), f1 = f0 * exp2f((to[j] - 36) / 12.0f), mid = sqrtf(f0 * f1);
        knob(K_PITCH, to[j]);
        int n = 0;
        while (carrier_hz() < mid && n < SR * 5) { run_note(8); n += 8; }
        float sec = (float)n / SR;
        printf("glide: Pitch 36 -> %.0f, half way in %.3f s\n", to[j], sec);
        CHECK(fabsf(sec - 1.386f) < 0.07f, "Glide 100 to %.0f: half way at %.3f s", to[j], sec);
    }
}

/* Every wave and Shape at low, middle and high carriers: finite and bounded. */
static void test_waves(void)
{
    static const float shapes[] = { 0, 50, 100 }, pitches[] = { 0, 36, 72 };
    int w, s, p, i, k;
    for (w = 0; w <= 7; w++) for (s = 0; s < 3; s++) for (p = 0; p < 3; p++) {
        fresh(); knob(K_TRACK, 0); knob(K_WAVE, (float)w); knob(K_SHAPE, shapes[s]); knob(K_PITCH, pitches[p]);
        knob(K_DRY, 0); knob(K_EFFECT, 100);
        float peak = 0.0f; int bad = 0;
        for (i = 0; i < SR / 2; i += 8) {
            for (k = 0; k < 8; k++) buf[k] = buf[k + 8] = 0.5f * sinf(2.0f * (float)M_PI * 220.0f * (float)(i + k) / SR);
            host_process(params, buf, arena);
            for (k = 0; k < 16; k++) { if (!isfinite(buf[k])) bad = 1; if (fabsf(buf[k]) > peak) peak = fabsf(buf[k]); }
        }
        CHECK(!bad && peak < 1.6f && peak > 0.05f, "wave %d shape %.0f pitch %.0f: peak %.3f%s", w, shapes[s], pitches[p], peak, bad ? " NaN" : "");
    }
}

static double goertzel(const float *x, int n, double f)
{
    double w = 2.0 * M_PI * f / SR, c = 2.0 * cos(w), s1 = 0, s2 = 0;
    int i;
    for (i = 0; i < n; i++) { double s0 = x[i] + c * s1 - s2; s2 = s1; s1 = s0; }
    return sqrt(s1 * s1 + s2 * s2 - c * s1 * s2) / n;
}

/* Self: unison folds a 220 Hz sine up to 440 Hz; down makes 110/330 Hz; up adds 660 Hz. */
static void test_self(void)
{
    static float out[SR + 8];
    static const float pitch[] = { 36, 24, 48 };
    int j, i, k;
    for (j = 0; j < 3; j++) {
        fresh(); knob(K_WAVE, 7); knob(K_SHAPE, 0); knob(K_PITCH, pitch[j]); knob(K_DRY, 0); knob(K_EFFECT, 100);
        for (i = 0; i < SR; i += 8) {
            for (k = 0; k < 8; k++) buf[k] = buf[k + 8] = 0.5f * sinf(2.0f * (float)M_PI * 220.0f * (float)(i + k) / SR);
            host_process(params, buf, arena);
            for (k = 0; k < 8; k++) out[i + k] = buf[k];
        }
        double a110 = goertzel(out + SR / 2, SR / 2, 110), a220 = goertzel(out + SR / 2, SR / 2, 220);
        double a440 = goertzel(out + SR / 2, SR / 2, 440), a660 = goertzel(out + SR / 2, SR / 2, 660);
        printf("self Pitch %.0f: 110 %.3f  220 %.3f  440 %.3f  660 %.3f\n", pitch[j], a110, a220, a440, a660);
        if (j == 0) CHECK(a440 > 2.0 * a220, "Self unison: 440 %.3f vs 220 %.3f", a440, a220);
        if (j == 1) CHECK(a110 > 0.05, "Self down: no 110 Hz (%.3f)", a110);
        if (j == 2) CHECK(a660 > 0.05, "Self up: no 660 Hz (%.3f)", a660);
    }
}

/* Random knobs every block, odd raw values, loud bursts and silence. */
static void test_fuzz(void)
{
    unsigned r = 12345u;
    int i, k, bad = 0;
    fresh();
    for (i = 0; i < SR * 30; i += 8) {
        r = r * 1103515245u + 12345u;
        if ((r >> 16) % 50 == 0) {
            int kk = (int)((r >> 8) % 9);
            float v = (float)((r >> 4) % 130) - 10.0f;    /* includes out-of-range values */
            params[5 + kk] = (r & 1u) ? v * 0.01f : v;
            if ((r & 7u) == 7u) params[5 + kk] = -3.0f;
        }
        if ((r >> 20) % 400 == 0) pluck(40.0f + (float)((r >> 3) % 2000), (r & 2u) ? 4.0f : 0.6f, 0.3f);
        for (k = 0; k < 8; k++) buf[k] = buf[k + 8] = ((r >> 24) % 7 == 0) ? 0.0f : note_sample();
        host_process(params, buf, arena);
        for (k = 0; k < 16; k++) if (!isfinite(buf[k])) bad = 1;
        if (!(S->inc > 0.0f && S->inc <= RT_INC_MAX) || !(S->period >= RT_PERIOD_MIN && S->period <= RT_PERIOD_MAX + 1.0f)) bad = 2;
    }
    CHECK(!bad, "fuzz: %s", bad == 1 ? "NaN/inf output" : "state out of range");
}

int main(void)
{
    test_labels();
    test_steady();
    test_changes();
    test_lock();
    test_fine();
    test_glide();
    test_waves();
    test_self();
    test_fuzz();
    printf("ringtrak: %s (%d failed)\n", failed ? "FAILED" : "ok", failed);
    return failed ? 1 : 0;
}
