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
enum { K_EFFECT1, K_PITCH1, K_FINE1, K_EFFECT2, K_PITCH2, K_FINE2, K_WAVE, K_SHAPE, K_DRY };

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
    knob(K_EFFECT1, 80); knob(K_PITCH1, 36); knob(K_FINE1, 50);
    knob(K_EFFECT2, 0); knob(K_PITCH2, 43); knob(K_FINE2, 50);
    knob(K_WAVE, 3); knob(K_SHAPE, 50); knob(K_DRY, 30);
}

static void fresh(void) { memset(arena, 0, sizeof arena); defaults(); }

static float carrier_hz(void) { return S->o1.inc * SR; }
static float carrier2_hz(void) { return S->o2.inc * SR; }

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
    char s[8], s5[8];
    int v, n;
    for (v = 0; v <= 100; v++) {
        n = ZDL_GetLabel_2((unsigned)v, s); CHECK(n >= 1 && n <= 5 && (int)strlen(s) == n, "Fine %d label '%s'", v, s);
        ZDL_GetLabel_5((unsigned)v, s5); CHECK(!strcmp(s, s5), "Fine1/Fine2 %d: '%s' vs '%s'", v, s, s5);
    }
    ZDL_GetLabel_2(50, s); CHECK(!strcmp(s, "0"), "Fine 50 '%s'", s);
    ZDL_GetLabel_2(62, s); CHECK(!strcmp(s, "+12c"), "Fine 62 '%s'", s);
    ZDL_GetLabel_2(100, s); CHECK(!strcmp(s, "+50c"), "Fine 100 '%s'", s);
    ZDL_GetLabel_2(49, s); CHECK(!strcmp(s, ".02Hz"), "Fine 49 '%s'", s);
    ZDL_GetLabel_2(10, s); CHECK(!strcmp(s, "2.8Hz"), "Fine 10 '%s'", s);
    ZDL_GetLabel_2(0, s); CHECK(!strcmp(s, "10Hz"), "Fine 0 '%s'", s);
    printf("labels: Fine");
    for (v = 0; v <= 100; v += 10) { ZDL_GetLabel_2((unsigned)v, s); printf(" %d=%s", v, s); }
    printf("\n");
}

/* Both carriers follow a held note: 1 at unison, 2 a fifth up (Pitch2 43). */
static void test_steady(void)
{
    static const float fs[] = { 82.41f, 110.0f, 196.0f, 329.63f, 440.0f, 659.26f, 987.77f };
    const float fifth = 1.4983071f;
    int j;
    printf("steady (carrier 1 / carrier 2 a fifth up):");
    for (j = 0; j < 7; j++) {
        fresh();
        pluck(fs[j], 0.6f, 1.0f);
        run_note(SR / 2);
        float c1 = cents(carrier_hz(), fs[j]), c2 = cents(carrier2_hz(), fs[j] * fifth);
        printf(" %.0fHz %+.1f/%+.1fc", fs[j], c1, c2);
        CHECK(fabsf(c1) < 5.0f && fabsf(c2) < 5.0f, "%.2f Hz off by %.1f / %.1f cents", fs[j], c1, c2);
    }
    printf("\n");
}

static void test_changes(void)
{
    static const float pairs[][2] = { {110, 164.81f}, {110, 220}, {220, 110}, {659.26f, 110}, {110, 659.26f}, {82.41f, 87.31f} };
    int j;
    printf("lock time after a pick (ms, carrier within 20 cents):");
    for (j = 0; j < 6; j++) {
        fresh();
        pluck(pairs[j][0], 0.6f, 0.5f);
        run_note(SR / 2);
        pluck(pairs[j][1], 0.6f, 0.5f);
        int t = lock_time(pairs[j][1], 20.0f, SR / 2);
        printf(" %.0f->%.0f %.1f", pairs[j][0], pairs[j][1], t * 1000.0 / SR);
        CHECK(t >= 0 && t < SR / 10, "%.0f -> %.0f locked after %d samples", pairs[j][0], pairs[j][1], t);
    }
    printf("\n");
}

/* A steady 110 Hz sine with k stray 73.4 Hz cycles in it: one stray is
 * ignored, two in a row are a new note (the 0.01 rule). */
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

static void test_strays(void)
{
    const float steady = SR / 110.0f, stray = SR / 73.42f;
    int strays, i, k;
    printf("stray cycles followed:");
    for (strays = 1; strays <= 3; strays++) {
        fresh();
        cyc_pos = 0.0f; cyc_period = steady; cyc_left = 0;
        float far = 0.0f;
        for (i = 0; i < SR; i += 8) {
            if (i == 22048) cyc_left = strays + 1;   /* ~0.5 s; the current cycle finishes first */
            for (k = 0; k < 8; k++) buf[k] = buf[k + 8] = cycle_sample(steady, stray);
            host_process(params, buf, arena);
            if (i >= 22048 && fabsf(cents(SR / S->period, 110.0f)) > far) far = fabsf(cents(SR / S->period, 110.0f));
        }
        int moved = far > 600.0f;
        printf(" %d: %s(%.0fc)", strays, moved ? "yes" : "no", far);
        CHECK(moved == (strays >= 2), "%d stray cycles: %s", strays, moved ? "followed" : "ignored");
    }
    printf("\n");
}

/* Run a steady sine at f long enough for the tracker and glide to settle. */
static void settle_sine(float f, int n)
{
    int i, k;
    for (i = 0; i < n; i += 8) {
        for (k = 0; k < 8; k++) buf[k] = buf[k + 8] = 0.3f * sinf(2.0f * (float)M_PI * f * (float)(i + k) / SR);
        host_process(params, buf, arena);
    }
}

/* Fine on each carrier, against the note the tracker holds (it wobbles ~0.002 Hz). */
static void test_fine(void)
{
    static const struct { int v; float want; } cases[] = { {50, 0}, {62, 12}, {100, 50}, {0, 10}, {10, 2.8131f}, {49, 0.02f} };
    int j, c;
    for (c = 0; c < 2; c++) for (j = 0; j < 6; j++) {
        fresh();
        knob(K_PITCH2, 36);
        knob(c ? K_FINE2 : K_FINE1, (float)cases[j].v);
        settle_sine(220.0f, SR);
        float note = SR / S->period, f = c ? carrier2_hz() : carrier_hz(), other = c ? carrier_hz() : carrier2_hz();
        if (cases[j].v >= 50) CHECK(fabsf(cents(f, note) - cases[j].want) < 0.1f, "Fine%d %d: %.2f cents", c + 1, cases[j].v, cents(f, note));
        else CHECK(fabsf((f - note) - cases[j].want) < 0.004f + 0.001f * cases[j].want, "Fine%d %d: +%.4f Hz", c + 1, cases[j].v, f - note);
        CHECK(fabsf(cents(other, note)) < 0.05f, "Fine%d %d moved the other carrier %.2f cents", c + 1, cases[j].v, cents(other, note));
    }
}

/* Carrier 2 alone is the same as carrier 1 alone; both off leaves only Dry. */
static void test_second(void)
{
    static float a[SR / 2 + 8], b[SR / 2 + 8];
    int run, i, k, same = 1, dryOnly = 1;
    for (run = 0; run < 3; run++) {
        fresh();
        if (run == 1) { knob(K_EFFECT1, 0); knob(K_EFFECT2, 80); knob(K_PITCH2, 36); }
        if (run == 2) { knob(K_EFFECT1, 0); }
        pluck(196.0f, 0.6f, 1.0f);
        for (i = 0; i < SR / 2; i += 8) {
            float in[8];
            for (k = 0; k < 8; k++) { in[k] = note_sample(); buf[k] = buf[k + 8] = in[k]; }
            host_process(params, buf, arena);
            for (k = 0; k < 8; k++) {
                if (run == 0) a[i + k] = buf[k];
                if (run == 1) b[i + k] = buf[k];
                if (run == 2 && fabsf(buf[k] - 0.3f * in[k]) > 1e-7f) dryOnly = 0;
            }
        }
    }
    for (i = 0; i < SR / 2; i++) if (a[i] != b[i]) same = 0;
    CHECK(same, "carrier 2 alone differs from carrier 1 alone");
    CHECK(dryOnly, "Effect1 0 and Effect2 0 still left a ring signal");
}

/* Every wave and Shape at low, middle and high carriers, both carriers at full: finite and bounded. */
static void test_waves(void)
{
    static const float shapes[] = { 0, 50, 100 }, pitches[] = { 0, 36, 72 };
    int w, s, p, i, k;
    for (w = 0; w <= 7; w++) for (s = 0; s < 3; s++) for (p = 0; p < 3; p++) {
        fresh(); knob(K_WAVE, (float)w); knob(K_SHAPE, shapes[s]);
        knob(K_PITCH1, pitches[p]); knob(K_PITCH2, 72 - pitches[p]); knob(K_FINE2, 30);
        knob(K_DRY, 0); knob(K_EFFECT1, 100); knob(K_EFFECT2, 100);
        float peak = 0.0f; int bad = 0;
        for (i = 0; i < SR / 2; i += 8) {
            for (k = 0; k < 8; k++) buf[k] = buf[k + 8] = 0.5f * sinf(2.0f * (float)M_PI * 220.0f * (float)(i + k) / SR);
            host_process(params, buf, arena);
            for (k = 0; k < 16; k++) { if (!isfinite(buf[k])) bad = 1; if (fabsf(buf[k]) > peak) peak = fabsf(buf[k]); }
        }
        CHECK(!bad && peak < 3.2f && peak > 0.05f, "wave %d shape %.0f pitch %.0f: peak %.3f%s", w, shapes[s], pitches[p], peak, bad ? " NaN" : "");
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
        fresh(); knob(K_WAVE, 7); knob(K_SHAPE, 0); knob(K_PITCH1, pitch[j]); knob(K_DRY, 0); knob(K_EFFECT1, 100);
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
        if (!(S->o1.inc > 0.0f && S->o1.inc <= RT_INC_MAX) || !(S->o2.inc > 0.0f && S->o2.inc <= RT_INC_MAX)
            || !(S->period >= RT_PERIOD_MIN && S->period <= RT_PERIOD_MAX + 1.0f)) bad = 2;
    }
    CHECK(!bad, "fuzz: %s", bad == 1 ? "NaN/inf output" : "state out of range");
}

int main(void)
{
    test_labels();
    test_steady();
    test_changes();
    test_strays();
    test_fine();
    test_second();
    test_waves();
    test_self();
    test_fuzz();
    printf("ringtrak: %s (%d failed)\n", failed ? "FAILED" : "ok", failed);
    return failed ? 1 : 0;
}
