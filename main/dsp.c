// SPDX-License-Identifier: AGPL-3.0-only
#include "dsp.h"
#include <stdlib.h>
#include <string.h>

#ifdef ESP_PLATFORM
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "soc/soc_caps.h"
#include "dsps_fft2r.h"
#define DSP_HOT         IRAM_ATTR
#define dsp_alloc(size) heap_caps_malloc((size), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)
#else
#define DSP_HOT
#define dsp_alloc(size) malloc(size)
#endif

#define PI_F 3.14159265358979f

// Modified Bessel function of the first kind, order 0 (series).
static float bessel_i0(float x) {
    float sum = 1.0f, term = 1.0f;
    float q = x * x * 0.25f;
    for (int k = 1; k < 40; k++) {
        term *= q / ((float)k * (float)k);
        sum  += term;
        if (term < sum * 1e-9f) break;
    }
    return sum;
}

void dsp_design_lowpass(float* h, int ntaps, float fc, float atten_db) {
    float beta;
    if (atten_db > 50.0f) {
        beta = 0.1102f * (atten_db - 8.7f);
    } else if (atten_db > 21.0f) {
        beta = 0.5842f * powf(atten_db - 21.0f, 0.4f) + 0.07886f * (atten_db - 21.0f);
    } else {
        beta = 0.0f;
    }
    float i0b = bessel_i0(beta);
    float mid = (float)(ntaps - 1) * 0.5f;
    float sum = 0.0f;
    for (int i = 0; i < ntaps; i++) {
        float t    = (float)i - mid;
        float sinc = (fabsf(t) < 1e-6f) ? 2.0f * fc : sinf(2.0f * PI_F * fc * t) / (PI_F * t);
        float r    = mid > 0.0f ? t / mid : 0.0f;
        float w    = bessel_i0(beta * sqrtf(fmaxf(0.0f, 1.0f - r * r))) / i0b;
        h[i]       = sinc * w;
        sum       += h[i];
    }
    for (int i = 0; i < ntaps; i++) h[i] /= sum;
}

// ---- int16 dot product (ESP32-P4 PIE) ------------------------------------------------------------
//
// The P4's PIE has 128-bit vector registers and a 40-bit accumulator: one esp.vmulas.s16.xacc adds
// the eight int16 products of two vectors to xacc, so a 40-tap dot product is five of those instead
// of eighty multiply-adds over byte loads. Loads must be 16-byte aligned, which is why the callers
// keep one copy of the coefficients per window alignment instead of loading unaligned windows.
//
// The kernel is checked once against the plain C loop; if this core (or a future one) does not give
// the same 32-bit result, everything falls back to C and only the speed is lost.

#if defined(ESP_PLATFORM) && defined(SOC_CPU_HAS_PIE) && SOC_CPU_HAS_PIE
#define DSP_HAVE_PIE 1
#endif

// 0 = not probed, 1 = verified, -1 = unusable. The kernel is only used after dsp_pie_probe() has
// compared it against the C loop; the probe is not run at boot. The scheduler starts with the PIE
// off and the FreeRTOS port hands it to the first task that faults on an esp.* instruction, so the
// probe is also the only place that would pay for a port that does not do that.
static int dsp_pie_state = 0;

#ifdef DSP_HAVE_PIE
// Two 128-bit vectors per iteration, coefficients loaded into q1/q3 and the input folded into the
// multiply-accumulate itself. .ld.ip multiplies the vector that is already in q0/q2 and loads the
// next one into it, so those two have to be preloaded: without it the first two products use
// whatever the registers held and the whole result is one vector out.
// nvec must be even; the callers round it up and keep 16 int16 of padding after each buffer, which
// covers the last loads that run one vector ahead.
// The PIE's memory and move instructions only take registers a0..a5, so the operands are pinned
// there (GCC moves them in and out around the block).
static DSP_HOT int32_t pie_dot(const int16_t* x, const int16_t* c, int nvec) {
    register const int16_t* xp __asm__("a2") = x;
    register const int16_t* cp __asm__("a3") = c;
    register int             np __asm__("a4") = nvec;
    register int32_t         acc __asm__("a5");
    __asm__ volatile("esp.zero.xacc\n\t"
                     "esp.vld.128.ip q0, %[x], 16\n\t"
                     "esp.vld.128.ip q2, %[x], 16\n\t"
                     "1:\n\t"
                     "esp.vld.128.ip q1, %[c], 16\n\t"
                     "esp.vmulas.s16.xacc.ld.ip q0, %[x], 16, q0, q1\n\t"
                     "esp.vld.128.ip q3, %[c], 16\n\t"
                     "esp.vmulas.s16.xacc.ld.ip q2, %[x], 16, q2, q3\n\t"
                     "addi %[n], %[n], -2\n\t"
                     "bnez %[n], 1b\n\t"
                     "esp.movx.r.xacc.l %[a]\n\t"
                     : [x] "+r"(xp), [c] "+r"(cp), [n] "+r"(np), [a] "=r"(acc)
                     :
                     : "memory");
    return acc;
}
#endif

// acc = sum(x[i] * c[i]) for nvec * 8 int16 values.
static inline DSP_HOT int32_t dot_win(const int16_t* x, const int16_t* c, int nvec) {
#ifdef DSP_HAVE_PIE
    if (dsp_pie_state > 0) return pie_dot(x, c, nvec);
#endif
    int32_t acc = 0;
    const int n = nvec * 8;
    for (int i = 0; i < n; i++) acc += (int32_t)x[i] * (int32_t)c[i];
    return acc;
}

// Runs the vector kernel once against the plain C loop and only then lets stage 1/dec2 use it.
// Called from the console (`pie`) instead of at boot: a wrong kernel falls back to C here, and if
// this core or the port does not hand the coprocessor over the way esp-dsp expects, only this call
// pays for it.
int dsp_pie_probe(void) {
#ifdef DSP_HAVE_PIE
    if (dsp_pie_state > 0) return 1;
    static const int16_t a[16] DSP_ALIGNED16 = {1, -2, 3, -4, 5, -6, 7, -8,
                                                1000, -1000, 32767, -32768, 12, 34, -56, 78};
    static const int16_t b[16] DSP_ALIGNED16 = {10, 20, 30, 40, 50, 60, 70, 80,
                                                -1, 2, -3, 4, 5, -6, 7, -8};
    int32_t want = 0;
    for (int i = 0; i < 16; i++) want += (int32_t)a[i] * (int32_t)b[i];
    dsp_pie_state = (pie_dot(a, b, 2) == want) ? 1 : -1;
    return dsp_pie_state > 0;
#else
    return 0;
#endif
}

// ---- Stage 1 -------------------------------------------------------------------------------------

// CU8 IQ -> interleaved int16. The values stay unsigned (0..255): the 127.5 DC term is removed at
// the end of the dot product, exactly as the byte-at-a-time version did. Only the PIE path needs the
// widened copy; the plain-C path reads the CU8 bytes in place.
#ifdef DSP_HAVE_PIE
static inline void cu8_to_s16(const uint8_t* in, int n, int16_t* x) {
    for (int i = 0; i < 2 * n; i++) x[i] = (int16_t)in[i];
}
#endif

// CU8 IQ -> separate int16 I and Q arrays, for the real 2:1 decimator.
static inline void cu8_to_iq(const uint8_t* in, int n, int16_t* I, int16_t* Q) {
    for (int i = 0; i < n; i++) {
        I[i] = (int16_t)in[2 * i];
        Q[i] = (int16_t)in[2 * i + 1];
    }
}

// Tap j multiplies x[n+j] * exp(-j*pi/2*j), which for an interleaved stream means that the tap lands
// on the I slot for even j and on the Q slot for odd j, with the sign of the (I, Q), (Q, -I),
// (-I, -Q), (-Q, I) pattern. Each accumulator therefore has zeros in half of the coefficient slots.
void stage1_init(stage1_t* s, int ntaps, int decim, float fc, float atten_db) {
    if (ntaps > STAGE1_MAX_TAPS) ntaps = STAGE1_MAX_TAPS;
    int nd = ntaps & ~3;  // the design keeps the 4-tap fs/4 structure
    if (nd < 4) nd = 4;
    int nt = (nd + 7) & ~7;  // whole 128-bit vectors; the extra taps are zero

    float h[STAGE1_MAX_TAPS];
    dsp_design_lowpass(h, nd, fc, atten_db);
    static const int8_t sign_i[4] = {1, 1, -1, -1};  // per tap: I's sign  (even j: I, odd j: Q)
    static const int8_t sign_q[4] = {1, -1, -1, 1};  // per tap: Q's sign  (even j: Q, odd j: I)
    int32_t sum_i = 0, sum_q = 0;
    int16_t cI[STAGE1_MAX_TAPS], cQ[STAGE1_MAX_TAPS];
    memset(cI, 0, sizeof(cI));
    memset(cQ, 0, sizeof(cQ));
    int16_t* rowi = s->cI[0];
    int16_t* rowq = s->cQ[0];
    memset(s->cI, 0, sizeof(s->cI));
    memset(s->cQ, 0, sizeof(s->cQ));
    for (int j = 0; j < nd; j++) {
        int c  = (int)lrintf(h[j] * 32768.0f);
        cI[j]  = (int16_t)(c * sign_i[j & 3]);
        cQ[j]  = (int16_t)(c * sign_q[j & 3]);
        sum_i += cI[j];
        sum_q += cQ[j];
        // Interleaved slot 2j is I of tap j, slot 2j+1 is Q. Tap j feeds aI through I when j is
        // even and through Q when j is odd, and aQ the other way round.
        rowi[2 * j + (j & 1)]     = cI[j];
        rowq[2 * j + ((j & 1) ^ 1)] = cQ[j];
    }
    // Second window alignment: decim 2 starts a window at 2*i*2 int16, four bytes off the 16-byte
    // boundary every other output.
    memset(s->cI[1], 0, sizeof(s->cI[1]));
    memset(s->cQ[1], 0, sizeof(s->cQ[1]));
    for (int j = 0; j < 2 * nt; j++) {
        s->cI[1][4 + j] = rowi[j];
        s->cQ[1][4 + j] = rowq[j];
    }
    s->ntaps = nt;
    s->decim = decim;
    s->flip  = (decim & 3) != 0;
    // Compact copy for the plain-C stage 1: one coefficient per tap, the zero half of the interleaved
    // vectors left out.
    memset(s->hI, 0, sizeof(s->hI));
    memset(s->hQ, 0, sizeof(s->hQ));
    for (int j = 0; j < nd; j++) {
        s->hI[j] = cI[j];
        s->hQ[j] = cQ[j];
    }
    s->kI    = 127.5f * (float)sum_i;
    s->kQ    = 127.5f * (float)sum_q;
    s->scale = 1.0f / (127.5f * 32768.0f);
}

// Outputs 0..nout-1 of a block of interleaved int16 whose first sample is the start of the windows.
#define NV_EVEN(slots) ((((slots) + 7) / 8 + 1) & ~1)  // 128-bit vectors, rounded up to an even count

#ifdef DSP_HAVE_PIE
static DSP_HOT int s1_block(const stage1_t* s, const int16_t* x, int nout, cf32_t* out) {
    const int   D  = s->decim;
    const int   nt = s->ntaps;
    const int   nv = NV_EVEN(2 * nt);
    const float kI = s->kI, kQ = s->kQ, sc = s->scale;  // keep them out of the inner loop
    if (D >= 4) {
        // Every window starts on a 16-byte boundary and the fs/4 fold leaves no sign behind.
        const int16_t* ci = s->cI[0];
        const int16_t* cq = s->cQ[0];
        for (int i = 0; i < nout; i++) {
            const int16_t* p = x + 2 * i * D;
            const int32_t aI = dot_win(p, ci, nv);
            const int32_t aQ = dot_win(p, cq, nv);
            out[i].re = ((float)aI - kI) * sc;
            out[i].im = ((float)aQ - kQ) * sc;
        }
        return nout;
    }
    for (int i = 0; i < nout; i++) {
        const int pos  = 2 * i * D;              // first int16 of the window
        const int ph   = (pos & 7) ? 1 : 0;      // 0 or 4 lanes off the 16-byte boundary
        const int base = pos - 4 * ph;
        const int nvp  = NV_EVEN(2 * nt + 4 * ph);
        const int32_t aI = dot_win(x + base, s->cI[ph], nvp);
        const int32_t aQ = dot_win(x + base, s->cQ[ph], nvp);
        float re = ((float)aI - kI) * sc;
        float im = ((float)aQ - kQ) * sc;
        if (s->flip && (i & 1)) {
            re = -re;
            im = -im;
        }
        out[i].re = re;
        out[i].im = im;
    }
    return nout;
}
#endif  // DSP_HAVE_PIE

// ---- Plain-C stage 1, compact ---------------------------------------------------------------
// Tap j multiplies I when j is even and Q when j is odd (the fs/4 rotation is in the signs), so each
// tap touches exactly one accumulator and half of the interleaved coefficient vector is zero. These
// walk the compact hI/hQ instead: half the multiply-adds of the interleaved dot product, and for the
// CU8 stream no widening pass at all. Same integers, same rounding as s1_block(), so the output is
// bit-identical. ntaps is always a multiple of 8 (stage1_init rounds it up), so the four-tap unroll
// has no tail.
static DSP_HOT void s1_block_cu8(const stage1_t* s, const uint8_t* raw, int nout, int D, cf32_t* out) {
    const int      nt   = s->ntaps;
    const int16_t* hI   = s->hI;
    const int16_t* hQ   = s->hQ;
    const float    kI = s->kI, kQ = s->kQ, sc = s->scale;
    const int      flip = s->flip;
    for (int i = 0; i < nout; i++) {
        const uint8_t* p  = raw + 2 * i * D;
        int32_t        aI = 0, aQ = 0;
        for (int j = 0; j < nt; j += 4) {
            // even tap: cI * I, cQ * Q; odd tap: cI * Q, cQ * I
            aI += (int32_t)hI[j] * p[2 * j] + (int32_t)hI[j + 1] * p[2 * j + 3] +
                  (int32_t)hI[j + 2] * p[2 * j + 4] + (int32_t)hI[j + 3] * p[2 * j + 7];
            aQ += (int32_t)hQ[j] * p[2 * j + 1] + (int32_t)hQ[j + 1] * p[2 * j + 2] +
                  (int32_t)hQ[j + 2] * p[2 * j + 5] + (int32_t)hQ[j + 3] * p[2 * j + 6];
        }
        float re = ((float)aI - kI) * sc;
        float im = ((float)aQ - kQ) * sc;
        if (flip && (i & 1)) {
            re = -re;
            im = -im;
        }
        out[i].re = re;
        out[i].im = im;
    }
}

// The same over an already widened interleaved int16 stream (the 576 kS/s path).
static DSP_HOT void s1_block_s16c(const stage1_t* s, const int16_t* x, int nout, int D, cf32_t* out) {
    const int      nt   = s->ntaps;
    const int16_t* hI   = s->hI;
    const int16_t* hQ   = s->hQ;
    const float    kI = s->kI, kQ = s->kQ, sc = s->scale;
    const int      flip = s->flip;
    for (int i = 0; i < nout; i++) {
        const int16_t* p  = x + 2 * i * D;
        int32_t        aI = 0, aQ = 0;
        for (int j = 0; j < nt; j += 4) {
            aI += (int32_t)hI[j] * p[2 * j] + (int32_t)hI[j + 1] * p[2 * j + 3] +
                  (int32_t)hI[j + 2] * p[2 * j + 4] + (int32_t)hI[j + 3] * p[2 * j + 7];
            aQ += (int32_t)hQ[j] * p[2 * j + 1] + (int32_t)hQ[j + 1] * p[2 * j + 2] +
                  (int32_t)hQ[j + 2] * p[2 * j + 5] + (int32_t)hQ[j + 3] * p[2 * j + 6];
        }
        float re = ((float)aI - kI) * sc;
        float im = ((float)aQ - kQ) * sc;
        if (flip && (i & 1)) {
            re = -re;
            im = -im;
        }
        out[i].re = re;
        out[i].im = im;
    }
}

#ifdef DSP_HAVE_PIE
#define S1_CHUNK_OUT 96  // outputs per CU8 -> int16 conversion round

// Scratch for the conversion; stage1_run() is only ever called from the radio task.
#define S1_SCRATCH_SAMPLES (S1_CHUNK_OUT * 8 + STAGE1_MAX_TAPS + 16)
static int16_t s1_i16[2 * S1_SCRATCH_SAMPLES] DSP_ALIGNED16;
#endif

int DSP_HOT stage1_run(const stage1_t* s, const uint8_t* raw, int nsamp, cf32_t* out, int* consumed) {
    const int nt = s->ntaps, D = s->decim;
    int n = 0, pos = 0;
#ifdef DSP_HAVE_PIE
    if (dsp_pie_state > 0) {
        while (pos + nt <= nsamp) {
            int no = (nsamp - pos - nt) / D + 1;
            if (no > S1_CHUNK_OUT) no = S1_CHUNK_OUT;
            const int fit = (S1_SCRATCH_SAMPLES - 16 - nt) / D + 1;  // never overrun the scratch
            if (no > fit) no = fit;
            if (s->flip && (no & 1)) no--;  // keep the (-1)^m phase of the fs/4 fold across calls
            if (no <= 0) break;
            const int nin = (no - 1) * D + nt;
            cu8_to_s16(raw + 2 * pos, nin, s1_i16);
            s1_block(s, s1_i16, no, out + n);
            n   += no;
            pos += no * D;
        }
        *consumed = pos;
        return n;
    }
#endif
    // Plain C: the compact path straight over the CU8 bytes. Rounds of 512 outputs keep the bound
    // independent of the caller's buffer (a whole 16 KB read is 1020 outputs at decim 8).
    while (pos + nt <= nsamp) {
        int no = (nsamp - pos - nt) / D + 1;
        if (no > 512) no = 512;
        if (s->flip && (no & 1)) no--;  // keep the (-1)^m phase of the fs/4 fold across calls
        if (no <= 0) break;
        s1_block_cu8(s, raw + 2 * pos, no, D, out + n);
        n   += no;
        pos += no * D;
    }
    *consumed = pos;
    return n;
}

int DSP_HOT stage1_run_s16(const stage1_t* s, const int16_t* x, int nsamp, cf32_t* out, int* consumed) {
    const int nt = s->ntaps, D = s->decim;
    int n = 0, pos = 0;
#ifdef DSP_HAVE_PIE
    if (dsp_pie_state > 0) {
        int no = (nsamp - nt) / D + 1;
        if (no < 0) no = 0;
        if (s->flip && (no & 1)) no--;
        s1_block(s, x, no, out);
        *consumed = no * D;
        return no;
    }
#endif
    while (pos + nt <= nsamp) {
        int no = (nsamp - pos - nt) / D + 1;
        if (no > 512) no = 512;
        if (s->flip && (no & 1)) no--;
        if (no <= 0) break;
        s1_block_s16c(s, x + 2 * pos, no, D, out + n);
        n   += no;
        pos += no * D;
    }
    *consumed = pos;
    return n;
}

// ---- 2:1 decimator --------------------------------------------------------------------------------

void dec2_init(dec2_t* d, int ntaps, float fc, float atten_db) {
    if (ntaps > DEC2_MAX_TAPS) ntaps = DEC2_MAX_TAPS;
    int nt = (ntaps + 7) & ~7;
    float h[DEC2_MAX_TAPS];
    dsp_design_lowpass(h, nt, fc, atten_db);
    int16_t c[DEC2_MAX_TAPS];
    for (int j = 0; j < nt; j++) c[j] = (int16_t)lrintf(h[j] * 32768.0f);
    for (int ph = 0; ph < DEC2_PHASES; ph++) {
        int16_t* row = d->c[ph];
        memset(row, 0, sizeof(int16_t) * (DEC2_MAX_TAPS + 16));
        for (int j = 0; j < nt; j++) row[2 * ph + j] = c[j];
    }
    d->ntaps = nt;
}

// Real filter on the separate I and Q arrays: output i reads from I/Q[2i], which is 4i bytes off the
// start, so only the 0/4/8/12-byte alignments of a 16-byte vector occur.
static DSP_HOT int dec2_block(const dec2_t* d, const int16_t* I, const int16_t* Q, int nout, int16_t* out) {
    const int nt = d->ntaps;
    for (int i = 0; i < nout; i++) {
        const int pos  = 2 * i;
        const int ph   = (pos & 7) >> 1;   // 0..3, coefficient row shifted by 2*ph samples
        const int base = pos - 2 * ph;
        const int nv   = NV_EVEN(2 * ph + nt);
        const int32_t aI = dot_win(I + base, d->c[ph], nv);
        const int32_t aQ = dot_win(Q + base, d->c[ph], nv);
        out[2 * i]     = (int16_t)((aI + 16384) >> 15);  // Q15, unity DC gain: 128 in stays 128 out
        out[2 * i + 1] = (int16_t)((aQ + 16384) >> 15);
    }
    return nout;
}

#define DEC2_CHUNK 192  // outputs per CU8 -> int16 conversion round

static int16_t dec2_i[2][DEC2_CHUNK * 2 + DEC2_MAX_TAPS + 16] DSP_ALIGNED16;
static int16_t dec2_q[2][DEC2_CHUNK * 2 + DEC2_MAX_TAPS + 16] DSP_ALIGNED16;
static int16_t dec2_o[2 * DEC2_CHUNK] DSP_ALIGNED16;

int DSP_HOT dec2_run(const dec2_t* d, const uint8_t* raw, int nsamp, int16_t* out, uint8_t* cu8, int* consumed) {
    const int nt = d->ntaps;
    int n = 0, pos = 0;
    while (pos + nt <= nsamp) {
        int no = (nsamp - pos - nt) / DEC2_DECIM + 1;
        if (no > DEC2_CHUNK) no = DEC2_CHUNK;
        const int nin = DEC2_DECIM * (no - 1) + nt;
        cu8_to_iq(raw + 2 * pos, nin, dec2_i[0], dec2_q[0]);
        dec2_block(d, dec2_i[0], dec2_q[0], no, dec2_o);
        memcpy(out + 2 * n, dec2_o, sizeof(int16_t) * (size_t)(2 * no));
        if (cu8) {
            for (int i = 0; i < 2 * no; i++) {
                int v = dec2_o[i];
                if (v < 0) v = 0;
                if (v > 255) v = 255;
                cu8[2 * n + i] = (uint8_t)v;
            }
        }
        n   += no;
        pos += DEC2_DECIM * no;
    }
    *consumed = pos;
    return n;
}

// ---- Complex NCO ----------------------------------------------------------------------------------

void nco_reset(nco_t* n) {
    n->osc.re  = 1.0f;
    n->osc.im  = 0.0f;
    n->step.re = 1.0f;
    n->step.im = 0.0f;
}

void nco_tune(nco_t* n, float hz, float fs) {
    float w    = -2.0f * PI_F * hz / fs;
    n->step.re = cosf(w);
    n->step.im = sinf(w);
}

void nco_run(nco_t* n, cf32_t* io, int count) {
    cf32_t o = n->osc, st = n->step;
    for (int i = 0; i < count; i++) {
        float re = io[i].re * o.re - io[i].im * o.im;
        float im = io[i].re * o.im + io[i].im * o.re;
        io[i].re = re;
        io[i].im = im;
        float t  = o.re * st.re - o.im * st.im;
        o.im     = o.re * st.im + o.im * st.re;
        o.re     = t;
    }
    // Keep the recursive oscillator on the unit circle.
    float corr = 1.5f - 0.5f * (o.re * o.re + o.im * o.im);
    n->osc.re  = o.re * corr;
    n->osc.im  = o.im * corr;
}

// ---- Complex FIR ---------------------------------------------------------------------------------

bool cfir_init(cfir_t* f, int ntaps, int decim, int max_in) {
    memset(f, 0, sizeof(*f));
    f->ntaps = ntaps;
    f->decim = decim;
    f->cap   = ntaps + decim + max_in;
    f->taps  = dsp_alloc(sizeof(float) * (size_t)ntaps);
    f->buf   = dsp_alloc(sizeof(cf32_t) * (size_t)f->cap);
    if (!f->taps || !f->buf) return false;
    memset(f->taps, 0, sizeof(float) * (size_t)ntaps);
    cfir_reset(f);
    return true;
}

void cfir_reset(cfir_t* f) {
    // Prime with ntaps-1 zeros so the first output is aligned with the first input.
    f->fill = f->ntaps - 1;
    memset(f->buf, 0, sizeof(cf32_t) * (size_t)f->fill);
}

void cfir_design(cfir_t* f, float fc, float atten_db) {
    dsp_design_lowpass(f->taps, f->ntaps, fc, atten_db);
    cfir_reset(f);
}

int DSP_HOT cfir_run(cfir_t* f, const cf32_t* in, int n, cf32_t* out) {
    if (n > f->cap - f->fill) n = f->cap - f->fill;
    memcpy(f->buf + f->fill, in, sizeof(cf32_t) * (size_t)n);
    f->fill += n;
    const int    nt = f->ntaps;
    const float* h  = f->taps;
    int          no = 0, pos = 0;
    while (pos + nt <= f->fill) {
        const cf32_t* p  = f->buf + pos;
        float         ar = 0.0f, ai = 0.0f, br = 0.0f, bi = 0.0f;
        int           j  = 0;
        for (; j + 1 < nt; j += 2) {
            ar += h[j] * p[j].re;
            ai += h[j] * p[j].im;
            br += h[j + 1] * p[j + 1].re;
            bi += h[j + 1] * p[j + 1].im;
        }
        if (j < nt) {
            ar += h[j] * p[j].re;
            ai += h[j] * p[j].im;
        }
        out[no].re = ar + br;
        out[no].im = ai + bi;
        no++;
        pos += f->decim;
    }
    f->fill -= pos;
    memmove(f->buf, f->buf + pos, sizeof(cf32_t) * (size_t)f->fill);
    return no;
}

// ---- Real FIR ------------------------------------------------------------------------------------

bool rfir_init(rfir_t* f, int ntaps, int decim, int max_in) {
    memset(f, 0, sizeof(*f));
    f->ntaps = ntaps;
    f->decim = decim;
    f->cap   = ntaps + decim + max_in;
    f->taps  = dsp_alloc(sizeof(float) * (size_t)ntaps);
    f->buf   = dsp_alloc(sizeof(float) * (size_t)f->cap);
    if (!f->taps || !f->buf) return false;
    memset(f->taps, 0, sizeof(float) * (size_t)ntaps);
    rfir_reset(f);
    return true;
}

void rfir_reset(rfir_t* f) {
    f->fill = f->ntaps - 1;
    memset(f->buf, 0, sizeof(float) * (size_t)f->fill);
}

void rfir_design(rfir_t* f, float fc, float atten_db) {
    dsp_design_lowpass(f->taps, f->ntaps, fc, atten_db);
    rfir_reset(f);
}

int DSP_HOT rfir_run(rfir_t* f, const float* in, int n, float* out) {
    if (n > f->cap - f->fill) n = f->cap - f->fill;
    memcpy(f->buf + f->fill, in, sizeof(float) * (size_t)n);
    f->fill += n;
    const int    nt = f->ntaps;
    const float* h  = f->taps;
    int          no = 0, pos = 0;
    while (pos + nt <= f->fill) {
        const float* p = f->buf + pos;
        float        a = 0.0f, b = 0.0f;
        int          j = 0;
        for (; j + 1 < nt; j += 2) {
            a += h[j] * p[j];
            b += h[j + 1] * p[j + 1];
        }
        if (j < nt) a += h[j] * p[j];
        out[no++] = a + b;
        pos      += f->decim;
    }
    f->fill -= pos;
    memmove(f->buf, f->buf + pos, sizeof(float) * (size_t)f->fill);
    return no;
}

// ---- Biquads (RBJ cookbook) ----------------------------------------------------------------------

void biquad_lowpass(biquad_t* q, float fc, float fs, float Q) {
    float w0 = 2.0f * PI_F * fc / fs;
    float cs = cosf(w0), al = sinf(w0) / (2.0f * Q);
    float a0 = 1.0f + al;
    q->b0    = (1.0f - cs) * 0.5f / a0;
    q->b1    = (1.0f - cs) / a0;
    q->b2    = q->b0;
    q->a1    = -2.0f * cs / a0;
    q->a2    = (1.0f - al) / a0;
    q->z1 = q->z2 = 0.0f;
}

void biquad_highpass(biquad_t* q, float fc, float fs, float Q) {
    float w0 = 2.0f * PI_F * fc / fs;
    float cs = cosf(w0), al = sinf(w0) / (2.0f * Q);
    float a0 = 1.0f + al;
    q->b0    = (1.0f + cs) * 0.5f / a0;
    q->b1    = -(1.0f + cs) / a0;
    q->b2    = q->b0;
    q->a1    = -2.0f * cs / a0;
    q->a2    = (1.0f - al) / a0;
    q->z1 = q->z2 = 0.0f;
}

// ---- SSB -----------------------------------------------------------------------------------------

#define SSB_AGC_TARGET   0.35f     // audio peak the AGC steers to
#define SSB_AGC_MAX_GAIN 10000.0f  // 80 dB
#define SSB_AGC_ATTACK   0.2f      // per 12 kHz sample
#define SSB_AGC_HANG     3000      // 0.25 s
#define SSB_AGC_DECAY    0.99985f  // then about 0.55 s time constant

bool ssb_init(ssb_t* s, int max_in) {
    memset(s, 0, sizeof(*s));
    if (!cfir_init(&s->dec, 24, 4, max_in)) return false;
    if (!cfir_init(&s->chan, 128, 1, max_in / 4 + 4)) return false;
    // Decimator: only what would alias into the sideband filter has to go (beyond 10.4 kHz).
    cfir_design(&s->dec, 6000.0f / (float)SSB_IN_RATE, 60.0f);
    cfir_design(&s->chan, 1400.0f / (float)(SSB_IN_RATE / 4), 60.0f);
    // Interpolator back to 48 kHz: audio ends at 2.9 kHz, its first image starts at 9.1 kHz.
    dsp_design_lowpass(s->up_h, SSB_UP_TAPS, 6000.0f / (float)SSB_IN_RATE, 60.0f);
    for (int i = 0; i < SSB_UP_TAPS; i++) s->up_h[i] *= (float)SSB_UP;
    s->agc = true;
    ssb_tune(s, 1, 0.0f);
    ssb_reset(s);
    return true;
}

void ssb_reset(ssb_t* s) {
    cfir_reset(&s->dec);
    cfir_reset(&s->chan);
    s->osc.re   = 1.0f;
    s->osc.im   = 0.0f;
    s->ph       = 0;
    s->env      = 0.0f;
    s->hang     = 0;
    s->settle   = s->chan.ntaps + 32;
    s->level_db = -200.0f;
    memset(s->up_x, 0, sizeof(s->up_x));
}

void ssb_tune(ssb_t* s, int sideband, float offset_hz) {
    s->sideband = sideband < 0 ? -1 : 1;
    float w     = -2.0f * PI_F * (offset_hz + (float)s->sideband * SSB_PITCH_HZ) / (float)SSB_IN_RATE;
    s->step.re  = cosf(w);
    s->step.im  = sinf(w);
}

int DSP_HOT ssb_run(ssb_t* s, cf32_t* io, int n, float* out) {
    // cos(2 pi k / 8); the sine is the same table a quarter turn back.
    static const float c8[8] = {1.0f, 0.70710678f, 0.0f, -0.70710678f, -1.0f, -0.70710678f, 0.0f, 0.70710678f};

    cf32_t o = s->osc, st = s->step;
    for (int i = 0; i < n; i++) {
        float re = io[i].re * o.re - io[i].im * o.im;
        float im = io[i].re * o.im + io[i].im * o.re;
        io[i].re = re;
        io[i].im = im;
        float t  = o.re * st.re - o.im * st.im;
        o.im     = o.re * st.im + o.im * st.re;
        o.re     = t;
    }
    // Keep the recursive oscillator on the unit circle.
    float corr = 1.5f - 0.5f * (o.re * o.re + o.im * o.im);
    s->osc.re  = o.re * corr;
    s->osc.im  = o.im * corr;

    n = cfir_run(&s->dec, io, n, io);
    n = cfir_run(&s->chan, io, n, io);
    if (n <= 0) return 0;

    const float sb    = (float)s->sideband;
    const int   nx    = SSB_UP_TAPS / SSB_UP;
    float       power = 0.0f;
    for (int i = 0; i < n; i++) {
        float p2  = io[i].re * io[i].re + io[i].im * io[i].im;
        power    += p2;
        float gain = 1.0f;
        if (s->agc) {
            float mag = sqrtf(p2);
            if (s->settle > 0) {
                // After a reset the envelope is unknown: follow the signal at once and stay silent,
                // instead of starting at full gain.
                s->settle--;
                if (mag > s->env) s->env = mag;
                s->hang = SSB_AGC_HANG / 4;
                mag     = 0.0f;
                io[i].re = io[i].im = 0.0f;
            } else if (mag > s->env) {
                s->env += SSB_AGC_ATTACK * (mag - s->env);
                s->hang = SSB_AGC_HANG;
            } else if (s->hang > 0) {
                s->hang--;
            } else {
                s->env *= SSB_AGC_DECAY;
            }
            gain = SSB_AGC_TARGET / (s->env + SSB_AGC_TARGET / SSB_AGC_MAX_GAIN);
        }
        // Real part of z * exp(+-j 2 pi 1500 t): the sideband centre goes back to 1.5 kHz audio.
        float a = (io[i].re * c8[s->ph] - sb * io[i].im * c8[(s->ph + 6) & 7]) * gain;
        s->ph   = (s->ph + 1) & 7;

        memmove(s->up_x + 1, s->up_x, sizeof(float) * (size_t)(nx - 1));
        s->up_x[0] = a;
        for (int p = 0; p < SSB_UP; p++) {
            float acc = 0.0f;
            for (int k = 0; k < nx; k++) acc += s->up_h[p + SSB_UP * k] * s->up_x[k];
            out[i * SSB_UP + p] = acc;
        }
    }
    s->level_db = 10.0f * log10f(power / (float)n + 1e-20f);
    return n * SSB_UP;
}

// ---- FFT -----------------------------------------------------------------------------------------

float         dsp_hann[DSP_FFT_MAX];
static bool   fft_ready = false;

#ifdef ESP_PLATFORM
// On the badge the transform itself is esp-dsp's: dsps_fft2r_fc32 resolves to the P4-optimised
// version, which is several times faster than the hand-written loop below and only needs its
// twiddle table built once. Same unnormalised transform, and after dsps_bit_rev_fc32 the bins come
// out in natural order, so the spectrum code does not change. The window stays ours: it is shared
// with the shorter sizes (fft_bins_idx).
static bool fft_esp_ok  = false;
static bool fft_use_esp = true;  // runtime A/B, see `fftesp` on the console
#else
static cf32_t fft_tw[DSP_FFT_MAX / 2];
#endif

void dsp_fft_init(void) {
    if (fft_ready) return;
    for (int i = 0; i < DSP_FFT_MAX; i++) {
        dsp_hann[i] = 0.5f - 0.5f * cosf(2.0f * PI_F * (float)i / (float)DSP_FFT_MAX);
    }
#ifdef ESP_PLATFORM
    fft_esp_ok = dsps_fft2r_init_fc32(NULL, DSP_FFT_MAX) == ESP_OK;
#else
    for (int i = 0; i < DSP_FFT_MAX / 2; i++) {
        float a      = -2.0f * PI_F * (float)i / (float)DSP_FFT_MAX;
        fft_tw[i].re = cosf(a);
        fft_tw[i].im = sinf(a);
    }
#endif
    fft_ready = true;
}

// A/B switch for the transform at run time (console `fftesp 0|1`): the spectrum is redrawn every
// frame, so a regression shows in fps and can be measured in one boot instead of two flashes.

int dsp_fft_esp_set(int on) {
#ifdef ESP_PLATFORM
    if (on >= 0) {
        if (!fft_ready) dsp_fft_init();
        fft_use_esp = on != 0 && fft_esp_ok;
    }
    return (fft_use_esp && fft_esp_ok) ? 1 : 0;
#else
    (void)on;
    return 0;
#endif
}

void dsp_fft(cf32_t* x, int n) {
#ifdef ESP_PLATFORM
    if (fft_use_esp && fft_esp_ok) {
        dsps_fft2r_fc32((float*)x, n);
        dsps_bit_rev_fc32((float*)x, n);
        return;
    }
#endif
    // Bit reversal
    for (int i = 1, j = 0; i < n; i++) {
        int bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            cf32_t t = x[i];
            x[i]     = x[j];
            x[j]     = t;
        }
    }
    for (int len = 2; len <= n; len <<= 1) {
        int half = len >> 1;
        int step = DSP_FFT_MAX / len;
        for (int i = 0; i < n; i += len) {
            cf32_t* a = x + i;
            cf32_t* b = a + half;
            for (int k = 0; k < half; k++) {
#ifndef ESP_PLATFORM
                cf32_t w  = fft_tw[k * step];
                float  tr = b[k].re * w.re - b[k].im * w.im;
                float  ti = b[k].re * w.im + b[k].im * w.re;
#else
                float  co = cosf(-2.0f * PI_F * (float)(k * step) / (float)DSP_FFT_MAX);
                float  si = sinf(-2.0f * PI_F * (float)(k * step) / (float)DSP_FFT_MAX);
                float  tr = b[k].re * co - b[k].im * si;
                float  ti = b[k].re * si + b[k].im * co;
#endif
                b[k].re   = a[k].re - tr;
                b[k].im   = a[k].im - ti;
                a[k].re  += tr;
                a[k].im  += ti;
            }
        }
    }
}
