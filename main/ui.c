// SPDX-License-Identifier: AGPL-3.0-only
// Display: spectrum, waterfall, status panel and a small scope / constellation widget.
//
// The pax buffers wrap the MIPI-DSI panel's own two framebuffers, so presenting a frame is a flip.
// The panel is 480x800 RGB888 (bytes B,G,R) mounted rotated: logical pixel (lx,ly) of the 800x480
// landscape view lives at raw index lx*480 + (479-ly). A logical column is therefore one contiguous
// run of memory, bottom pixel first, and everything here draws column by column.
//
// Text goes through pax into small cached label buffers with the same rotated layout; they are only
// re-rendered when their string changes and only pasted into a framebuffer that lacks them.

#include "ui.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include "app.h"
#include "bsp/display.h"
#include "decoder.h"
#include "esp_heap_caps.h"
#include "mode_ext.h"
#include "esp_lcd_mipi_dsi.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "pax_fonts.h"
#include "pax_gfx.h"
#include "pax_text.h"

static const char TAG[] = "ui";
extern volatile uint32_t g_loop_stage;

#define LW    800
#define LH    480
#define RAW_W 480

#define TOP_H    28
#define SPEC_Y0  28
#define SPEC_Y1  155
#define SPEC_H   (SPEC_Y1 - SPEC_Y0 + 1)
#define SCALE_Y  156
#define SCALE_H  16
#define WF_Y0    172
#define WF_H     150
#define PANEL_Y  322
#define LINE_H   20
#define PANEL_N  (2 + DEC_LINES)
#define PANEL_W  600
#define WID_X    600
#define WID_W    200
#define WID_Y    322
#define WID_H    140
#define HELP_Y   462
#define HELP_H   18

#define COL_BG       0x05080c
#define COL_GRID     0x18222e
#define COL_CENTER   0xff4a4a  // tuned frequency (the carrier, in the SSB modes)
#define COL_CENTER_F 0x8a3030  // ... where it runs through the filled part of the spectrum
#define COL_BAND     0x2a2208  // demodulated band: background,
#define COL_BAND_GR  0x4a3c12  // grid lines,
#define COL_BAND_F   0x7a5c14  // the spectrum inside it,
#define COL_BAND_E   0xffc040  // and its edges,
#define COL_BAND_EF  0xc8962a  // which stay visible under the spectrum line
#define COL_FILL     0x0c3554
#define COL_LINE     0x6fd8ff
#define COL_WID_BG   0x080c12
#define COL_WID_AXIS 0x1c2836
#define COL_WID_MARK 0x4a6480
#define COL_TRACE    0x7dff8a

#define PAX_BAR_BG 0xff101820
#define PAX_PANEL  0xff05080c

typedef struct {
    pax_buf_t buf;
    uint8_t*  px;
    int       x, y, w, h;
    uint8_t   dirty;  // bit n: framebuffer n does not have the current content
    char      key[160];
} label_t;

static pax_buf_t fb[2];
static uint8_t*  fbp[2];
static int       fb_cur;
static size_t    disp_h_res, disp_v_res;
static bool      endian_big;

static label_t lbl_top, lbl_scale, lbl_help, lbl_line[PANEL_N];
static label_t lbl_keys;   // F4: the list of keys, over the spectrum and waterfall; made when first asked for
static label_t lbl_msgs;   // F5: the received messages, in the same place
static label_t lbl_calls;  // Fn+F5: the call history, in the same place
static label_t lbl_modes;  // TAB: the mode picker, over the middle of the screen

static cf32_t   fftbuf[DSP_FFT_MAX] DSP_ALIGNED16;
static float    spec_db[LW];
static uint8_t  spec_y[LW];
static bool     tick_col[LW];
static uint8_t* wf;  // [x * WF_H + row], palette indexes
static int      wf_head;
static uint32_t wf_seq;  // rows the waterfall has scrolled: wf_head on its own repeats every WF_H rows
static uint32_t pal[256];  // as the panel takes it: B in the low byte
static float    floor_db  = -90.0f;
static bool     floor_set = false;
static float    noise_dbhz;  // noise floor as a density, so that it means the same in both views
static bool     noise_set = false;
static float    snr_db;      // demodulated band over that floor
static float    view_hz_per_px = (float)RTL_RATE / (float)LW;  // one screen column
static int      view_fft_n     = DSP_FFT_MAX;                 // bins the trace is drawn from
static uint32_t view_freq;         // tuned frequency of the snapshot on screen
static uint32_t view_center_hz;    // ... and the frequency the view puts at column LW / 2
static int      vfo_col = LW / 2;  // column the tuned frequency is drawn in
static int      band_x0 = LW / 2, band_x1 = LW / 2;  // columns of the demodulated band (may lie off screen)

// ---- tuning and the view -------------------------------------------------------------------------
// Contract with the DSP / radio task (radio.c), which owns the front end and the soft tune:
//   g_set.freq_hz is the frequency the receiver demodulates, the VFO. The keyboard, the console, the
//   memories and the TETRA follow all move it, in both tuning modes.
//   g_snap.freq_hz is the VFO at the moment the snapshot was taken and g_snap.off_hz is how far the
//   hardware actually sits from it: radio.c keeps the front end where it is and shifts the channel
//   with its NCO when it can, so off_hz may be non-zero. The hardware frequency is therefore
//   g_snap.freq_hz - g_snap.off_hz, and its bin in the snapshot is fs/4 (wide view) or 0 (zoom).
//   The column of an absolute frequency f is LW/2 + (f - hardware_freq) / view_hz_per_px.
// ONE INVARIANT holds this file together: view_hz_per_px is the width of a screen column, and the
// bin the column draws is stepped by fft_n/LW, so
//     bin_step * (rate / fft_n) == view_hz_per_px  =>  view_hz_per_px = rate / LW.
// It used to be rate/fft_n with one bin per column; when the FFT-bins setting made the step
// fft_n/LW the two disagreed by exactly that factor, so the trace (drawn from the bins) and the
// marker/band/ticks/span (drawn from view_hz_per_px) were 2.56x apart at the default 2048 bins and
// putting the marker on a carrier left the demodulator short by the difference. Everything that
// converts between Hz and columns goes through view_hz_per_px, so the whole picture agrees again.
// This file keeps its own view_center_hz, the frequency it puts at column LW / 2: with vfo_mode 0 it
// follows g_snap.freq_hz, so tuning moves the whole span; with vfo_mode 1 it stays where it was left,
// so the tuned frequency (vfo_col) moves inside a span that stands still. Neither needs radio.c to
// change: with the VFO mode on and the front end still following every step, the shift applied to the
// drawing cancels the movement of the front end, and once radio.c soft-tunes a fixed span with its
// NCO the hardware frequency stays at view_center_hz and nothing is shifted at all.

char          ui_entry[20];
volatile bool ui_entry_active;
volatile float g_ui_fps;

// ---- raw drawing ---------------------------------------------------------------------------------

static inline uint8_t* col_ptr(uint8_t* base, int lx, int ly_bottom) {
    return base + ((size_t)lx * RAW_W + (size_t)(RAW_W - 1 - ly_bottom)) * 3;
}

static inline void put(uint8_t* p, uint32_t rgb) {
    p[0] = (uint8_t)rgb;
    p[1] = (uint8_t)(rgb >> 8);
    p[2] = (uint8_t)(rgb >> 16);
}

// A four-byte store into the pixel stream. Three bytes per pixel divide evenly into twelve, so the
// pattern of four pixels repeats every twelve bytes and the aligned start of any run is a whole
// number of four-pixel groups into it: three 32-bit stores write four pixels.
static inline void store32(uint8_t* p, uint32_t v) {
    *(uint32_t*)(void*)p = v;
}

static inline void put4(uint8_t* p, uint32_t c0, uint32_t c1, uint32_t c2, uint32_t c3) {
    store32(p, (c0 & 0xffffffu) | (c1 << 24));
    store32(p + 4, ((c1 >> 8) & 0xffffu) | (c2 << 16));
    store32(p + 8, ((c2 >> 16) & 0xffu) | (c3 << 8));
}

// One colour over n pixels: the head of the run is moved up to a four-byte boundary a pixel at a
// time, then four pixels at a time, and the tail goes out one by one. Nothing outside the run is
// written. Short runs, which are most of the spectrum's, skip the alignment and the 12-byte blocks.
static void fill_run(uint8_t* p, int n, uint32_t rgb) {
    uint32_t b0 = rgb & 0xffu, b1 = (rgb >> 8) & 0xffu, b2 = (rgb >> 16) & 0xffu;
    if (n < 8) {
        for (; n > 0; n--, p += 3) put(p, rgb);
        return;
    }
    while (n > 0 && ((uintptr_t)p & 3u)) {
        p[0] = (uint8_t)b0;
        p[1] = (uint8_t)b1;
        p[2] = (uint8_t)b2;
        p += 3;
        n--;
    }
    if (n >= 4) {
        uint32_t w0 = b0 | b1 << 8 | b2 << 16 | b0 << 24;
        uint32_t w1 = b1 | b2 << 8 | b0 << 16 | b1 << 24;
        uint32_t w2 = b2 | b0 << 8 | b1 << 16 | b2 << 24;
        for (; n >= 4; n -= 4, p += 12) {
            store32(p, w0);
            store32(p + 4, w1);
            store32(p + 8, w2);
        }
    }
    for (; n > 0; n--, p += 3) put(p, rgb);
}

static void fill_rect(uint8_t* base, int x, int y, int w, int h, uint32_t rgb) {
    for (int lx = x; lx < x + w; lx++) fill_run(col_ptr(base, lx, y + h - 1), h, rgb);
}

static inline void plot(uint8_t* base, int lx, int ly, uint32_t rgb) {
    if ((unsigned)lx >= LW || (unsigned)ly >= LH) return;
    put(col_ptr(base, lx, ly), rgb);
}

// ---- labels --------------------------------------------------------------------------------------

static bool label_init(label_t* l, int x, int y, int w, int h) {
    memset(l, 0, sizeof(*l));
    // Natural orientation: the framebuffer is column major, but rendering into a rotated canvas made
    // every glyph pixel go through a coordinate transform (a 600 px line cost 59 ms). The paste below
    // is per pixel instead, which is a few hundred microseconds.
    pax_buf_init(&l->buf, NULL, w, h, PAX_BUF_24_888RGB);
    pax_buf_reversed(&l->buf, endian_big);
    l->px = (uint8_t*)pax_buf_get_pixels(&l->buf);
    l->x  = x;
    l->y  = y;
    l->w  = w;
    l->h  = h;
    l->key[0] = 1;  // never equal to a real string
    l->key[1] = 0;
    return l->px != NULL;
}

// Returns true when the label has to be redrawn for this key.
static bool label_changed(label_t* l, const char* key) {
    if (strncmp(l->key, key, sizeof(l->key) - 1) == 0) return false;
    snprintf(l->key, sizeof(l->key), "%.*s", (int)sizeof(l->key) - 1, key);
    return true;
}

static void label_done(label_t* l) {
    // Do not pax_join() here: the async renderer's worker runs at priority 1 and can be starved
    // by the SDR/DSP task, which would block the whole UI loop inside update_top(). The label is
    // pasted a frame later instead.
    l->dirty = 3;
}

static void label_paste(label_t* l, int fbi) {
    if (!(l->dirty & (1u << fbi)) || !l->px) return;
    for (int ly = 0; ly < l->h; ly++) {
        const uint8_t* src = l->px + (size_t)ly * l->w * 3;
        for (int lx = 0; lx < l->w; lx++, src += 3) {
            uint8_t* d = col_ptr(fbp[fbi], l->x + lx, l->y + ly);
            d[0] = src[0];
            d[1] = src[1];
            d[2] = src[2];
        }
    }
    l->dirty &= (uint8_t)~(1u << fbi);
}

// Marks every cached label dirty. Needed when an overlay that covered them goes away: the raw
// spectrum and waterfall are redrawn each frame, but a label that did not change is otherwise
// left alone and the overlay would stay visible over it.
static void labels_invalidate(void) {
    lbl_top.dirty   = 3;
    lbl_scale.dirty = 3;
    lbl_help.dirty  = 3;
    for (int i = 0; i < PANEL_N; i++) lbl_line[i].dirty = 3;
}

static void label_text(label_t* l, pax_col_t bg, pax_col_t fg, const pax_font_t* font, float size, float x, float y,
                       const char* text) {
    if (!label_changed(l, text)) return;
    pax_background(&l->buf, bg);
    pax_draw_text(&l->buf, fg, font, size, x, y, text);
    label_done(l);
}

// ---- spectrum ------------------------------------------------------------------------------------

static void build_palette(void) {
    // black -> blue -> cyan -> yellow -> red -> white
    static const struct {
        float   pos;
        uint8_t r, g, b;
    } stops[] = {
        {0.00f, 0, 0, 8},     {0.20f, 0, 16, 96},   {0.42f, 0, 150, 200},
        {0.62f, 230, 220, 40}, {0.82f, 235, 40, 20}, {1.00f, 255, 255, 255},
    };
    for (int i = 0; i < 256; i++) {
        float t = (float)i / 255.0f;
        int   s = 0;
        while (s < 4 && t > stops[s + 1].pos) s++;
        float    u = (t - stops[s].pos) / (stops[s + 1].pos - stops[s].pos);
        uint32_t b = (uint32_t)((float)stops[s].b + u * (float)(stops[s + 1].b - stops[s].b));
        uint32_t g = (uint32_t)((float)stops[s].g + u * (float)(stops[s + 1].g - stops[s].g));
        uint32_t r = (uint32_t)((float)stops[s].r + u * (float)(stops[s + 1].r - stops[s].r));
        pal[i]     = (b & 0xffu) | (g & 0xffu) << 8 | (r & 0xffu) << 16;
    }
}

#define SPEC_RANGE_DB 70.0f
#define WF_RANGE_DB   45.0f

static void view_update(void);  // below: where the view sits, from the span and the tuned frequency

static void spectrum_update(void) {
    static uint32_t last_seq = 0;
    static int64_t  last_req = 0;
    int64_t         now      = esp_timer_get_time();
    if (g_snap.seq == last_seq) {
        // Re-arm if a request got lost (zoom toggled mid-request, stream restarted, ...).
        if (now - last_req > 300000) {
            g_snap.req = true;
            last_req   = now;
        }
        return;
    }
    last_seq   = g_snap.seq;
    bool zoom  = g_snap.is_zoom;
    float rate = (float)g_snap.rate;
    view_freq  = g_snap.freq_hz;
    int fft_n  = 2048 >> (g_set.fft_bins_idx & 3);
    if (fft_n < 256) fft_n = 256;
    int hann_step = 2048 / fft_n;
    if (zoom) {
        for (int i = 0; i < fft_n; i++) {
            fftbuf[i].re = g_snap.iq[i].re * dsp_hann[i * hann_step];
            fftbuf[i].im = g_snap.iq[i].im * dsp_hann[i * hann_step];
        }
    } else {
        for (int i = 0; i < fft_n; i++) {
            float w      = dsp_hann[i * hann_step] * (1.0f / 127.5f);
            fftbuf[i].re = ((float)g_snap.raw[2 * i] - 127.5f) * w;
            fftbuf[i].im = ((float)g_snap.raw[2 * i + 1] - 127.5f) * w;
        }
    }
    g_snap.req = true;  // the snapshot is copied, the DSP task may take the next one
    last_req   = now;

    dsp_fft(fftbuf, fft_n);
    // One screen column is rate/LW wide and the trace below steps fft_n/LW bins per column, so the
    // two agree by construction (see the contract at the top of the file).
    view_fft_n     = fft_n;
    view_hz_per_px = rate / (float)LW;
    view_update();  // the view moves with the new span before the trace is placed in it

    // A full-scale sine reads 0 dB (Hann coherent gain 0.5). In the wideband view the channel is
    // at +fs/4 of the raw stream, in the zoomed view the stream is already centred: that bin holds
    // the hardware frequency. The view wants view_center_hz at its centre, which lies
    // off_hz + (view_center_hz - tuned) away from it: in the span mode view_update() has just made
    // view_center_hz the tuned frequency and that is off_hz, as it always was.
    const float norm  = 1.0f / ((float)(fft_n / 2) * (float)(fft_n / 2));
    int64_t     shift = (int64_t)g_snap.off_hz + (int64_t)view_center_hz - (int64_t)g_snap.freq_hz;
    int         center = (zoom ? 0 : fft_n / 4) + (int)lroundf((float)shift / view_hz_per_px);
    static uint16_t hist[128];
    memset(hist, 0, sizeof(hist));
    static float row[LW];
    float        band_sum  = 0.0f;  // the demodulated band, as far as it is on screen
    int          band_cols = 0;
    for (int x = 0; x < LW; x++) {
        int   bin = (center + ((x - LW / 2) * fft_n) / LW) & (fft_n - 1);
        float p   = fftbuf[bin].re * fftbuf[bin].re + fftbuf[bin].im * fftbuf[bin].im;
        if (x >= band_x0 && x <= band_x1) {
            band_sum += p * norm;
            band_cols++;
        }
        float db  = 10.0f * log10f(p * norm + 1e-14f);
        row[x]    = db;
        int h     = (int)(-db);
        if (h < 0) h = 0;
        if (h > 127) h = 127;
        hist[h]++;
    }
    // Noise floor: the level that 15 % of the bins are below.
    int acc = 0, h = 127;
    for (; h > 0; h--) {
        acc += hist[h];
        if (acc >= LW * 15 / 100) break;
    }
    // Signal over noise for the LED. The bins of one spectrum of noise scatter widely: their mean
    // power lies well above the level that 15 % of them are below, 7.9 dB in theory and 6 dB as
    // measured here on an empty channel (window overlap, 1 dB histogram steps). Where the band
    // fills most of the screen there is no noise beside it to measure, and the last value is kept.
    float bin_hz_db = 10.0f * log10f(view_hz_per_px);
    if (band_cols < LW * 6 / 10 || !noise_set) {
        float n = -(float)h + 6.0f - bin_hz_db;
        if (noise_set) noise_dbhz += 0.08f * (n - noise_dbhz);
        else noise_dbhz = n;
    }
    if (band_cols > 0) {
        float s = 10.0f * log10f(band_sum / (float)band_cols + 1e-14f) - bin_hz_db - noise_dbhz;
        if (noise_set) snr_db += 0.15f * (s - snr_db);
        else snr_db = s;
        noise_set = true;
    }

    float target = -(float)h - 8.0f;
    if (!floor_set) {
        floor_db  = target;
        floor_set = true;
        for (int x = 0; x < LW; x++) spec_db[x] = row[x];
    } else {
        floor_db += 0.08f * (target - floor_db);
    }

    wf_head = (wf_head + 1) % WF_H;
    wf_seq++;
    for (int x = 0; x < LW; x++) {
        spec_db[x] += 0.45f * (row[x] - spec_db[x]);
        float v     = (spec_db[x] - floor_db) * ((float)(SPEC_H - 1) / SPEC_RANGE_DB);
        if (v < 0.0f) v = 0.0f;
        if (v > (float)(SPEC_H - 1)) v = (float)(SPEC_H - 1);
        spec_y[x] = (uint8_t)(SPEC_Y1 - (int)v);
        float c   = (row[x] - floor_db - 4.0f) * (255.0f / WF_RANGE_DB);
        if (c < 0.0f) c = 0.0f;
        if (c > 255.0f) c = 255.0f;
        if (wf) wf[x * WF_H + wf_head] = (uint8_t)c;
    }
}

bool ui_snr_db(float* snr) {
    *snr = snr_db;
    return noise_set;
}

// Where the view sits and where the tuned frequency is inside it. In the span mode (vfo_mode 0) the
// view follows the tuning: the tuned frequency of the snapshot is what column LW / 2 shows. In the
// VFO mode (1) the view stays where it was left and the tuned frequency moves inside it; the view
// follows only once the marker reaches the edge, and starts again from the new frequency when that
// is outside the span altogether (a typed frequency, a memory, the TETRA follow). See the contract
// at the top of this file.
static void view_update(void) {
    int64_t freq = (int64_t)g_set.freq_hz;
    if (!g_set.vfo_mode) {
        view_center_hz = view_freq;
        vfo_col        = LW / 2;
        return;
    }
    int64_t half = (int64_t)lroundf(view_hz_per_px * (float)LW * 0.5f);
    if (half < 1) half = 1;
    int64_t d = freq - (int64_t)view_center_hz;
    if (d > half || d < -half) {
        view_center_hz = (uint32_t)freq;  // outside the span: recentre span on VFO
    }
    // Otherwise view_center_hz stays fixed, so the span stands still while the VFO moves inside it.
    // The snapshot only holds view_fft_n bins around the hardware frequency: keep the part of it
    // the screen shows inside them, so that the VFO mode survives a change of rate or of the zoom.
    // (A spectrum shorter than the screen has no slack at all.)
    int64_t slack = (int64_t)lroundf(view_hz_per_px * (float)(view_fft_n - LW) * 0.5f);
    if (slack < 0) slack = 0;
    int64_t hw    = (int64_t)view_freq - (int64_t)g_snap.off_hz;
    int64_t lo    = hw - slack < 0 ? 0 : hw - slack;
    int64_t hi    = hw + slack;
    if ((int64_t)view_center_hz > hi) view_center_hz = (uint32_t)hi;
    else if ((int64_t)view_center_hz < lo) view_center_hz = (uint32_t)lo;
    vfo_col = LW / 2 + (int)lroundf((float)(freq - (int64_t)view_center_hz) / view_hz_per_px);
    if (vfo_col < -LW) vfo_col = -LW;
    if (vfo_col > 2 * LW) vfo_col = 2 * LW;
}

// The band the current mode demodulates, in screen columns. The tuned frequency is vfo_col: the
// centre of the screen, unless the VFO mode has moved it off centre. Never narrower than five
// columns, so that it stays a band in the wide view too.
static void band_update(void) {
    int32_t lo, hi;
    mode_band_hz(g_set.mode, &lo, &hi);
    int x0 = vfo_col + (int)lroundf((float)lo / view_hz_per_px);
    int x1 = vfo_col + (int)lroundf((float)hi / view_hz_per_px);
    if (x1 - x0 < 4) {
        // Grow away from the carrier line if the band lies to one side of it (SSB).
        if (lo > 0) x1 = x0 + 4;
        else if (hi < 0) x0 = x1 - 4;
        else x0 = vfo_col - 2, x1 = vfo_col + 2;
    }
    band_x0 = x0;
    band_x1 = x1;
}

// A spectrum column, read from the bottom of the plot up, is the filled area under the trace, the
// trace itself and, above it, the background: grid lines, the tint of the demodulated band, its bar
// along the top and the ticks. The background depends on nothing but the column's colours, so it is
// rendered once per colour combination in internal RAM and a column then ends in a copy. What each
// framebuffer already holds is kept per column, so only what changed since that framebuffer was
// drawn last is written: with the trace near the bottom that is a handful of rows, not all 128.
#define SPEC_CLASSES 8

typedef struct {
    uint32_t bg, grid, fill;
    bool     bar;
    bool     used;
    uint8_t  px[SPEC_H * 3];  // row SPEC_Y1 first, as the panel wants a column
} spec_bg_t;

typedef struct {
    uint32_t seq;  // the waterfall rows this framebuffer was drawn with (0: nothing yet)
    int      x0, x1;  // ... and the band edges
} wf_drawn_t;

static spec_bg_t  spec_bg[SPEC_CLASSES];
static spec_bg_t  spec_bg_other;       // a combination that does not fit in the table
static uint16_t   spec_drawn[2][LW];   // per framebuffer: trace row | background class << 8
static wf_drawn_t wf_drawn[2] = {{0, -1, -1}, {0, -1, -1}};
static uint32_t   wid_seq[2];          // per framebuffer: scope trace it already shows
static bool       grid_row[LH];  // rows that carry a grid line
static bool       grid_ready;

static void grid_prepare(void) {
    if (grid_ready) return;
    for (int db = 10; db < (int)SPEC_RANGE_DB; db += 10) {
        grid_row[SPEC_Y1 - (int)((float)db * (float)(SPEC_H - 1) / SPEC_RANGE_DB)] = true;
    }
    grid_ready = true;
}

// The rendered background of one column's colours, built on first use; the last combination is
// tried first, as the colours only change at the band edges and at the ticks. Returns its slot, or
// -1 when there is no room for it: such a column is drawn in full every frame.
static int spec_bg_class(uint32_t bg, uint32_t grid, uint32_t fill, bool bar) {
    static int last = -1;
    if (last >= 0) {
        const spec_bg_t* t = &spec_bg[last];
        if (t->bg == bg && t->grid == grid && t->fill == fill && t->bar == bar) return last;
    }
    int slot = -1;
    for (int i = 0; i < SPEC_CLASSES; i++) {
        spec_bg_t* t = &spec_bg[i];
        if (t->used && t->bg == bg && t->grid == grid && t->fill == fill && t->bar == bar) {
            slot = i;
            break;
        }
        if (!t->used && slot < 0) slot = i;
    }
    spec_bg_t* t = slot < 0 ? &spec_bg_other : &spec_bg[slot];
    last         = slot;
    t->bg        = bg;
    t->grid      = grid;
    t->fill      = fill;
    t->bar       = bar;
    t->used      = true;
    for (int i = 0; i < SPEC_H; i++) {
        int      ly = SPEC_Y1 - i;
        uint32_t c  = grid_row[ly] ? grid : bg;
        if (bar && ly < SPEC_Y0 + 3) c = COL_BAND_E;
        put(t->px + 3 * i, c);
    }
    return slot;
}

static void draw_spectrum(uint8_t* base, int fbi) {
    grid_prepare();
    uint16_t* drawn    = spec_drawn[fbi];
    int       prev     = spec_y[0];
    int       prev_old = drawn[0] & 0xff;  // the row this framebuffer has for the column before x
    for (int x = 0; x < LW; x++) {
        int      y      = spec_y[x];
        int      y_old  = drawn[x] & 0xff;  // the trace row and background class in the framebuffer
        int      c_old  = drawn[x] >> 8;
        int      lo     = y < prev ? y : prev;  // top of the line segment
        int      hi     = y > prev ? y : prev;
        int      lo_old = y_old < prev_old ? y_old : prev_old;
        int      hi_old = y_old > prev_old ? y_old : prev_old;
        bool     same   = y == y_old && prev == prev_old;
        prev_old        = y_old;
        prev            = y;
        // The demodulated band: tinted, with bright edges and a bar along the top. The tuned
        // frequency is a line of its own; in the SSB modes it is the carrier, beside the band.
        bool     in_band = x >= band_x0 && x <= band_x1;
        bool     edge    = x == band_x0 || x == band_x1;
        uint32_t bg      = in_band ? COL_BAND : (tick_col[x] ? COL_GRID : COL_BG);
        uint32_t grid    = in_band ? COL_BAND_GR : COL_GRID;
        uint32_t fill    = in_band ? COL_BAND_F : COL_FILL;
        if (edge) {
            bg = grid = COL_BAND_E;
            fill      = COL_BAND_EF;
        }
        if (x == vfo_col) {
            bg = grid = COL_CENTER;
            fill      = COL_CENTER_F;
        }
        int            cls   = spec_bg_class(bg, grid, fill, in_band);
        if (same && cls == c_old) continue;  // the column already shows exactly this
        const uint8_t* bgpx  = cls < 0 ? spec_bg_other.px : spec_bg[cls].px;
        uint8_t*       p     = col_ptr(base, x, SPEC_Y1);
        int            under = SPEC_Y1 - hi;  // the filled area under the trace
        // The fill only changes where the trace moves: the rows it left keep it. Rows it has moved
        // down over become part of the line, which is written below anyway.
        if (cls != c_old) {
            if (under > 0) fill_run(p, under, fill);
        } else if (hi < hi_old) {
            fill_run(p + 3 * (SPEC_Y1 - hi_old), hi_old - hi, fill);
        }
        p += 3 * under;
        fill_run(p, hi - lo + 1, COL_LINE);
        p += 3 * (hi - lo + 1);
        int above = lo - SPEC_Y0;  // the background over it
        if (above > 0) {
            // Rows the trace has just left go back to the background; nothing else up there moved.
            if (cls != c_old) memcpy(p, bgpx + 3 * (SPEC_H - above), (size_t)above * 3);
            else if (lo > lo_old) memcpy(p, bgpx + 3 * (SPEC_H - above), (size_t)(lo - lo_old) * 3);
        }
        drawn[x] = cls < 0 ? 0xffff : (uint16_t)(y | cls << 8);
    }
}

// The demodulated band's edges are blended into the waterfall, so that the signal under them stays
// visible.
static inline uint32_t wf_edge(uint32_t c) {
    uint32_t e = COL_BAND_E;
    return (((c & 0xffu) + (e & 0xffu)) >> 1) | ((((c >> 8) & 0xffu) + ((e >> 8) & 0xffu)) >> 1) << 8 |
           ((((c >> 16) & 0xffu) + ((e >> 16) & 0xffu)) >> 1) << 16;
}

// A run of waterfall pixels: palette lookups straight into the framebuffer, four pixels to three
// 32-bit stores. Returns where the last pixel ended, so the column continues where it stopped.
static uint8_t* wf_run(uint8_t* p, const uint8_t* col, int from, int n) {
    int i = from;
    while (n > 0 && ((uintptr_t)p & 3u)) {
        put(p, pal[col[i++]]);
        p += 3;
        n--;
    }
    for (; n >= 4; n -= 4, i += 4, p += 12) put4(p, pal[col[i]], pal[col[i + 1]], pal[col[i + 2]], pal[col[i + 3]]);
    for (; n > 0; n--, i++, p += 3) put(p, pal[col[i]]);
    return p;
}

// The columns of the band's two edges: the same, with that edge blended into every pixel. A band
// one column wide has its two edges in one place, and then the colour is blended twice, as drawing
// the edges one after the other did.
static uint8_t* wf_run_edge(uint8_t* p, const uint8_t* col, int from, int n, bool twice) {
    for (int i = from; n > 0; n--, i++, p += 3) {
        uint32_t c = wf_edge(pal[col[i]]);
        put(p, twice ? wf_edge(c) : c);
    }
    return p;
}

// Rows of one waterfall column, starting at buffer index `from` (the row drawn at the bottom of the
// range) and going up for `n` rows, wrapping at the end of the ring. `edge` blends the demodulated
// band's edge into every pixel; `twice` is the one-column-wide band, where both edges fall on the
// same column and the colour is blended twice, as drawing the edges one after the other did.
static uint8_t* wf_rows(uint8_t* p, const uint8_t* col, int from, int n, bool edge, bool twice) {
    while (n > 0) {
        int run = WF_H - from;
        if (run > n) run = n;
        p = edge ? wf_run_edge(p, col, from, run, twice) : wf_run(p, col, from, run);
        n -= run;
        from = 0;
    }
    return p;
}

// A column of the waterfall is 150 palette lookups. The other framebuffer holds the same picture
// scrolled up by the rows that arrived since it was drawn, so when nothing but those rows has
// changed the column is a copy of it and only them are left to draw. Rows are contiguous in a
// column, bottom pixel at the lowest address, so the copy is one memcpy per column that reads 3 * d
// bytes further up the other column: identical pixels, no palette. Anything else (the band moved,
// the other framebuffer is older than that) falls back to the full redraw.
#define WF_COPY_MAX (WF_H / 4)

static void draw_waterfall(uint8_t* base, int fbi) {
    if (!wf) return;
    // The picture changes only when a row arrives or the band moves; until then this framebuffer
    // already shows exactly it.
    if (wf_drawn[fbi].seq == wf_seq && wf_drawn[fbi].x0 == band_x0 && wf_drawn[fbi].x1 == band_x1) return;
    int other = fbi ^ 1;
    int d     = 0;  // rows to copy: 0 = redraw the columns
    if (wf_drawn[other].seq != 0 && wf_drawn[other].x0 == band_x0 && wf_drawn[other].x1 == band_x1) {
        uint32_t dd = wf_seq - wf_drawn[other].seq;
        if (dd > 0 && dd <= WF_COPY_MAX) d = (int)dd;
    }
    wf_drawn[fbi].seq = wf_seq;
    wf_drawn[fbi].x0  = band_x0;
    wf_drawn[fbi].x1  = band_x1;
    int  oldest    = (wf_head + 1) % WF_H;
    bool same_edge = band_x0 == band_x1;
    for (int x = 0; x < LW; x++) {
        const uint8_t* col  = wf + (size_t)x * WF_H;
        bool           edge = x == band_x0 || x == band_x1;
        uint8_t*       p    = col_ptr(base, x, WF_Y0 + WF_H - 1);
        // The newest row is drawn at the top, so the picture scrolls down.
        if (d > 0) {
            memcpy(p, col_ptr(fbp[other], x, WF_Y0 + WF_H - 1) + 3 * d, (size_t)(WF_H - d) * 3);
            // ... and the d rows that arrived since, newest at the top of the column.
            p = col_ptr(base, x, WF_Y0 + d - 1);
            wf_rows(p, col, (wf_head - (d - 1) + WF_H) % WF_H, d, edge, same_edge && edge);
        } else {
            wf_rows(p, col, oldest, WF_H, edge, same_edge && edge);
        }
    }
}

// The spectrum and the waterfall are drawn incrementally, so both framebuffers have to be told to
// draw every column again when something else has been over them: the key, message and call lists,
// or the mode picker, would otherwise stay visible in the parts they covered.
static void raw_invalidate(void) {
    for (int i = 0; i < 2; i++) {
        memset(spec_drawn[i], 0xff, sizeof(spec_drawn[i]));
        wf_drawn[i].seq = 0;
        wid_seq[i]      = 0;
    }
}

static void update_scale(void) {
    char key[64];
    snprintf(key, sizeof(key), "%u/%d/%d/%d/%d", (unsigned)view_center_hz, (int)(view_hz_per_px * 16.0f), band_x0,
             band_x1, vfo_col);
    if (!label_changed(&lbl_scale, key)) return;
    pax_background(&lbl_scale.buf, 0xff0a1018);
    memset(tick_col, 0, sizeof(tick_col));
    float span = view_hz_per_px * (float)LW;
    int   tick = span > 300000.0f ? 50000 : (span > 80000.0f ? 12500 : 6250);
    // Ticks sit on absolute multiples of the tick spacing.
    int64_t f_left = (int64_t)view_center_hz - (int64_t)(span * 0.5f);
    int64_t f      = (f_left / tick + 1) * tick;
    for (; (float)(f - f_left) < span; f += tick) {
        int x = (int)((float)(f - f_left) / view_hz_per_px);
        if (x < 0 || x >= LW) continue;
        tick_col[x] = true;
        pax_draw_line(&lbl_scale.buf, 0xff607080, (float)x + 0.5f, 0, (float)x + 0.5f, 3);
        char txt[20];
        if (tick >= 50000) {
            snprintf(txt, sizeof(txt), "%u.%02u", (unsigned)(f / 1000000), (unsigned)(f % 1000000 / 10000));
        } else {
            snprintf(txt, sizeof(txt), "%u.%05u", (unsigned)(f / 1000000), (unsigned)(f % 1000000 / 10));
        }
        float tw = (float)strlen(txt) * 7.0f;
        float tx = (float)x - tw * 0.5f;
        if (tx < 1.0f || tx + tw > (float)LW - 1.0f) continue;
        pax_draw_text(&lbl_scale.buf, 0xff9fb4c8, pax_font_sky_mono, 9, tx, 5, txt);
    }
    // The demodulated band as a bar, and the tuned frequency (off centre in the VFO mode).
    int bx0 = band_x0 < 0 ? 0 : band_x0, bx1 = band_x1 >= LW ? LW - 1 : band_x1;
    if (bx1 >= bx0) pax_draw_rect(&lbl_scale.buf, 0xff000000 | COL_BAND_E, (float)bx0, 0, (float)(bx1 - bx0 + 1), 3);
    if (vfo_col >= 0 && vfo_col < LW) {
        pax_draw_rect(&lbl_scale.buf, 0xff000000 | COL_CENTER, (float)(vfo_col - 1), 0, 3, 6);
    }
    label_done(&lbl_scale);
}

// ---- text ----------------------------------------------------------------------------------------

static const char* step_name(uint32_t hz, char* buf, size_t len) {
    if (hz >= 1000000) {
        snprintf(buf, len, "%uM", (unsigned)(hz / 1000000));
    } else if (hz >= 1000 && hz % 1000 == 0) {
        snprintf(buf, len, "%uk", (unsigned)(hz / 1000));
    } else if (hz >= 1000) {
        snprintf(buf, len, "%u.%02uk", (unsigned)(hz / 1000), (unsigned)(hz % 1000 / 10));
    } else {
        snprintf(buf, len, "%uHz", (unsigned)hz);
    }
    return buf;
}

// The span of the spectrum as the screen shows it: the width of the view times how much of the FFT
// the columns cover. Short enough for the top bar: 450k, 56.2k, 1.08M.
static const char* span_name(uint32_t hz, char* buf, size_t len) {
    if (hz >= 1000000) {
        snprintf(buf, len, "%u.%02uM", (unsigned)(hz / 1000000), (unsigned)(hz % 1000000 / 10000));
    } else if (hz >= 100000) {
        snprintf(buf, len, "%uk", (unsigned)(hz / 1000));
    } else if (hz >= 10000) {
        snprintf(buf, len, "%u.%01uk", (unsigned)(hz / 1000), (unsigned)(hz % 1000 / 100));
    } else {
        snprintf(buf, len, "%uHz", (unsigned)hz);
    }
    return buf;
}

// The battery at the right end of the top bar: a small cell filled to the level, the percentage
// under it, both red when empty, through yellow, to green when full. Without a battery (or a
// reading) the cell is empty and the text "--".
#define BAT_RIGHT 799  // right edge of the cell's cap and of the text
#define BAT_BODY  22
#define BAT_FILL  (BAT_BODY - 4)

static pax_col_t battery_colour(int pct) {
    float t = (float)pct / 100.0f;
    float r = t < 0.5f ? 1.0f : 2.0f - 2.0f * t;
    float g = t < 0.5f ? 2.0f * t : 1.0f;
    return 0xff000040 | ((uint32_t)(0x40 + lroundf(0xbf * r)) << 16) | ((uint32_t)(0x40 + lroundf(0xbf * g)) << 8);
}

static void draw_battery(pax_buf_t* b, int pct) {
    const pax_col_t frame = 0xff8090a0;
    float           x     = BAT_RIGHT - 2 - BAT_BODY;
    pax_draw_rect(b, frame, x, 3, BAT_BODY, 1);
    pax_draw_rect(b, frame, x, 11, BAT_BODY, 1);
    pax_draw_rect(b, frame, x, 3, 1, 9);
    pax_draw_rect(b, frame, x + BAT_BODY - 1, 3, 1, 9);
    pax_draw_rect(b, frame, x + BAT_BODY, 6, 2, 3);
    char txt[16];
    if (pct < 0) {
        snprintf(txt, sizeof(txt), "--");
    } else {
        // Two pixels at least, so that an almost empty battery still shows its red.
        int w = (BAT_FILL * pct + 50) / 100;
        pax_draw_rect(b, battery_colour(pct), x + 2, 5, w < 2 ? 2 : w, 5);
        snprintf(txt, sizeof(txt), "%d%%", pct);
    }
    pax_draw_text(b, pct < 0 ? frame : battery_colour(pct), pax_font_sky_mono, 9, BAT_RIGHT - 7.0f * (float)strlen(txt), 14,
                  txt);
}

static void update_top(void) {
    char     freq[32], gain[24], step[16], span[12], vol[16], rec[16], key[160];
    uint32_t f    = g_set.freq_hz;
    int      gi   = g_set.gain_idx;
    int      bat  = g_bat.pct;
    bool     entry = ui_entry_active;
    if (entry) {
        snprintf(freq, sizeof(freq), "> %s_", ui_entry);
    } else {
        snprintf(freq, sizeof(freq), "%u.%06u", (unsigned)(f / 1000000), (unsigned)(f % 1000000));
    }
    if (g_stat.direct) {
        snprintf(gain, sizeof(gain), g_stat.rtl_agc ? "direct AGC" : "direct");
    } else if (gi >= 0 && gi < g_stat.gain_count) {
        snprintf(gain, sizeof(gain), "RF %d.%d dB", g_stat.gains[gi] / 10, g_stat.gains[gi] % 10);
    } else {
        snprintf(gain, sizeof(gain), "RF auto");
    }
    step_name(step_table[g_step_idx], step, sizeof(step));
    // The real width of the view, not the name of the source it comes from.
    span_name((uint32_t)lroundf(view_hz_per_px * (float)LW), span, sizeof(span));
    if (g_set.volume > 0) {
        snprintf(vol, sizeof(vol), "VOL %d", g_set.volume);
    } else {
        snprintf(vol, sizeof(vol), "MUTED");
    }
    // Recording: the length of the audio in the file, which stands still while there is nothing to record.
    rec_state_t rs = g_rec.state;
    uint32_t    rsec = g_rec.ms / 1000;
    if (rs == REC_IDLE) rec[0] = 0;
    else if (rs == REC_STARTING) snprintf(rec, sizeof(rec), "...");
    else if (rsec >= 3600) snprintf(rec, sizeof(rec), "%uh%02u", (unsigned)(rsec / 3600), (unsigned)(rsec / 60 % 60));
    else snprintf(rec, sizeof(rec), "%u:%02u", (unsigned)(rsec / 60), (unsigned)(rsec % 60));
    snprintf(key, sizeof(key), "%s|%s|%s|%s|%s|%s|%d|%d%s|%d|%d|%d", freq, mode_names[g_set.mode], gain, step, span,
             vol, (int)g_set.zoom, (int)(rs != REC_IDLE), rec, bat, (int)g_follow.active, (int)g_set.vfo_mode);
    if (!label_changed(&lbl_top, key)) return;

    g_loop_stage = 441;
    // The columns are laid out for the widest text of each: a frequency entry of 11 characters
    // ends at 300, "TETRA" at 370, "RF 49.6 dB" at 516, "12.50k" at 564, "1.08M" at 607, a
    // recording time at 669, "VOL 100" at 770 and "100%" starts at 771.
    pax_buf_t* b = &lbl_top.buf;
    pax_background(b, PAX_BAR_BG);
    g_loop_stage = 442;
    pax_draw_text(b, entry ? 0xffffe060 : g_follow.active ? 0xffffc040 : 0xffffffff, pax_font_sky_mono, 27, 6, 1, freq);
    if (!entry) pax_draw_text(b, 0xff8090a0, pax_font_sky_mono, 18, 6 + 21 * (float)strlen(freq) + 6, 8, "MHz");
    pax_draw_text(b, 0xff60ff90, pax_font_sky_mono, 18, 300, 5, mode_names[g_set.mode]);
    if (g_follow.active) pax_draw_text(b, 0xffffc040, pax_font_sky_mono, 9, 356, 3, "FLW");
    pax_draw_text(b, 0xffc0d0e0, pax_font_sky_mono, 18, 376, 5, gain);
    pax_draw_text(b, 0xff8090a0, pax_font_sky_mono, 9, 522, 3, "STEP");
    pax_draw_text(b, 0xffc0d0e0, pax_font_sky_mono, 9, 522, 14, step);
    // The span the screen covers, and whether the tuning keys move it or the VFO inside it.
    pax_draw_text(b, g_set.vfo_mode ? 0xffffc040 : 0xff8090a0, pax_font_sky_mono, 9, 569, 3,
                  g_set.vfo_mode ? "VFO" : "SPAN");
    pax_draw_text(b, 0xffc0d0e0, pax_font_sky_mono, 9, 569, 14, span);
    if (rs != REC_IDLE) {
        pax_draw_circle(b, 0xffff2020, 622, 14, 8);
        pax_draw_text(b, 0xffff6050, pax_font_sky_mono, 9, 634, 3, "REC");
        pax_draw_text(b, 0xffffc0b0, pax_font_sky_mono, 9, 634, 14, rec);
    }
    pax_draw_text(b, g_set.volume > 0 ? 0xffc0d0e0 : 0xffff7060, pax_font_sky_mono, 18, 672, 5, vol);
    g_loop_stage = 443;
    draw_battery(b, bat);
    g_loop_stage = 444;
    label_done(&lbl_top);
    g_loop_stage = 445;
}

#define HELP_KEYS    "</> tune  ^/v step  TAB modes  +/- gain  "
#define HELP_FKEYS   "F2 settings  F3 memories  F4 keys  F5 messages  F6 record  F1 exit"
#define HELP_ANALOG  HELP_KEYS "SPACE squelch  S level  " HELP_FKEYS
#define HELP_DIGITAL HELP_KEYS "SPACE timeslot  " HELP_FKEYS
#define HELP_OPENRTX HELP_KEYS "receive only, voice on AMBE/IMBE  " HELP_FKEYS
#define HELP_M17     HELP_KEYS "receive only, voice on Codec 2  " HELP_FKEYS

// Bottom line: the keys, or what the keys do right now (memories, settings, squelch level), or a
// short-lived notice.
void ui_help_text(char* text, size_t len, bool* highlight) {
    mem_ui_t mem = g_mem_ui;
    *highlight   = true;
    if (mem != MEM_UI_IDLE) {
        snprintf(text, len, "MEMORY bank %d   %s   TAB / Fn+TAB bank   F3 or ESC close", g_mem_bank,
                 mem == MEM_UI_SAVE ? "SAVE: 0-9 store the current frequency" : "0-9 load   S save");
    } else if (esp_timer_get_time() < g_notice_until) {
        snprintf(text, len, "%s", g_notice);
    } else if (g_mode_open) {
        snprintf(text, len, "MODE   UP/DOWN or </> choose   RETURN set   ESC or TAB close");
    } else if (g_follow.active) {
        uint32_t f = g_follow.target_hz, h = g_follow.home_hz;
        snprintf(text, len, "TETRA FOLLOW %u.%06u MHz (call %u)   any tune cancels   ESC back to %u.%06u MHz",
                 (unsigned)(f / 1000000), (unsigned)(f % 1000000), (unsigned)g_follow.call_id, (unsigned)(h / 1000000),
                 (unsigned)(h % 1000000));
    } else if (g_menu_open) {
        snprintf(text, len, "SETTINGS   ^/v select   </> or +/- change   F2 or ESC close");
    } else if (g_help_open) {
        snprintf(text, len, "KEYS   UP/DOWN scroll   F4 or ESC close   (any other key closes the list and does its job)");
    } else if (g_calls_open) {
        snprintf(text, len, "CALLS   ^/v scroll   Fn+F5 or ESC close   (any other key closes the list and does its job)");
    } else if (g_msgs_open) {
        snprintf(text, len, "MESSAGES   ^/v scroll   F5 or ESC close   (any other key closes the list and does its job)");
    } else if (g_sq_adjust && g_set.squelch_db > -120) {
        snprintf(text, len, "SQUELCH %d dBFS, %s   + / - change the level   SPACE off   S or ESC done (+ / - gain again)",
                 g_set.squelch_db, g_stat.squelch_open ? "open" : "closed");
    } else if (g_sq_adjust) {
        snprintf(text, len, "SQUELCH off   + / - or SPACE switch it on   S or ESC done (+ / - gain again)");
    } else {
        if (g_set.mode == MODE_M17) {
            snprintf(text, len, "%s", HELP_M17);
        } else if (mode_is_digi_port(g_set.mode)) {
            snprintf(text, len, "%s", HELP_OPENRTX);
        } else {
            snprintf(text, len, "%s", mode_is_digital(g_set.mode) ? HELP_DIGITAL : HELP_ANALOG);
        }
        *highlight = false;
    }
}

static void update_help(void) {
    char text[160];
    bool highlight;
    ui_help_text(text, sizeof(text), &highlight);
    label_text(&lbl_help, 0xff0a1018, highlight ? 0xffffe060 : 0xff7890a8, pax_font_saira_condensed, 16, 6, 0, text);
}

static void mem_slot_text(int bank, int slot, char* buf, size_t len) {
    uint32_t     hz;
    demod_mode_t mode;
    if (memo_get(bank, slot, &hz, &mode)) {
        snprintf(buf, len, "%d   %u.%06u  %s", slot, (unsigned)(hz / 1000000), (unsigned)(hz % 1000000),
                 mode_names[mode]);
    } else {
        snprintf(buf, len, "%d   -", slot);
    }
}

// The ten memories of the current bank, in place of the decoder lines.
static void panel_memories(void) {
    int bank = g_mem_bank;
    for (int row = 0; row < DEC_LINES; row++) {
        char left[40], right[40], key[96];
        mem_slot_text(bank, row, left, sizeof(left));
        mem_slot_text(bank, row + 5, right, sizeof(right));
        snprintf(key, sizeof(key), "M%d|%s|%s", bank, left, right);
        label_t* l = &lbl_line[2 + row];
        if (!label_changed(l, key)) continue;
        pax_background(&l->buf, PAX_PANEL);
        pax_draw_text(&l->buf, 0xffffe9a0, pax_font_saira_condensed, 18, 6, 0, left);
        pax_draw_text(&l->buf, 0xffffe9a0, pax_font_saira_condensed, 18, 300, 0, right);
        label_done(l);
    }
}

// The settings, in place of the decoder lines: columns of DEC_LINES, the selected one marked.
#define MENU_COLS    3
#define MENU_COL_W   (PANEL_W / MENU_COLS)
#define MENU_VALUE_X 92

static void panel_menu(void) {
    int sel = g_menu_sel;
    for (int row = 0; row < DEC_LINES; row++) {
        const char* label[MENU_COLS];
        char        value[MENU_COLS][32];
        char        key[160];
        int         o = snprintf(key, sizeof(key), "S");
        for (int c = 0; c < MENU_COLS; c++) {
            int item    = row + c * DEC_LINES;
            label[c]    = "";
            value[c][0] = 0;
            if (item < MENU_COUNT) menu_item_text(item, &label[c], value[c], sizeof(value[c]));
            if (o < (int)sizeof(key)) {
                o += snprintf(key + o, sizeof(key) - (size_t)o, "%d|%s|%s|", (int)(sel == item), label[c], value[c]);
            }
        }
        label_t* l = &lbl_line[2 + row];
        if (!label_changed(l, key)) continue;
        pax_background(&l->buf, PAX_PANEL);
        for (int c = 0; c < MENU_COLS; c++) {
            int item = row + c * DEC_LINES;
            if (item >= MENU_COUNT) continue;
            float x  = (float)(c * MENU_COL_W);
            bool  on = sel == item;
            if (on) pax_draw_rect(&l->buf, 0xff1d4a78, x + 2, 0, MENU_COL_W - 4, LINE_H);
            pax_draw_text(&l->buf, on ? 0xffffffff : 0xff8fa4b8, pax_font_saira_condensed, 18, x + 6, 0, label[c]);
            pax_draw_text(&l->buf, on ? 0xffffe060 : 0xffe8eef4, pax_font_saira_condensed, 18, x + MENU_VALUE_X, 0,
                          value[c]);
        }
        label_done(l);
    }
}

// The lines of the status panel, prepared four times a second and rendered one per frame. A pax text
// render costs tens of milliseconds (269 ms for the whole panel was measured), so drawing all of them
// in the frame that happens to change them is a visible stall: the lines are queued instead and the
// frame that finds one changed is the only one that pays.
static char     panel_txt[PANEL_N][DEC_LINE_LEN + 64];
static uint32_t panel_fg[PANEL_N];

static void panel_prepare(void) {
    radio_status_t st = g_stat.status;
    if (st == RADIO_STREAMING) {
        snprintf(panel_txt[0], sizeof(panel_txt[0]), "%.40s   %u.%03u MS/s   lost %u   DSP %u%%   %d fps",
                 g_stat.status_text, (unsigned)(g_stat.effective_sps / 1000000),
                 (unsigned)(g_stat.effective_sps % 1000000 / 1000), (unsigned)g_stat.drops,
                 (unsigned)(g_stat.cpu_permille / 10), (int)(g_ui_fps + 0.5f));
    } else {
        snprintf(panel_txt[0], sizeof(panel_txt[0]), "%.150s", g_stat.status_text);
    }
    panel_fg[0] = st == RADIO_STREAMING ? 0xff8fa4b8 : 0xffffa040;

    char sql[24];
    if (g_set.squelch_db <= -120) {
        snprintf(sql, sizeof(sql), "off");
    } else {
        snprintf(sql, sizeof(sql), "%d dB %s", g_set.squelch_db, g_stat.squelch_open ? "open" : "closed");
    }
    // More than 0.5 % of the raw samples on the rails: the tuner gain is too high for this band.
    bool clipping = g_stat.clip_permille >= 5;
    snprintf(panel_txt[1], sizeof(panel_txt[1]), "Signal %.1f dBFS   ADC %u..%u%s   SQL %s   PPM %d", (double)g_stat.chan_db,
             g_stat.adc_min, g_stat.adc_max, clipping ? " CLIP - lower the gain" : "", sql, g_set.ppm);
    panel_fg[1] = clipping ? 0xffff7060 : 0xffe8eef4;

    static char dec[DEC_LINES][DEC_LINE_LEN];
    memset(dec, 0, sizeof(dec));
    dec_get_lines(g_set.mode, dec);
    for (int i = 0; i < DEC_LINES; i++) {
        dec[i][DEC_LINE_LEN - 1] = 0;
        snprintf(panel_txt[2 + i], sizeof(panel_txt[2 + i]), "%.*s", DEC_LINE_LEN - 1, dec[i]);
        panel_fg[2 + i] = i == 0 ? 0xff7dff8a : 0xffc8e8d0;
    }
}

static void update_panel(void) {
    static int64_t last      = 0;
    static int     last_view = -1;
    static int     next      = 0;
    int64_t        now       = esp_timer_get_time();
    // The lower lines show the memories or the settings while those are open. The status lines are
    // redrawn four times a second, and at once when what is shown below them changes.
    bool menu = g_menu_open && g_mem_ui == MEM_UI_IDLE;
    int  mem  = g_mem_ui != MEM_UI_IDLE ? 1 + g_mem_bank : 0;
    int  view = menu ? 100 : mem;
    bool tick = now - last >= 250000 || view != last_view;
    last_view = view;
    if (menu) panel_menu();  // every frame, the keys repeat faster than the tick; unchanged lines cost nothing
    if (tick) last = now;
    if (menu) return;
    if (mem) {
        if (tick) panel_memories();
        return;
    }
    if (tick) panel_prepare();
    // One line per frame, round robin: label_text() leaves a line alone when its text has not changed,
    // so this costs nothing until something really has to be redrawn.
    int i = next;
    next  = (next + 1) % PANEL_N;
    label_text(&lbl_line[i], PAX_PANEL, panel_fg[i], pax_font_saira_regular, 18, 6, 0, panel_txt[i]);
}

// ---- mode picker (TAB) ----------------------------------------------------------------------------

#define MODE_W   320
#define MODE_X   ((LW - MODE_W) / 2)
#define MODE_Y   80
#define MODE_ROW 24
#define MODE_TOP 38
#define MODE_H   (MODE_TOP + MODE_COUNT * MODE_ROW + 26)

// The list covers the spectrum, which is redrawn every frame, so the caller pastes it every frame;
// it is only rendered again when the selection changes.
static bool modes_page(void) {
    static bool ready = false, failed = false;
    if (!ready) {
        if (failed || !label_init(&lbl_modes, MODE_X, MODE_Y, MODE_W, MODE_H)) {
            if (!failed) app_notice("No memory for the mode picker");
            failed      = true;
            g_mode_open = false;
            return false;
        }
        ready = true;
    }
    char key[24];
    snprintf(key, sizeof(key), "%d|%d", (int)g_mode_sel, (int)g_set.mode);
    if (!label_changed(&lbl_modes, key)) return true;

    pax_buf_t* b = &lbl_modes.buf;
    pax_simple_rect(b, 0xff3a6a9a, 0, 0, MODE_W, MODE_H);
    pax_simple_rect(b, 0xff0a121c, 2, 2, MODE_W - 4, MODE_H - 4);
    pax_draw_text(b, 0xff60ff90, pax_font_saira_condensed, 20, 12, 7, "MODE");
    pax_draw_text(b, 0xff8fa4b8, pax_font_sky_mono, 12, MODE_W - 136, 11, "UP/DOWN choose");
    pax_simple_rect(b, 0xff2a3a4c, 8, 34, MODE_W - 16, 1);
    for (int i = 0; i < MODE_COUNT; i++) {
        float y  = (float)(MODE_TOP + i * MODE_ROW);
        bool  on = i == g_mode_sel;
        if (on) pax_simple_rect(b, 0xff1d4a78, 8, y - 2, MODE_W - 16, MODE_ROW - 2);
        char num[8];
        snprintf(num, sizeof(num), "%d", i + 1);
        pax_draw_text(b, on ? 0xffffe060 : 0xff6a8098, pax_font_sky_mono, 14, 14, y + 3, num);
        pax_draw_text(b, on ? 0xffffffff : 0xffc8d8e8, pax_font_saira_condensed, 20, 40, y, mode_names[i]);
        if (i == g_set.mode) pax_draw_text(b, 0xff60ff90, pax_font_sky_mono, 12, MODE_W - 44, y + 5, "now");
    }
    pax_simple_rect(b, 0xff2a3a4c, 8, MODE_H - 27, MODE_W - 16, 1);
    pax_draw_text(b, 0xff8fa4b8, pax_font_sky_mono, 12, 12, MODE_H - 21, "RETURN set   ESC or TAB close");
    label_done(&lbl_modes);
    return true;
}

// ---- key list (F4) -------------------------------------------------------------------------------

typedef struct {
    const char* key;
    const char* text;
} key_row_t;

static const key_row_t KEYS_LEFT[] = {
    {"LEFT / RIGHT", "tune one step, hold to keep going"},
    {"UP / DOWN", "tuning step larger / smaller"},
    {"0-9 .", "type a frequency in MHz, RETURN tunes"},
    {"TAB", "mode picker: UP/DOWN, RETURN sets"},
    {"N A L U W D T P", "direct shortcuts to the modes"},
    {"+ / -", "RF gain"},
    {"G", "automatic gain on / off"},
    {"Z", "spectrum span wide / narrow"},
    {"V", "tuning moves: the span / the VFO"},
    {"SPACE", "squelch on / off"},
    {"", "in DMR / TETRA: timeslot AUTO, 1, 2, ..."},
    {"S", "squelch level with + / -,  S again: gain"},
    {"volume keys", "audio volume (starts muted)"},
    {"LED A / B", "signal / audio, digital, recording"},
};

static const key_row_t KEYS_RIGHT[] = {
    {"F1", "back to the launcher"},
    {"F2  triangle", "settings: UP / DOWN select,"},
    {"", "LEFT / RIGHT change, F2 closes"},
    {"F3  square", "memories of the current bank (also M):"},
    {"", "0-9 load,  S then 0-9 save,"},
    {"", "TAB / Fn+TAB next / previous bank"},
    {"F4  circle", "this list"},
    {"F5  trilobe", "received messages, UP / DOWN scroll"},
    {"Fn+F5", "call history (DMR / TETRA), UP / DOWN scroll"},
    {"F6  rhombus", "record what is heard to the SD card,"},
    {"", "F6 again stops; format: see settings"},
    {"Fn+F6", "screenshot to the SD card"},
    {"", "all in the folder " REC_DIRNAME},
    {"ESC", "closes settings, memories and lists"},
};

#define KEYS_Y0      SPEC_Y0
#define KEYS_H       (PANEL_Y - SPEC_Y0)
#define KEYS_HEADER 30
#define KEYS_FOOTER 20
#define KEYS_ROWS   ((KEYS_H - KEYS_HEADER - KEYS_FOOTER) / LINE_H)

#define KEYS_LEFT_N  ((int)(sizeof(KEYS_LEFT) / sizeof(KEYS_LEFT[0])))
#define KEYS_RIGHT_N ((int)(sizeof(KEYS_RIGHT) / sizeof(KEYS_RIGHT[0])))

static int keys_row_count(void) {
    return KEYS_LEFT_N > KEYS_RIGHT_N ? KEYS_LEFT_N : KEYS_RIGHT_N;
}

int ui_help_max_scroll(void) {
    int max = keys_row_count() - KEYS_ROWS;
    return max > 0 ? max : 0;
}

static void keys_column(pax_buf_t* b, float x, float text_x, const key_row_t* rows, int n, int scroll) {
    for (int i = 0; i < KEYS_ROWS && i + scroll < n; i++) {
        const key_row_t* row = &rows[i + scroll];
        float            y   = (float)KEYS_HEADER + (float)(i * LINE_H);
        pax_draw_text(b, 0xffffe060, pax_font_saira_condensed, 18, x, y, row->key);
        pax_draw_text(b, 0xffe8eef4, pax_font_saira_condensed, 18, text_x, y, row->text);
    }
}

// True when the list can be shown. Redrawn only when the visible rows change.
static bool keys_page(void) {
    static bool ready = false, failed = false;
    if (!ready) {
        if (failed || !label_init(&lbl_keys, 0, KEYS_Y0, LW, KEYS_H)) {
            if (!failed) app_notice("No memory for the key list");
            failed      = true;
            g_help_open = false;
            return false;
        }
        ready = true;
    }
    int max    = ui_help_max_scroll();
    int scroll = g_help_scroll;
    if (scroll < 0) scroll = 0;
    if (scroll > max) scroll = max;
    char key[24];
    snprintf(key, sizeof(key), "%d", scroll);
    if (!label_changed(&lbl_keys, key)) return true;

    pax_buf_t* b = &lbl_keys.buf;
    pax_background(b, 0xff0a1018);
    pax_draw_text(b, 0xff60ff90, pax_font_saira_condensed, 18, 10, 4, "KEYS");
    pax_draw_text(b, 0xff8fa4b8, pax_font_saira_condensed, 18, 124, 4, "Tanmatsu SDR " APP_VERSION);
    pax_draw_text(b, 0xff8fa4b8, pax_font_sky_mono, 12, LW - 112, 11, "UP/DOWN scroll");
    pax_draw_rect(b, 0xff2a3a4c, 6, 26, LW - 12, 1);
    keys_column(b, 10, 124, KEYS_LEFT, KEYS_LEFT_N, scroll);
    keys_column(b, 402, 498, KEYS_RIGHT, KEYS_RIGHT_N, scroll);
    pax_draw_rect(b, 0xff2a3a4c, 6, KEYS_H - 23, LW - 12, 1);
    char footer[80];
    int  last = scroll + KEYS_ROWS;
    if (last > keys_row_count()) last = keys_row_count();
    snprintf(footer, sizeof(footer), "UP/DOWN scroll   rows %d-%d of %d", scroll + 1, last, keys_row_count());
    pax_draw_text(b, 0xff8fa4b8, pax_font_sky_mono, 12, 12, KEYS_H - 17, footer);
    label_done(&lbl_keys);
    return true;
}

// ---- received messages (F5) ----------------------------------------------------------------------

#define MSG_ROWS      13   // lines of LINE_H under the heading
#define MSG_MAX_LINES 4    // ... of which one message takes at most this many
#define MSG_TEXT_X    320
#define MSG_RIGHT     (LW - 10)
// The text of a message is drawn in the one font here that has the accented letters of the
// western European languages (Latin-1); the condensed one of the rest of the screen is ASCII only.
#define MSG_FONT      pax_font_saira_regular

// Whether MSG_FONT can draw the character (it leaves out what it does not have, without a trace).
static bool msg_font_has(uint32_t cp) {
    static const uint16_t more[] = {0x131, 0x152, 0x153, 0x2013, 0x2014, 0x2018, 0x2019, 0x201a,
                                    0x201c, 0x201d, 0x201e, 0x2022, 0x2026, 0x20ac, 0x2122};
    if ((cp >= 0x20 && cp <= 0x7e) || (cp >= 0xa0 && cp <= 0xff)) return true;
    for (size_t i = 0; i < sizeof(more) / sizeof(more[0]); i++) {
        if (more[i] == cp) return true;
    }
    return false;
}

// The next line of `text` that fits into `width` pixels, into `out`: broken after a space where
// there is one, anywhere otherwise, never inside a UTF-8 character. Control characters become
// spaces, characters the font does not have question marks. Returns the number of bytes of `text`
// used up.
static size_t wrap_line(const char* text, float width, char* out, size_t out_len) {
    size_t used = 0, len = 0, brk_used = 0, brk_len = 0;
    while (text[used]) {
        size_t        n  = 1;
        unsigned char c0 = (unsigned char)text[used];
        while ((text[used + n] & 0xc0) == 0x80) n++;
        if (len + n >= out_len) break;
        uint32_t cp = c0 < 0x80 ? c0 : (c0 >= 0xf0 ? c0 & 0x07u : (c0 >= 0xe0 ? c0 & 0x0fu : c0 & 0x1fu));
        for (size_t k = 1; k < n; k++) cp = (cp << 6) | ((unsigned char)text[used + k] & 0x3fu);
        size_t add = n;  // bytes that go into the line for it
        if (c0 < 0x20 || c0 == 0x7f) {
            out[len] = ' ';
        } else if (!msg_font_has(cp) || (c0 >= 0x80 && c0 < 0xc0)) {
            out[len] = '?';
            add      = 1;
        } else {
            memcpy(out + len, text + used, n);
        }
        out[len + add] = 0;
        if (len > 0 && pax_text_size(MSG_FONT, 18, out).x > width) {
            if (brk_used) {
                used = brk_used;
                len  = brk_len;
            }
            out[len] = 0;
            return used;
        }
        used += n;
        len  += add;
        if (out[len - 1] == ' ') {
            brk_used = used;
            brk_len  = len - 1;  // the space is not drawn at the end of a line
        }
    }
    out[len] = 0;
    return used;
}

// True when the list can be shown. Redrawn only when what it shows has changed.
static bool msgs_page(void) {
    static bool  ready = false, failed = false;
    static msg_t m;
    if (!ready) {
        if (failed || !label_init(&lbl_msgs, 0, KEYS_Y0, LW, KEYS_H)) {
            if (!failed) app_notice("No memory for the message list");
            failed      = true;
            g_msgs_open = false;
            return false;
        }
        ready = true;
    }
    int  count  = msglog_count();
    int  scroll = g_msgs_scroll;
    char key[160];
    snprintf(key, sizeof(key), "%u|%d|%d|%d|%u|%u|%s", (unsigned)g_msglog.seen, count, scroll, (int)g_set.sds_log,
             (unsigned)g_msglog.written, (unsigned)g_msglog.errors, g_msglog.file);
    if (!label_changed(&lbl_msgs, key)) return true;

    pax_buf_t* b = &lbl_msgs.buf;
    char       line[200];
    pax_background(b, 0xff0a1018);
    pax_draw_text(b, 0xff60ff90, pax_font_saira_condensed, 18, 10, 4, "MESSAGES");
    int o = snprintf(line, sizeof(line), "%u received", (unsigned)g_msglog.seen);
    if (count > 1) o += snprintf(line + o, sizeof(line) - (size_t)o, ", newest first, from no. %d of the last %d", scroll + 1, count);
    if (!g_set.sds_log) {
        snprintf(line + o, sizeof(line) - (size_t)o, "      SD log off (F2 settings)");
    } else if (g_msglog.errors) {
        snprintf(line + o, sizeof(line) - (size_t)o, "      SD log on: %u written, %u NOT written", (unsigned)g_msglog.written,
                 (unsigned)g_msglog.errors);
    } else {
        snprintf(line + o, sizeof(line) - (size_t)o, "      SD log on: %u written  %s", (unsigned)g_msglog.written, g_msglog.file);
    }
    pax_draw_text(b, 0xff8fa4b8, pax_font_saira_condensed, 18, 124, 4, line);
    pax_draw_rect(b, 0xff2a3a4c, 6, 26, LW - 12, 1);

    if (count == 0) {
        pax_draw_text(b, 0xffe8eef4, pax_font_saira_condensed, 18, 10, 30, "No messages received yet.");
        pax_draw_text(b, 0xff8fa4b8, pax_font_saira_condensed, 18, 10, 30 + 2 * LINE_H,
                      "TETRA short data (SDS) and DMR text messages are listed here as they are decoded:");
        pax_draw_text(b, 0xff8fa4b8, pax_font_saira_condensed, 18, 10, 30 + 3 * LINE_H,
                      "time, frequency, sender > receiver and the text, or the data in hex if it is not a text.");
        pax_draw_text(b, 0xff8fa4b8, pax_font_saira_condensed, 18, 10, 30 + 5 * LINE_H,
                      "With \"SDS log\" on in the settings (F2) they are also written to the SD card, in");
        pax_draw_text(b, 0xff8fa4b8, pax_font_saira_condensed, 18, 10, 30 + 6 * LINE_H,
                      REC_DIRNAME "/<network MCC-MNC>/<date>-sds.txt");
        label_done(&lbl_msgs);
        return true;
    }
    int row = 0;
    for (int i = scroll; row < MSG_ROWS && msglog_get(i, &m); i++) {
        float     y = 30.0f + (float)(row * LINE_H);
        time_t    t = (time_t)m.time;
        struct tm tm;
        localtime_r(&t, &tm);
        snprintf(line, sizeof(line), "%02d:%02d:%02d", tm.tm_hour, tm.tm_min, tm.tm_sec);
        pax_draw_text(b, 0xff8fa4b8, pax_font_saira_condensed, 18, 10, y, line);
        snprintf(line, sizeof(line), "%u.%03u", (unsigned)(m.freq_hz / 1000000), (unsigned)(m.freq_hz % 1000000 / 1000));
        pax_draw_text(b, 0xff8fa4b8, pax_font_saira_condensed, 18, 72, y, line);
        snprintf(line, sizeof(line), "%s > %s", m.from, m.to);
        pax_draw_text(b, 0xffffe060, pax_font_saira_condensed, 18, 132, y, line);
        float x = 132.0f + pax_text_size(pax_font_saira_condensed, 18, line).x + 12.0f;
        if (x < MSG_TEXT_X) x = MSG_TEXT_X;

        // A status is just its number; data that is not a text is shown dimmer than a text.
        static char body[MSG_TEXT_MAX + 16];
        bool        is_text = strcmp(m.kind, "text") == 0;
        if (strcmp(m.kind, "status") == 0) snprintf(body, sizeof(body), "status %s", m.text);
        else snprintf(body, sizeof(body), "%s", m.text);
        const char* p = body;
        for (int n = 0; n < MSG_MAX_LINES && row < MSG_ROWS && (*p || n == 0); n++, row++) {
            size_t used = wrap_line(p, (float)MSG_RIGHT - x, line, sizeof(line) - 4);
            p += used;
            while (*p == ' ') p++;
            if (*p && (n == MSG_MAX_LINES - 1 || row == MSG_ROWS - 1)) {
                // Does not fit: the last characters make room for the dots.
                size_t len = strlen(line);
                for (int cut = 0; cut < 3 && len > 0; cut++) {
                    do len--;
                    while (len > 0 && (line[len] & 0xc0) == 0x80);
                }
                snprintf(line + len, sizeof(line) - len, " ...");
            }
            pax_draw_text(b, is_text ? 0xffe8eef4 : 0xff9fd0e8, MSG_FONT, 18, x, 30.0f + (float)(row * LINE_H), line);
            x = MSG_TEXT_X;
            if (used == 0) {
                row++;
                break;
            }
        }
    }
    label_done(&lbl_msgs);
    return true;
}

// ---- call history (Fn+F5) ------------------------------------------------------------------------

// True when the list can be shown. Redrawn only when what it shows has changed.
static bool calls_page(void) {
    static bool ready = false, failed = false;
    if (!ready) {
        if (failed || !label_init(&lbl_calls, 0, KEYS_Y0, LW, KEYS_H)) {
            if (!failed) app_notice("No memory for the call history");
            failed       = true;
            g_calls_open = false;
            return false;
        }
        ready = true;
    }
    int           count  = calllog_count();
    int           scroll = g_calls_scroll;
    calllog_entry_t newest = {0};
    (void)calllog_get(0, &newest);
    char key[160];
    snprintf(key, sizeof(key), "%d|%d|%u|%u|%lld|%u|%s", count, scroll, (unsigned)newest.call_id,
             (unsigned)newest.dst, (long long)newest.end_us, (unsigned)newest.freq_hz, newest.name);
    if (!label_changed(&lbl_calls, key)) return true;

    pax_buf_t* b = &lbl_calls.buf;
    char       line[200];
    pax_background(b, 0xff0a1018);
    pax_draw_text(b, 0xff60ff90, pax_font_saira_condensed, 18, 10, 4, "CALLS");
    if (count > 1) {
        snprintf(line, sizeof(line), "%d recorded, newest first, from no. %d", count, scroll + 1);
    } else {
        snprintf(line, sizeof(line), "%d recorded", count);
    }
    pax_draw_text(b, 0xff8fa4b8, pax_font_saira_condensed, 18, 90, 4, line);
    pax_draw_rect(b, 0xff2a3a4c, 6, 26, LW - 12, 1);

    if (count == 0) {
        pax_draw_text(b, 0xffe8eef4, pax_font_saira_condensed, 18, 10, 30, "No calls decoded yet.");
        pax_draw_text(b, 0xff8fa4b8, pax_font_saira_condensed, 18, 10, 30 + 2 * LINE_H,
                      "DMR and TETRA call set-ups are recorded here as they are decoded:");
        pax_draw_text(b, 0xff8fa4b8, pax_font_saira_condensed, 18, 10, 30 + 3 * LINE_H,
                      "time, system, caller > callee, call id and duration.");
        label_done(&lbl_calls);
        return true;
    }

    for (int i = scroll, row = 0; row < MSG_ROWS && calllog_get(i, &newest); i++, row++) {
        calllog_format(&newest, line, sizeof(line));
        uint32_t colour = newest.sys == CALLLOG_TETRA ? 0xffffc040 : 0xff60ff90;
        if (newest.emergency) colour = 0xffff6060;
        pax_draw_text(b, colour, pax_font_saira_condensed, 18, 10, 30.0f + (float)(row * LINE_H), line);
    }
    label_done(&lbl_calls);
    return true;
}

// ---- widget --------------------------------------------------------------------------------------

static void draw_widget(uint8_t* base) {
    static float scope_a[SCOPE_LEN], scope_b[SCOPE_LEN];
    static bool  is_iq   = false;
    static float peak    = 0.1f;
    static uint32_t last = 0;
    // Each framebuffer remembers which trace it already shows: the scope is fed once per DSP block
    // while the UI runs faster than that, so a frame that comes with no new trace has nothing to do
    // here. raw_invalidate() resets this whenever something else repaints the frame.
    const int fbi = (base == fbp[1]) ? 1 : 0;
    if (g_scope.seq == wid_seq[fbi]) return;
    wid_seq[fbi] = g_scope.seq;
    if (g_scope.seq != last) {
        last = g_scope.seq;
        memcpy(scope_a, g_scope.a, sizeof(scope_a));
        memcpy(scope_b, g_scope.b, sizeof(scope_b));
        is_iq   = g_scope.is_iq;
        float m = 1e-6f;
        for (int i = 0; i < SCOPE_LEN; i++) {
            float v = fabsf(scope_a[i]);
            if (is_iq && fabsf(scope_b[i]) > v) v = fabsf(scope_b[i]);
            if (v > m) m = v;
        }
        peak = m > peak ? m : peak + 0.05f * (m - peak);
    }
    int   cy = WID_Y + WID_H / 2;
    float k  = (float)(WID_H / 2 - 6) / (peak + 1e-9f);
    if (is_iq) {
        // Constellation: the points come with an RMS radius of 1, so the scale is fixed and the
        // four places where a clean pi/4-DQPSK signal lands are marked.
        k = (float)(WID_H / 2 - 6) / 1.5f;
        fill_rect(base, WID_X, WID_Y, WID_W, WID_H, COL_WID_BG);
        int cx = WID_X + WID_W / 2;
        for (int i = 0; i < WID_H; i += 2) plot(base, cx, WID_Y + i, COL_WID_AXIS);
        for (int i = 0; i < WID_W; i += 2) plot(base, WID_X + i, cy, COL_WID_AXIS);
        int d = (int)(0.70710678f * k + 0.5f);
        for (int q = 0; q < 4; q++) {
            int mx = cx + ((q & 1) ? -d : d), my = cy + ((q & 2) ? -d : d);
            for (int i = 4; i <= 7; i++) {
                plot(base, mx - i, my, COL_WID_MARK);
                plot(base, mx + i, my, COL_WID_MARK);
                plot(base, mx, my - i, COL_WID_MARK);
                plot(base, mx, my + i, COL_WID_MARK);
            }
        }
        for (int i = 0; i < SCOPE_LEN; i++) {
            if (scope_a[i] == 0.0f && scope_b[i] == 0.0f) continue;  // unused entry
            int x = cx + (int)(scope_a[i] * k);
            int y = cy - (int)(scope_b[i] * k);
            if (x <= WID_X || x >= WID_X + WID_W - 1 || y <= WID_Y || y >= WID_Y + WID_H - 1) continue;
            plot(base, x, y, COL_TRACE);
            plot(base, x + 1, y, COL_TRACE);
            plot(base, x, y + 1, COL_TRACE);
            plot(base, x + 1, y + 1, COL_TRACE);
        }
        return;
    }
    int prev = cy;
    for (int x = 0; x < WID_W; x++) {
        int y = cy - (int)(scope_a[x] * k);
        if (y < WID_Y) y = WID_Y;
        if (y > WID_Y + WID_H - 1) y = WID_Y + WID_H - 1;
        if (x == 0) prev = y;
        int lo = y < prev ? y : prev;
        int hi = y > prev ? y : prev;
        prev   = y;
        uint8_t* p = col_ptr(base, WID_X + x, WID_Y + WID_H - 1);
        for (int ly = WID_Y + WID_H - 1; ly >= WID_Y; ly--, p += 3) {
            put(p, (ly >= lo && ly <= hi) ? COL_TRACE : (ly == cy ? COL_WID_AXIS : COL_WID_BG));
        }
    }
}

// ---- frame ---------------------------------------------------------------------------------------

#define UI_MAX(i, since)                                                   \
    do {                                                                   \
        uint32_t _d = (uint32_t)(esp_timer_get_time() - (since));           \
        if (_d > g_stat.ui_max_us[i]) g_stat.ui_max_us[i] = _d;             \
        (since) = esp_timer_get_time();                                     \
    } while (0)

void ui_perf_reset(void) {
    for (int i = 0; i < 6; i++) g_stat.ui_max_us[i] = 0;
}

void ui_frame(void) {
    static int64_t last_frame    = 0;
    static float   acc           = 0.0f;
    static int     count         = 0;
    static bool    mode_was_open = false;

    g_loop_stage = 40;
    int64_t t_frame = esp_timer_get_time();
    // The mode picker lies over the labels as well as over the spectrum and the waterfall. When it
    // closes, those redraw themselves, but the cached labels have to be pasted again or the part of
    // the picker that covered them stays on screen.
    if (mode_was_open && !g_mode_open) {
        labels_invalidate();
        raw_invalidate();
    }
    mode_was_open = g_mode_open;

    g_loop_stage = 41;
    int64_t t_text = esp_timer_get_time();
    int64_t t_stage = t_text;
    spectrum_update();
    UI_MAX(0, t_stage);
    g_loop_stage = 42;
    view_update();
    band_update();
    UI_MAX(1, t_stage);
    g_loop_stage = 43;
    update_scale();
    UI_MAX(2, t_stage);
    g_loop_stage = 44;
    update_top();
    UI_MAX(3, t_stage);
    g_loop_stage = 45;
    update_panel();
    UI_MAX(4, t_stage);
    g_loop_stage = 46;
    update_help();
    UI_MAX(5, t_stage);
    g_loop_stage = 47;
    g_stat.ui_text_us = (uint32_t)(esp_timer_get_time() - t_text);
    int64_t t_draw = esp_timer_get_time();

    // The key list or the message list takes the place of the spectrum, the scale and the
    // waterfall, which go on being computed underneath.
    static label_t* page_shown = NULL;
    label_t*        page       = g_help_open && keys_page() ? &lbl_keys
                                : g_calls_open && calls_page() ? &lbl_calls
                                : g_msgs_open && msgs_page() ? &lbl_msgs : NULL;
    if (page != page_shown) {
        page_shown      = page;
        if (page) page->dirty = 3;
        lbl_scale.dirty = 3;
        raw_invalidate();  // the spectrum and the waterfall under the list have to be drawn again
    }

    g_loop_stage = 470;
    uint8_t* base = fbp[fb_cur];
    if (page) {
        g_loop_stage = 471;
        label_paste(page, fb_cur);
    } else {
        g_loop_stage = 472;
        int64_t t_spec = esp_timer_get_time();
        draw_spectrum(base, fb_cur);
        g_stat.ui_spec_us = (uint32_t)(esp_timer_get_time() - t_spec);
        g_loop_stage = 473;
        int64_t t_wf = esp_timer_get_time();
        draw_waterfall(base, fb_cur);
        g_stat.ui_wf_us = (uint32_t)(esp_timer_get_time() - t_wf);
        g_loop_stage = 474;
        label_paste(&lbl_scale, fb_cur);
    }
    g_loop_stage = 475;
    draw_widget(base);
    g_loop_stage = 476;
    label_paste(&lbl_top, fb_cur);
    g_loop_stage = 477;
    label_paste(&lbl_help, fb_cur);
    for (int i = 0; i < PANEL_N; i++) {
        g_loop_stage = 478;
        label_paste(&lbl_line[i], fb_cur);
    }
    g_loop_stage = 479;
    if (g_mode_open && modes_page()) {
        lbl_modes.dirty = 3;  // it lies over the spectrum, which is redrawn every frame
        label_paste(&lbl_modes, fb_cur);
    }

    if (g_shot_req && g_shot_buf) {
        memcpy(g_shot_buf, base, g_shot_size);
        g_shot_req   = false;
        g_shot_ready = true;
    }

    g_loop_stage = 48;
    g_stat.ui_draw_us = (uint32_t)(esp_timer_get_time() - t_draw);
    int64_t blit_t0 = esp_timer_get_time();
    esp_err_t res = bsp_display_blit(0, 0, disp_h_res, disp_v_res, base);
    g_stat.blit_us = (uint32_t)(esp_timer_get_time() - blit_t0);
    g_loop_stage = 49;
    if (res != ESP_OK) ESP_LOGE(TAG, "blit failed: %s", esp_err_to_name(res));
    fb_cur ^= 1;

    int64_t now = esp_timer_get_time();
    int64_t dt  = now - last_frame;
    g_stat.ui_total_us = (uint32_t)(now - t_frame);
    last_frame  = now;
    if (dt > 0 && dt < 1000000) {
        acc += 1000000.0f / (float)dt;
        if (++count >= 10) {
            g_ui_fps = acc / (float)count;
            acc      = 0.0f;
            count    = 0;
        }
    }
}

bool ui_init(void) {
    bsp_display_color_format_t color_format = 0;
    bsp_display_endianness_t   endian       = 0;
    esp_err_t res = bsp_display_get_parameters(&disp_h_res, &disp_v_res, &color_format, &endian);
    if (res != ESP_OK) {
        ESP_LOGE(TAG, "display parameters: %s", esp_err_to_name(res));
        return false;
    }
    if (disp_h_res != RAW_W || disp_v_res != LW || color_format != BSP_DISPLAY_COLOR_FORMAT_24_888RGB ||
        bsp_display_get_default_rotation() != BSP_DISPLAY_ROTATION_270) {
        ESP_LOGE(TAG, "unsupported display %ux%u format %d", (unsigned)disp_h_res, (unsigned)disp_v_res,
                 (int)color_format);
        return false;
    }
    endian_big = endian == BSP_DISPLAY_ENDIAN_BIG;

    esp_lcd_panel_handle_t panel       = NULL;
    void*                  panel_fb[2] = {NULL, NULL};
    if (bsp_display_get_panel(&panel) != ESP_OK ||
        esp_lcd_dpi_panel_get_frame_buffer(panel, 2, &panel_fb[0], &panel_fb[1]) != ESP_OK) {
        panel_fb[0] = panel_fb[1] = NULL;
        ESP_LOGW(TAG, "panel framebuffers unavailable, falling back to copy blit");
    }
    for (int i = 0; i < 2; i++) {
        pax_buf_init(&fb[i], panel_fb[i], disp_h_res, disp_v_res, PAX_BUF_24_888RGB);
        pax_buf_reversed(&fb[i], endian_big);
        pax_buf_set_orientation(&fb[i], PAX_O_ROT_CW);
        fbp[i] = (uint8_t*)pax_buf_get_pixels(&fb[i]);
        if (!fbp[i]) return false;
        memset(fbp[i], 0, disp_h_res * disp_v_res * 3);
    }

    bool ok  = label_init(&lbl_top, 0, 0, LW, TOP_H);
    ok      &= label_init(&lbl_scale, 0, SCALE_Y, LW, SCALE_H);
    ok      &= label_init(&lbl_help, 0, HELP_Y, LW, HELP_H);
    for (int i = 0; i < PANEL_N; i++) ok &= label_init(&lbl_line[i], 0, PANEL_Y + i * LINE_H, PANEL_W, LINE_H);
    wf = heap_caps_calloc((size_t)LW * WF_H, 1, MALLOC_CAP_SPIRAM);
    if (!ok || !wf) {
        ESP_LOGE(TAG, "out of memory for UI buffers");
        return false;
    }

    build_palette();
    dsp_fft_init();
    for (int x = 0; x < LW; x++) spec_y[x] = SPEC_Y1;
    raw_invalidate();  // nothing has been drawn on the framebuffers yet
    view_freq        = g_set.freq_hz;
    view_center_hz   = g_set.freq_hz;
    vfo_col          = LW / 2;

    g_snap.req = true;
    return true;
}
