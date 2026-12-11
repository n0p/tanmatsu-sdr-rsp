// SPDX-License-Identifier: AGPL-3.0-only
// RTL-SDR ownership and the receive DSP chain.
//
//   CU8 IQ at 1.152 MS/s (or at 576 kS/s: the stream is halved in software, see dsp_set_rate)
//     -> stage 1: fs/4 downshift + integer FIR, /8 -> 144 kHz   (/4 -> 288 kHz for broadcast FM)
//        at 576 kS/s the same outputs come from /4 and /2, after the 2:1 decimator
//     -> stage 2: /3 -> 48 kHz (NFM, AM, SSB, DMR)  or  /2 -> 72 kHz (TETRA, 4 samples/symbol)
//     -> channel filter -> demodulator / protocol decoder -> audio
//
// Below 24 MHz the driver switches a dongle that can do it (RTL-SDR Blog V3 and compatibles) to
// direct sampling: the RTL2832 digitises its Q input itself and the tuner, with its gain, is out
// of the path. Nothing changes in the chain: the "LO" is then the RTL2832's own down-converter.
//
// In the SSB modes the hardware is only retuned when the wanted frequency moves more than a few
// kHz away from where it sits; in between, the SSB oscillator takes up the difference. Tuning in
// 10 Hz steps is then exact and free of the gaps and PLL steps of a hardware retune.
//
// With g_set.vfo_mode set the same idea applies to every mode: the hardware stays where the span
// is and an NCO after stage 1 moves the demodulator instead (SSB keeps its 48 kHz oscillator), up
// to what the stage-1 filter passes (see soft_span()).
//
// One task owns the dongle and runs the whole chain on core 1; the UI lives on core 0.

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include "app.h"
#include "bsp/power.h"
#include "decoder.h"
#include "digi_app.h"
#include "mode_ext.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "sdr_source.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char TAG[] = "radio";

// sdr_flush() is the source's "drop what is queued" entry point. Declared weak so this file builds
// and runs against a source that does not have it yet: without it the retune falls back to the old
// blocking drain.
extern esp_err_t sdr_flush(sdr_source_handle_t h) __attribute__((weak));

#define READ_BYTES    16384
#define RAW_CARRY_MAX (STAGE1_MAX_TAPS + 8)
#define S1_OUT_MAX    (READ_BYTES / 2 / 4 + 32)
#define CH_OUT_MAX    (S1_OUT_MAX / 2 + 32)
#define WFM_STEREO_MAX (S1_OUT_MAX / 6 + 16)

app_settings_t g_set = {
    .freq_hz    = 391187500,
    .mode       = MODE_TETRA,
    .gain_idx   = 16,  // ~30 dB on an R820T; the tuner AGC ("auto") overdrives the ADC next to strong carriers
    .ppm        = 0,
    .squelch_db = SQUELCH_OFF,
    .volume     = 0,
    .zoom       = false,
    .rate_idx   = 0,
    .tetra_follow = true,
};
app_status_t g_stat;
snapshot_t   g_snap;
scope_t      g_scope;

const uint32_t src_rate_table[SRC_RATE_COUNT] = {SRC_RATE_1152, SRC_RATE_576};
uint32_t       g_src_rate                     = SRC_RATE_1152;

const char* const mode_names[MODE_COUNT] = {"NFM", "AM", "LSB", "USB", "WFM", "DMR", "TETRA", "APRS",
                                            "NXDN", "P25", "D-STAR", "YSF", "M17"};

int mode_from_name(const char* name) {
    for (int i = 0; i < MODE_COUNT; i++) {
        if (strcasecmp(name, mode_names[i]) == 0) return i;
    }
    return -1;
}

// How far the SSB oscillator may tune away from the hardware frequency before that is moved.
#define SSB_SOFT_TUNE_HZ 5000

// How far the demodulator may be moved off the span centre without retuning the hardware. It is
// set by what stage 1 still passes: 144 kHz of IF output for the narrow modes (channel filters up
// to +-12.5 kHz) and 288 kHz for broadcast FM (+-100 kHz channel).
//
// WFM gets only 10 kHz: the FM channel is +-100 kHz, the wide stage 1 at 1.152 MS/s is flat only to
// 100 kHz (-0.14 dB) and its Nyquist is 144 kHz, so a 60 kHz shift would put the channel edge at
// 160 kHz — folded, and 12 dB down. A few kHz keeps the stereo/RDS subcarriers inside the flat part.
// The narrow modes are fine with 15 kHz: the widest channel edge (+-12.5) lands at 27.5 kHz, where
// the loss is 0.12 dB. At 576 kS/s stage 1 is far more selective and the margin would be larger.
static int32_t soft_span(demod_mode_t m) {
    if (m == MODE_WFM) return 10000;
    if (mode_is_ssb(m)) return SSB_SOFT_TUNE_HZ;
    return 15000;
}

static sdr_source_handle_t sdr;
static volatile bool        evt_disconnected;
static uint32_t             dev_caps;
static bool                 direct_mode;  // the tuner is bypassed at the current frequency
static bool                 rtl_agc_on;
static uint32_t             tuned_freq;   // what the chain demodulates ...
static int32_t              soft_off_hz;  // ... and how far that is from the hardware frequency

// DSP state
static stage1_t s1_narrow, s1_wide;
static dec2_t   predec;  // 1.152 -> 576 kS/s, only used by the 576 kS/s rate
static cfir_t   f_48k, f_72k, f_chan;
static rfir_t   f_wfm_audio;
static ssb_t    ssb;
static nco_t    vfo_nco;
static fmdisc_t disc;
static biquad_t aud_lp, aud_hp;
static float    deemph_state, am_carrier;
static bool     squelch_open;

static uint8_t raw_buf[RAW_CARRY_MAX * 2 + READ_BYTES];
static int     raw_carry;  // complex samples carried over as FIR history
// 576 kS/s stream: the decimator's output, which is what stage 1 and the spectrum see at that rate.
#define S576_MAX (READ_BYTES / 4 + STAGE1_MAX_TAPS + 32)
static int16_t s576_i16[2 * S576_MAX] DSP_ALIGNED16;
static uint8_t s576_cu8[2 * S576_MAX];
static int     s576_fill;
static cf32_t  s1_out[S1_OUT_MAX];
static cf32_t  ch_out[CH_OUT_MAX];
static cf32_t  chf_out[CH_OUT_MAX];
static float   fm_out[S1_OUT_MAX];
static float   aud_f[CH_OUT_MAX];
static int16_t aud_i[CH_OUT_MAX];
static int16_t wfm_stereo[WFM_STEREO_MAX * 2];
static int     snap_fill;
static uint8_t  adc_lo = 255, adc_hi = 0;
static uint32_t adc_clip, adc_seen;

static void set_status(radio_status_t st, const char* fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(g_stat.status_text, sizeof(g_stat.status_text), fmt, ap);
    va_end(ap);
    g_stat.status = st;
    ESP_LOGI(TAG, "%s", g_stat.status_text);
}

static void on_event(sdr_event_t event, const void* payload, void* ctx) {
    (void)ctx;
    switch (event) {
        case SDR_EVT_DISCONNECTED:
            evt_disconnected = true;
            break;
        case SDR_EVT_ERROR: {
            const sdr_error_info_t* e = payload;
            if (e) ESP_LOGW(TAG, "driver error %s: %s", sdr_err_name(e->code), e->message);
            break;
        }
        default:
            break;
    }
}

static void dsp_set_rate(uint32_t rate) {
    // Both supported rates keep the stage-1 outputs at 144 kHz and 288 kHz, so the decoders and the
    // audio path do not change. 1.152 MS/s comes straight from the front end (/8 and /4); 576 kS/s
    // is the 1.152 MS/s stream decimated 2:1 first (/4 and /2), which is the same span the user sees
    // in the spectrum. The filter taps are chosen so the absolute transition band is about the same
    // at both rates; the CPU cost per output is the same, the conversion in stage 1 is halved.
    int dec_n = (int)(rate / IF_RATE_NARROW);  // 8 @ 1.152, 4 @ 576
    int dec_w = (int)(rate / IF_RATE_WIDE);    // 4 @ 1.152, 2 @ 576 (stage 1 flips the output sign)
    int tap_n = rate >= SRC_RATE_2304 ? 80 : 40;
    int tap_w = rate >= SRC_RATE_2304 ? 72 : 40;
    if (dec_n < 2) dec_n = 2;
    if (dec_w < 2) dec_w = 2;
    if (dec_n > 16) dec_n = 16;
    if (dec_w > 16) dec_w = 16;
    stage1_init(&s1_narrow, tap_n, dec_n, (float)IF_RATE_NARROW / 2.0f / (float)rate, 60.0f);
    stage1_init(&s1_wide, tap_w, dec_w, (float)IF_RATE_WIDE / 2.0f / (float)rate, 60.0f);
    raw_carry  = 0;
    s576_fill  = 0;
    snap_fill  = 0;
}

static void dsp_setup(void) {
    // The int16 vector kernel is worth ~1.6x on stage 1 once it is in use, and the probe compares it
    // against the C loop before enabling it, so it can be tried here: if the core or the port does
    // not hand the PIE over the way esp-dsp expects, this falls back and only the speed is lost.
    if (!dsp_pie_probe()) ESP_LOGW(TAG, "PIE kernel unusable; stage 1 stays in C");
    bool ok  = cfir_init(&f_48k, 30, 3, S1_OUT_MAX);
    ok      &= cfir_init(&f_72k, 44, 2, S1_OUT_MAX);
    ok      &= cfir_init(&f_chan, 64, 1, CH_OUT_MAX);
    ok      &= rfir_init(&f_wfm_audio, 96, 6, S1_OUT_MAX);
    ok      &= ssb_init(&ssb, S1_OUT_MAX / 3 + 16);
    if (!ok) ESP_LOGE(TAG, "out of memory for DSP filters");
    cfir_design(&f_48k, 20000.0f / (float)IF_RATE_NARROW, 60.0f);
    cfir_design(&f_72k, 19000.0f / (float)IF_RATE_NARROW, 60.0f);
    rfir_design(&f_wfm_audio, 14000.0f / (float)IF_RATE_WIDE, 60.0f);
    // 2:1 decimator for the 576 kS/s rate. Its cutoff only has to clear the channel at fs/4 of the
    // 576 kS/s stream (+-12 kHz narrow, +-100 kHz broadcast FM) before stage 1 takes over; the
    // transition then reaches the alias images of that band (576 - 150 = 426 kHz and up) with 60 dB.
    // 33 taps keep the whole broadcast-FM channel flat to ~90 kHz and cost about 1 % of core 1.
    // Cutoff low enough that the WFM channel (44..244 kHz of the 576 kS/s stream) has no images to
    // fold: what aliases into its lower third comes from ~480 kHz below, and at 332 kHz a 300 kHz
    // cutoff was only 23 dB down. 260 kHz with 48 taps puts it past 60 dB, and the extra taps cost
    // nothing once the coefficient symmetry (or the PIE) is in play.
    dec2_init(&predec, 48, 260000.0f / (float)SRC_RATE_1152, 60.0f);
    if (!wfm_app_init(IF_RATE_WIDE)) ESP_LOGW(TAG, "WFM stereo/RDS decoder unavailable");
    dsp_set_rate(g_src_rate);
}

// What each mode takes out of the spectrum. The display marks this band, and the channel filter of
// NFM / AM / DMR is designed from it.
void mode_band_hz(demod_mode_t mode, int32_t* lo, int32_t* hi) {
    int32_t half;
    switch (mode) {
        case MODE_AM:
            half = 5000;
            break;
        case MODE_LSB:  // audio 0.3 .. 2.7 kHz below the carrier
            *lo = -2700;
            *hi = -300;
            return;
        case MODE_USB:  // ... and above it
            *lo = 300;
            *hi = 2700;
            return;
        case MODE_WFM:
            half = 100000;
            break;
        case MODE_DMR:
            half = 6250;
            break;
        // The digital modes need room for the carrier offset, not just their occupied bandwidth: with
        // the earlier +-3.1 kHz, NXDN and D-STAR failed 500 Hz off frequency. Measured end to end
        // through this filter and fmdisc_run() (2 kHz offset, noise before the carrier).
        case MODE_NXDN:  // 2400 symbol/s, +-1050 Hz deviation
            half = 4000;
            break;
        case MODE_DSTAR:  // GMSK 4800 bit/s, +-1200 Hz deviation
            half = 5000;
            break;
        case MODE_P25:  // C4FM 4800 symbol/s, +-1800 Hz deviation
            half = 6250;
            break;
        case MODE_M17:  // 4FSK 4800 symbol/s, +-2.4 kHz, RRC 0.5: 9 kHz. tests/test_m17_band.c:
            half = 5500;  // no loss to 2 kHz off at CNR 8 dB; +-7.5 kHz loses a third at 5 dB
            break;
        case MODE_YSF:  // C4FM 4800 symbol/s with a wider deviation than P25; +-6.25 kHz lost most
            half = 12500;  // voice at 2.7 kHz, +-12.5 kHz is the best at 2 to 3.2 kHz
            break;
        case MODE_TETRA:  // 25 kHz channel: 18 kHz symbol rate, root raised cosine with 35 % roll-off
            half = 12500;
            break;
        case MODE_NFM:
        default:
            half = 7500;
            break;
    }
    *lo = -half;
    *hi = half;
}

// ---- TETRA auto-centre ---------------------------------------------------------------------------
// A TETRA carrier that decodes is not necessarily where the dial says: the demodulator pulls the
// residual offset out with its own NCO (that is the "offset" the TETRA panel shows), so speech and
// signalling are fine while the VFO sits a few kHz beside the carrier. After TETRA_AC_CENTRE_MS of
// continuous decoding the VFO is moved onto the carrier by the offset the demodulator measures, so
// the dial, the step, the memories and the saved setting all name the signal being heard.
//
// The estimate is the demodulator's own (tetra_rx_status.freq_offset_hz: the phase of the training
// sequence in every slot, tracked by its carrier loop), not something measured here. It covers the
// whole 25 kHz channel without ambiguity, it exists only while the demodulator is locked and
// decoding, and it costs nothing extra: decoder.c copies the status after every block anyway.
//
// The correction is a plain move of the VFO, so it goes through the same path as a tuning step: in
// vfo_mode 0 the hardware is retuned to it, in vfo_mode 1 the NCO moves instead. The decoder is
// reset on the spot because its NCO holds the old offset: it would spend a second slewing to the
// new one (30 Hz per slot) and lose the lock on the way, while a reset has it acquire the centred
// carrier straight away.
//
// What keeps it from firing on noise, and from fighting the user:
//   - TETRA mode, the demodulator locked, and a BSCH with a good CRC decoded (status time.valid:
//     noise can hold the training sequences for a moment, it never decodes a BSCH);
//   - an SNR above TETRA_AC_MIN_SNR_DB;
//   - a measured offset inside the channel and outside TETRA_AC_MIN_HZ, and the correction itself
//     clamped to +-TETRA_AC_MAX_HZ: a wrong lock may not throw the receiver off the band;
//   - the VFO untouched for the whole window: any change restarts the timer (the finest tuning
//     step is 10 Hz, so a move of more than fifty Hz is covered with room to spare), which makes a
//     manual tune always win;
//   - one correction per visit to a frequency: the estimate is only as good as the demodulator's
//     carrier loop, and repeating it every window would walk the dial away if it had a bias. It is
//     armed again as soon as the VFO leaves the neighbourhood of where it was centred;
//   - no correction while a TETRA call follow is running: the follow owns the VFO, and a move it
//     did not make is a move it reads as the user tuning (follow_poll() cancels on that).
#define TETRA_AC_CENTRE_MS  5000   // continuous decoding before the VFO is corrected
#define TETRA_AC_MIN_HZ     50     // smaller offsets are noise: the dial is already on the carrier
#define TETRA_AC_MAX_HZ     8000   // most the VFO is ever moved in one correction
#define TETRA_AC_CHANNEL_HZ 12000  // a carrier further out than this is not this channel at all
#define TETRA_AC_USER_HZ    50     // neighbourhood of a correction that counts as "still on it"
#define TETRA_AC_MIN_SNR_DB 6.0f   // below this the constellation is not worth trusting
#define TETRA_AC_POLL_MS    100    // how often the demodulator is asked, 50 polls per window

static struct {
    int64_t  run_us;   // when the current run of good polls began, 0: none
    int64_t  poll_us;  // when the demodulator was last asked
    uint32_t vfo_hz;   // the VFO that run belongs to
    uint32_t done_hz;  // where a correction put it, 0: nothing corrected yet
} tetra_ac;

// Called from dsp_set_mode(): a new mode or a retune is not the run that was being timed. The
// "already centred here" mark stays: only the VFO leaving that frequency may arm another
// correction (and in vfo_mode 0 the retune that follows a correction comes through here too).
static void tetra_ac_reset(void) {
    tetra_ac.run_us  = 0;
    tetra_ac.poll_us = 0;
    tetra_ac.vfo_hz  = 0;
}

// Called once per block from the TETRA branch of process_block(). See the comment above.
static void tetra_autocentre(void) {
    int64_t now = esp_timer_get_time();
    if (now - tetra_ac.poll_us < (int64_t)TETRA_AC_POLL_MS * 1000) return;
    tetra_ac.poll_us = now;

    dec_tetra_carrier_t c;
    const bool usable = dec_tetra_carrier(&c) && c.decoding && c.snr_db >= TETRA_AC_MIN_SNR_DB && !g_follow.active &&
                        fabsf(c.freq_offset_hz) >= (float)TETRA_AC_MIN_HZ &&
                        fabsf(c.freq_offset_hz) <= (float)TETRA_AC_CHANNEL_HZ;
    if (!usable) {
        tetra_ac.run_us = 0;  // not decoding, or nothing worth correcting: start over
        return;
    }
    const uint32_t f = g_set.freq_hz;
    if (tetra_ac.done_hz != 0) {
        const int64_t d = (int64_t)f - (int64_t)tetra_ac.done_hz;
        if (d >= -TETRA_AC_USER_HZ && d <= TETRA_AC_USER_HZ) {
            tetra_ac.run_us = 0;  // still where it was centred: do not chase the estimate's own error
            return;
        }
        tetra_ac.done_hz = 0;  // the VFO has been somewhere else since: armed again
    }
    if (tetra_ac.run_us == 0 || f != tetra_ac.vfo_hz) {
        tetra_ac.run_us = now;  // first good poll, or somebody moved the VFO: (re)start the window
        tetra_ac.vfo_hz = f;
        return;
    }
    if (now - tetra_ac.run_us < (int64_t)TETRA_AC_CENTRE_MS * 1000) return;

    int32_t err = (int32_t)lroundf(c.freq_offset_hz);
    if (err > TETRA_AC_MAX_HZ) err = TETRA_AC_MAX_HZ;
    if (err < -TETRA_AC_MAX_HZ) err = -TETRA_AC_MAX_HZ;
    int32_t nf = (int32_t)f + err;
    if (nf < (int32_t)FREQ_MIN_HZ) nf = (int32_t)FREQ_MIN_HZ;
    if (nf > (int32_t)FREQ_MAX_HZ) nf = (int32_t)FREQ_MAX_HZ;
    if (g_set.freq_hz != f) {  // the UI moved it while this poll was deciding: its move wins
        tetra_ac.run_us = 0;
        tetra_ac.vfo_hz = g_set.freq_hz;
        return;
    }
    g_set.freq_hz    = (uint32_t)nf;  // one 32-bit store; the UI task is the only other writer
    tetra_ac.done_hz = (uint32_t)nf;
    tetra_ac.vfo_hz  = (uint32_t)nf;
    tetra_ac.run_us  = 0;
    dec_reset(MODE_TETRA);  // its NCO holds the old offset: acquire the centred carrier now
    settings_mark_dirty();  // this is the frequency the user meant: keep it over a reboot
    app_notice("TETRA centred %+d Hz", (int)(nf - (int32_t)f));
    ESP_LOGI(TAG, "TETRA auto-centre: %+d Hz, now %u.%03u MHz", (int)(nf - (int32_t)f), (unsigned)(nf / 1000000),
             (unsigned)(nf % 1000000 / 1000));
}

static void dsp_set_mode(demod_mode_t mode) {
    float bw = 7500.0f;  // half width of the channel filter; NFM, AM, DMR and the OpenRTX modes use it
    if (mode == MODE_NFM || mode == MODE_AM || mode == MODE_DMR || mode_is_digi_port(mode)) {
        int32_t lo, hi;
        mode_band_hz(mode, &lo, &hi);
        bw = (float)hi;
    }
    switch (mode) {
        case MODE_AM:
            biquad_lowpass(&aud_lp, 4500.0f, AUDIO_RATE, 0.707f);
            biquad_highpass(&aud_hp, 80.0f, AUDIO_RATE, 0.707f);
            break;
        case MODE_DMR:
            break;
        case MODE_NFM:
        default:
            biquad_lowpass(&aud_lp, 3200.0f, AUDIO_RATE, 0.707f);
            biquad_highpass(&aud_hp, 250.0f, AUDIO_RATE, 0.707f);
            break;
    }
    cfir_design(&f_chan, bw / (float)CH_RATE_48K, 60.0f);
    tetra_ac_reset();
    cfir_reset(&f_48k);
    cfir_reset(&f_72k);
    rfir_reset(&f_wfm_audio);
    if (mode == MODE_WFM) wfm_app_reset();
    ssb_reset(&ssb);
    nco_reset(&vfo_nco);
    memset(&disc, 0, sizeof(disc));
    deemph_state = 0.0f;
    am_carrier   = 0.0f;
    raw_carry    = 0;
    s576_fill    = 0;
    snap_fill    = 0;
    squelch_open = false;
    dec_reset(mode);
}

static float block_power_db(const cf32_t* x, int n) {
    if (n <= 0) return -200.0f;
    float acc = 0.0f;
    for (int i = 0; i < n; i++) acc += x[i].re * x[i].re + x[i].im * x[i].im;
    return 10.0f * log10f(acc / (float)n + 1e-20f);
}

static void update_squelch(float db) {
    int thr = g_set.squelch_db;
    if (thr <= -120) {
        squelch_open = true;
    } else if (squelch_open) {
        if (db < (float)thr - 2.0f) squelch_open = false;
    } else if (db > (float)thr) {
        squelch_open = true;
    }
    g_stat.squelch_open = squelch_open;
}

static void emit_audio(int n) {
    for (int i = 0; i < n; i++) {
        float v = squelch_open ? aud_f[i] : 0.0f;
        if (v > 1.0f) v = 1.0f;
        if (v < -1.0f) v = -1.0f;
        aud_i[i] = (int16_t)(v * 30000.0f);
    }
    cap_feed_s16(TAP_AUDIO, aud_i, n, AUDIO_RATE);
    if (squelch_open) rec_feed(aud_i, n);  // a recording skips what the squelch mutes
    audio_push(aud_i, n);
}

// WFM already delivers interleaved stereo; the recorder and the audio tap stay mono, so they get
// the downmix while the codec gets both channels.
static void emit_audio_stereo(int16_t* interleaved, int n) {
    for (int i = 0; i < n; i++) {
        int16_t l = interleaved[2 * i];
        int16_t r = interleaved[2 * i + 1];
        if (!squelch_open) {
            l = 0;
            r = 0;
        }
        interleaved[2 * i]     = l;
        interleaved[2 * i + 1] = r;
        aud_i[i]               = (int16_t)(((int32_t)l + (int32_t)r) / 2);
    }
    cap_feed_s16(TAP_AUDIO, aud_i, n, AUDIO_RATE);
    if (squelch_open) rec_feed(aud_i, n);
    audio_push_stereo(interleaved, n);
}

static void scope_real(const float* x, int n) {
    if (n > SCOPE_LEN) n = SCOPE_LEN;
    memcpy(g_scope.a, x, sizeof(float) * (size_t)n);
    for (int i = n; i < SCOPE_LEN; i++) g_scope.a[i] = 0.0f;
    g_scope.is_iq = false;
    g_scope.seq++;
}

static void scope_iq(const cf32_t* x, int n) {
    if (n > SCOPE_LEN) n = SCOPE_LEN;
    for (int i = 0; i < n; i++) {
        g_scope.a[i] = x[i].re;
        g_scope.b[i] = x[i].im;
    }
    for (int i = n; i < SCOPE_LEN; i++) g_scope.a[i] = g_scope.b[i] = 0.0f;
    g_scope.is_iq = true;
    g_scope.seq++;
}

// Process freshly read raw IQ. new_bytes were appended after the carried history in raw_buf.
static int64_t dec_us;   // time spent inside the protocol decoder since the last statistics update
static int64_t s1_us;    // ... in stage 1 (and the 2:1 decimator) since the last statistics update
static int64_t chan_us;  // ... in the channel filters since the last statistics update
volatile uint32_t g_dsp_stage1_us;  // mean microseconds per block, last second
volatile uint32_t g_dsp_chan_us;    // ... same for the channel filters

static void process_block(demod_mode_t mode, int new_bytes) {
    const uint8_t* fresh  = raw_buf + raw_carry * 2;
    int            total  = raw_carry + new_bytes / 2;
    bool           zoom   = g_set.zoom;
    uint32_t       if_rate = (mode == MODE_WFM) ? IF_RATE_WIDE : IF_RATE_NARROW;

    // ADC range, sampled sparsely (every 3rd byte alternates between I and Q).
    for (int i = 0; i < new_bytes; i += 3) {
        uint8_t v = fresh[i];
        if (v < adc_lo) adc_lo = v;
        if (v > adc_hi) adc_hi = v;
        adc_clip += (v == 0 || v == 255);
    }
    adc_seen += (uint32_t)(new_bytes + 2) / 3;

    stage1_t* s1 = mode == MODE_WFM ? &s1_wide : &s1_narrow;
    int       consumed = 0;
    int       n1;
    int64_t   t0 = esp_timer_get_time();

    if (g_src_rate == SRC_RATE_576) {
        // The front end still delivers 1.152 MS/s (the RSPdx's MSi2500 stops at ~1.3 MS/s and the
        // source seam has no minimum-rate capability): decimate 2:1 here and run stage 1 at 576 kS/s.
        // The raw tap and the wideband spectrum are the only things that want bytes, so the extra
        // copy is only made when one of them is asking.
        bool want_cu8 = (g_snap.req && !zoom) || g_cap.state == CAP_ARMED || g_cap.state == CAP_RECORDING;
        int  nh       = dec2_run(&predec, raw_buf, total, s576_i16 + 2 * s576_fill,
                                 want_cu8 ? s576_cu8 + 2 * s576_fill : NULL, &consumed);
        raw_carry = total - consumed;
        memmove(raw_buf, raw_buf + consumed * 2, (size_t)raw_carry * 2);
        s576_fill += nh;
        if (want_cu8) {
            cap_feed_u8(TAP_RAW, s576_cu8, (size_t)(2 * nh), g_src_rate);
            if (g_snap.req && !zoom && nh * 2 >= SNAP_LEN * 2) {
                memcpy(g_snap.raw, s576_cu8, SNAP_LEN * 2);
                g_snap.is_zoom = false;
                g_snap.rate    = g_src_rate;
                g_snap.freq_hz = tuned_freq;
                g_snap.off_hz  = soft_off_hz;
                g_snap.req     = false;  // before seq: the UI re-arms as soon as it sees the sequence
                g_snap.seq++;
            }
        }
        n1 = stage1_run_s16(s1, s576_i16, s576_fill, s1_out, &consumed);
        s576_fill -= consumed;
        memmove(s576_i16, s576_i16 + 2 * consumed, sizeof(int16_t) * 2 * (size_t)s576_fill);
    } else {
        cap_feed_u8(TAP_RAW, fresh, (size_t)new_bytes, g_src_rate);
        // Wideband spectrum snapshot straight from the raw stream.
        if (g_snap.req && !zoom && new_bytes >= SNAP_LEN * 2) {
            memcpy(g_snap.raw, fresh, SNAP_LEN * 2);
            g_snap.is_zoom = false;
            g_snap.rate    = g_src_rate;
            g_snap.freq_hz = tuned_freq;
            g_snap.off_hz  = soft_off_hz;
            g_snap.req     = false;  // before seq: the UI re-arms as soon as it sees the sequence
            g_snap.seq++;
        }
        n1 = stage1_run(s1, raw_buf, total, s1_out, &consumed);
        raw_carry = total - consumed;
        memmove(raw_buf, raw_buf + consumed * 2, (size_t)raw_carry * 2);
    }
    s1_us += esp_timer_get_time() - t0;

    cap_feed_cf32(TAP_IF, s1_out, n1, if_rate);

    if (g_snap.req && zoom) {
        int take = SNAP_LEN - snap_fill;
        if (take > n1) take = n1;
        memcpy(g_snap.iq + snap_fill, s1_out, sizeof(cf32_t) * (size_t)take);
        snap_fill += take;
        if (snap_fill >= SNAP_LEN) {
            snap_fill      = 0;
            g_snap.is_zoom = true;
            g_snap.rate    = if_rate;
            g_snap.freq_hz = tuned_freq;
            g_snap.off_hz  = soft_off_hz;
            g_snap.req     = false;
            g_snap.seq++;
        }
    } else {
        snap_fill = 0;
    }

    // VFO off the span centre: move the demodulator, not the hardware. SSB already does this with
    // its own oscillator at 48 kHz, after the channel filter.
    if (soft_off_hz != 0 && !mode_is_ssb(mode)) nco_run(&vfo_nco, s1_out, n1);

    if (mode == MODE_WFM) {
        float db = block_power_db(s1_out, n1);
        g_stat.chan_db = db;
        update_squelch(db);
        for (int i = 0; i < n1; i++) fm_out[i] = fmdisc_run(&disc, s1_out[i]);
        cap_feed_f32(TAP_FM, fm_out, n1, 32767.0f / 3.14159265f, IF_RATE_WIDE);
        scope_real(fm_out, n1);
        int64_t tf = esp_timer_get_time();
        int     na = rfir_run(&f_wfm_audio, fm_out, n1, aud_f);
        chan_us += esp_timer_get_time() - tf;
        int nf = wfm_app_process(fm_out, n1, wfm_stereo, WFM_STEREO_MAX);
        if (nf > 0) {
            emit_audio_stereo(wfm_stereo, nf);
            return;
        }
        // 75 kHz deviation -> 1.636 rad/sample at 288 kHz; 50 us de-emphasis.
        for (int i = 0; i < na; i++) {
            deemph_state += 0.3408f * (aud_f[i] * (0.6f / 1.636f) - deemph_state);
            aud_f[i]      = deemph_state;
        }
        emit_audio(na);
        return;
    }

    if (mode == MODE_TETRA) {
        int64_t tc = esp_timer_get_time();
        int     n2 = cfir_run(&f_72k, s1_out, n1, ch_out);
        chan_us += esp_timer_get_time() - tc;
        cap_feed_cf32(TAP_CH, ch_out, n2, CH_RATE_TETRA);
        g_stat.chan_db = block_power_db(ch_out, n2);
        int64_t td = esp_timer_get_time();
        dec_tetra_feed(ch_out, n2);
        dec_us += esp_timer_get_time() - td;
        // The scope shows what the detector decides on: one point per symbol, after the matched
        // filter and the symbol timing, as the phase step from the symbol before. The channel
        // samples themselves (four per symbol, carrier offset still on them) are only ever a blob.
        static cf32_t sym[SCOPE_LEN];
        scope_iq(sym, dec_tetra_constellation(sym, SCOPE_LEN));
        tetra_autocentre();
        return;
    }

    int64_t tc = esp_timer_get_time();
    int     n2 = cfir_run(&f_48k, s1_out, n1, ch_out);
    chan_us += esp_timer_get_time() - tc;
    cap_feed_cf32(TAP_CH, ch_out, n2, CH_RATE_48K);

    if (mode_is_ssb(mode)) {
        int na = ssb_run(&ssb, ch_out, n2, aud_f);
        if (na > 0) {
            g_stat.chan_db = ssb.level_db;
            update_squelch(ssb.level_db);
            scope_real(aud_f, na);
            emit_audio(na);
        }
        return;
    }

    tc = esp_timer_get_time();
    int   n3 = cfir_run(&f_chan, ch_out, n2, chf_out);
    chan_us += esp_timer_get_time() - tc;
    float db = block_power_db(chf_out, n3);
    g_stat.chan_db = db;
    update_squelch(db);

    if (mode == MODE_AM) {
        for (int i = 0; i < n3; i++) {
            float mag   = sqrtf(chf_out[i].re * chf_out[i].re + chf_out[i].im * chf_out[i].im);
            am_carrier += (mag - am_carrier) * (1.0f / 2400.0f);
            float v     = (mag - am_carrier) / (am_carrier + 1e-6f);
            v           = biquad_run(&aud_hp, biquad_run(&aud_lp, v));
            aud_f[i]    = v * 0.7f;
        }
        scope_real(aud_f, n3);
        emit_audio(n3);
        return;
    }

    for (int i = 0; i < n3; i++) fm_out[i] = fmdisc_run(&disc, chf_out[i]);
    if (mode == MODE_APRS) aprs_app_feed(fm_out, n3);  // before de-emphasis: packet radio has none
    cap_feed_f32(TAP_FM, fm_out, n3, 32767.0f / 3.14159265f, CH_RATE_48K);
    scope_real(fm_out, n3);

    if (mode == MODE_DMR) {
        int64_t td = esp_timer_get_time();
        dec_dmr_feed(fm_out, n3);
        dec_us += esp_timer_get_time() - td;
        return;
    }

    if (mode_is_digi_port(mode)) {
        int64_t td = esp_timer_get_time();
        digi_app_feed(mode, fm_out, n3);
        dec_us += esp_timer_get_time() - td;
        return;
    }

    // NFM: 300 Hz de-emphasis corner, speech band-pass. 2.5 kHz deviation = 0.327 rad/sample.
    for (int i = 0; i < n3; i++) {
        deemph_state += 0.0385f * (fm_out[i] - deemph_state);
        float v       = biquad_run(&aud_hp, biquad_run(&aud_lp, deemph_state));
        aud_f[i]      = v * 6.0f;
    }
    emit_audio(n3);
}

// Direct sampling has no tuner gain; "auto" then stands for the RTL2832's digital AGC.
static void apply_gain(int idx) {
    esp_err_t err;
    if (dev_caps & SDR_CAP_RTL_AGC) {
        bool want = direct_mode && idx < 0;
        if (want != rtl_agc_on) {
            err = sdr_set_rtl_agc(sdr, want);
            if (err == ESP_OK) rtl_agc_on = want;
            else ESP_LOGW(TAG, "RTL AGC %d failed: %s", (int)want, sdr_err_name(err));
        }
    }
    g_stat.rtl_agc = rtl_agc_on;
    if (direct_mode) return;
    if (idx < 0 || idx >= g_stat.gain_count) {
        err = sdr_set_gain(sdr, -1);
    } else {
        err = sdr_set_gain(sdr, idx);
    }
    if (err != ESP_OK) ESP_LOGW(TAG, "gain change failed: %s", sdr_err_name(err));
}

// Antenna input, where the front end has more than one (the RSPdx-R2's A, B and C; an RTL-SDR has
// the single connector it has, and sdr_set_antenna() says so). The port can be changed while the
// stream runs: the front-end expander word is written again with the band's bits untouched, so no
// retune and no gap. The choice itself is a setting, so its field lives in app.h with the rest;
// without it the receiver stays on A, the only input every front end has.
#ifdef APP_SETTING_ANTENNA
#define RADIO_ANTENNA() ((int)g_set.antenna)
#else
#define RADIO_ANTENNA() (SDR_ANTENNA_A)
#endif

static void apply_antenna(int ant) {
    if (!(dev_caps & SDR_CAP_ANTENNA)) return;
    if (ant < SDR_ANTENNA_A || ant > SDR_ANTENNA_C) ant = SDR_ANTENNA_A;
    esp_err_t err = sdr_set_antenna(sdr, ant);
    if (err == ESP_OK) ESP_LOGI(TAG, "antenna %c", 'A' + ant);
    else ESP_LOGW(TAG, "antenna %c failed: %s", 'A' + ant, sdr_err_name(err));
}

static uint32_t lo_for(uint32_t channel_hz) {
    return channel_hz - g_src_rate / 4;
}

static bool uses_direct_sampling(uint32_t channel_hz) {
    return (dev_caps & SDR_CAP_DIRECT_SAMPLING) && lo_for(channel_hz) < DIRECT_SAMPLING_BELOW_HZ;
}

static void status_streaming(void) {
    set_status(RADIO_STREAMING, "%s (%s)", g_stat.device_name, g_stat.profile_name);
}

static void status_cannot_tune(uint32_t hz, esp_err_t err) {
    if (sdr_err_is_bad_freq(err)) {
        set_status(RADIO_ERROR, "This front end cannot tune to %u.%03u MHz%s", (unsigned)(hz / 1000000),
                   (unsigned)(hz % 1000000 / 1000),
                   hz < DIRECT_SAMPLING_BELOW_HZ ? " (no direct sampling)" : "");
    } else {
        set_status(RADIO_ERROR, "Tuning to %u.%03u MHz failed: %s", (unsigned)(hz / 1000000),
                   (unsigned)(hz % 1000000 / 1000), sdr_err_name(err));
    }
}

// The ppm setting is the crystal error as rtl_test / gqrx / kalibrate report it (positive = crystal
// fast, signals show up too low). The driver instead adds ppm to the frequency it programs, so the
// sign is flipped here.
static int driver_ppm(int ppm) {
    return -ppm;
}

// started_freq / started_ppm: what the dongle was started with. The settings may have changed while
// it was starting; the loop then retunes right away.
static void stream_loop(uint32_t started_freq, int started_ppm, int started_rate_idx) {
    uint32_t     hw_freq  = started_freq;  // channel frequency the hardware sits on
    uint32_t     cur_freq = started_freq;
    int          cur_ppm  = started_ppm;
    int          cur_gain = g_set.gain_idx;
    int          cur_ant  = RADIO_ANTENNA();
    int          cur_vfo  = g_set.vfo_mode;
    demod_mode_t cur_mode = g_set.mode;
    bool         tune_failed = false;
    int64_t      t_stat   = esp_timer_get_time();
    int64_t      busy_us  = 0;
    uint32_t     blk0     = g_stat.blocks;  // blocks at the start of the statistics window
    int          timeouts = 0;

    direct_mode        = uses_direct_sampling(hw_freq);
    rtl_agc_on         = false;
    g_stat.direct      = direct_mode;
    tuned_freq         = cur_freq;
    soft_off_hz        = 0;
    g_stat.soft_off_hz = 0;
    dsp_set_mode(cur_mode);
    ssb_tune(&ssb, cur_mode == MODE_LSB ? -1 : 1, 0.0f);
    nco_tune(&vfo_nco, 0.0f, (float)(cur_mode == MODE_WFM ? IF_RATE_WIDE : IF_RATE_NARROW));
    apply_gain(cur_gain);
    apply_antenna(cur_ant);

    while (!evt_disconnected) {
        // The front end always streams at 1.152 MS/s (see sdr_start below) and the 576 kS/s mode is a
        // decimation of this side, so a rate change is a DSP change: re-plan the stage-1 filters and
        // start the 576 decimator clean. It used to break out of this loop and restart the source,
        // which is the path that can leave bulk URBs in flight: the receiver stayed dead
        // (status=error, sps=0) until the app was relaunched.
        if (g_set.rate_idx != started_rate_idx) {
            int idx = g_set.rate_idx;
            if (idx < 0 || idx >= SRC_RATE_COUNT) idx = 0;
            started_rate_idx = idx;
            g_src_rate       = src_rate_table[idx];
            s576_fill        = 0;
            raw_carry        = 0;
            dsp_set_rate(g_src_rate);
            if (sdr_flush != NULL) (void)sdr_flush(sdr);
            g_stat.effective_sps = g_src_rate;
            ESP_LOGI(TAG, "rate now %u S/s (DSP), front end unchanged", (unsigned)g_src_rate);
        }
        // Apply setting changes between blocks; the driver pauses the bulk stream for EP0 itself.
        uint32_t     f   = g_set.freq_hz;
        int          ppm = g_set.ppm;
        demod_mode_t m   = g_set.mode;
        int          vfo = g_set.vfo_mode;
        if (f != cur_freq || ppm != cur_ppm || m != cur_mode || vfo != cur_vfo) {
            int32_t off  = (int32_t)(f - hw_freq);
            bool    hard = ppm != cur_ppm || tune_failed || vfo != cur_vfo;
            if (!vfo && !mode_is_ssb(m)) hard |= off != 0;  // without VFO the span follows the tuning
            hard |= off > soft_span(m) || off < -soft_span(m);
            if (hard) {
                if (ppm != cur_ppm) sdr_set_freq_correction(sdr, driver_ppm(ppm));
                esp_err_t err = sdr_retune(sdr, lo_for(f));
                if (err == ESP_OK) {
                    hw_freq = f;
                    if (tune_failed) status_streaming();
                    tune_failed = false;
                    bool direct = uses_direct_sampling(f);
                    if (direct != direct_mode) {
                        // The tuner was just switched out of or back into the signal path.
                        direct_mode   = direct;
                        g_stat.direct = direct;
                        apply_gain(cur_gain);
                    }
                } else {
                    ESP_LOGW(TAG, "retune %u failed: %s", (unsigned)f, sdr_err_name(err));
                    status_cannot_tune(f, err);
                    tune_failed = true;
                }
                // Drop samples that were still queued from the old frequency. sdr_flush() comes from
                // the source (it also drops the transfers still in flight); without it the old
                // blocking drain is the fallback.
                if (sdr_flush != NULL) {
                    (void)sdr_flush(sdr);
                } else {
                    size_t got = 0;
                    for (int i = 0; i < 64; i++) {
                        if (sdr_read(sdr, raw_buf, READ_BYTES, 0, &got) != ESP_OK || got == 0) break;
                    }
                }
                raw_carry = 0;
                s576_fill = 0;
            }
            if (hard || m != cur_mode) dsp_set_mode(m);
            cur_freq           = f;
            cur_ppm            = ppm;
            cur_mode           = m;
            cur_vfo            = vfo;
            tuned_freq         = f;
            soft_off_hz        = tune_failed ? 0 : (int32_t)(f - hw_freq);
            g_stat.soft_off_hz = soft_off_hz;
            ssb_tune(&ssb, m == MODE_LSB ? -1 : 1, (float)soft_off_hz);
            nco_tune(&vfo_nco, (float)soft_off_hz,
                     (float)(m == MODE_WFM ? IF_RATE_WIDE : IF_RATE_NARROW));
        }
        int gi = g_set.gain_idx;
        if (gi != cur_gain) {
            apply_gain(gi);
            cur_gain = gi;
        }
        int ai = RADIO_ANTENNA();
        if (ai != cur_ant) {
            apply_antenna(ai);
            cur_ant = ai;
        }

        size_t    got = 0;
        esp_err_t err = sdr_read(sdr, raw_buf + raw_carry * 2, READ_BYTES, 100, &got);
        if (err != ESP_OK || got == 0) {
            if (err != ESP_OK && !sdr_err_is_timeout(err)) {
                ESP_LOGW(TAG, "read failed: %s", sdr_err_name(err));
                break;
            }
            if (++timeouts > 30) {
                ESP_LOGW(TAG, "no samples for 3 s, restarting the stream");
                break;
            }
            continue;
        }
        timeouts = 0;

        int64_t t0 = esp_timer_get_time();
        if (g_cap.state == CAP_ARMED && g_stat.chan_db >= g_cap.trig_db) {
            g_cap.freq_hz = cur_freq;
            g_cap.mode    = cur_mode;
            g_cap.state   = CAP_RECORDING;
        }
        process_block(cur_mode, (int)got);
        g_stat.blocks++;
        int64_t t1 = esp_timer_get_time();
        busy_us   += t1 - t0;

        if (t1 - t_stat >= 1000000) {
            sdr_metrics_t mt;
            if (sdr_get_metrics(sdr, &mt) == ESP_OK) {
                g_stat.effective_sps = mt.effective_sps;
                g_stat.drops         = mt.overruns + mt.consumer_drops + mt.ring_overrun_blocks + mt.slot_starve_blocks;
            }
            g_stat.adc_min       = adc_lo;
            g_stat.adc_max       = adc_hi;
            g_stat.clip_permille = adc_seen ? (uint32_t)((uint64_t)adc_clip * 1000 / adc_seen) : 0;
            adc_lo               = 255;
            adc_hi               = 0;
            adc_clip = adc_seen = 0;
            uint32_t blocks      = g_stat.blocks - blk0;
            g_stat.cpu_permille  = (uint32_t)(busy_us * 1000 / (t1 - t_stat));
            g_stat.dec_permille  = (uint32_t)(dec_us * 1000 / (t1 - t_stat));
            g_dsp_stage1_us      = blocks ? (uint32_t)(s1_us / blocks) : 0;
            g_dsp_chan_us        = blocks ? (uint32_t)(chan_us / blocks) : 0;
            dec_us               = 0;
            s1_us                = 0;
            chan_us              = 0;
            busy_us              = 0;
            blk0                 = g_stat.blocks;
            t_stat               = t1;
        }
    }
}

static void usb_reserve_release(void);

// Brings the source up. It runs in whichever task calls it, and that is what decides which core
// takes the USB host interrupt and the bulk callbacks: app_main calls it on core 0 before
// radio_start(), so the ISR no longer lands on the DSP core. radio_task() falls back to calling it
// if nobody did.
esp_err_t radio_install(void) {
    if (sdr != NULL) return ESP_OK;
    esp_err_t err = ESP_OK;
#ifndef CONFIG_SDRPLAY_NET
    // The USB-A port is unpowered until the 5 V boost converter is switched on.
    err = bsp_power_set_usb_host_boost_enabled(true);
    if (err != ESP_OK) ESP_LOGW(TAG, "could not enable USB host power: %s", esp_err_to_name(err));
    vTaskDelay(pdMS_TO_TICKS(300));
    {
        bool      boost     = false;
        esp_err_t boost_err = bsp_power_get_usb_host_boost_enabled(&boost);
        ESP_LOGI(TAG, "USB host boost: %s (read %s)", boost ? "on" : "off", esp_err_to_name(boost_err));
        if (boost_err != ESP_OK || !boost) {
            ESP_LOGW(TAG, "USB host power is not on; the USB-A device cannot enumerate");
        }
    }
#ifdef CONFIG_RSPDX_NATIVE
    // The native USB host needs the reserved DMA pool now, not at stream start.
    usb_reserve_release();
#endif
#endif

    sdr_config_t cfg = {0};
    cfg.event_cb       = on_event;
    cfg.transfer_bytes = 16384;
    cfg.transfer_count = 6;
    cfg.task_core_id   = 0;
    err                = sdr_install(&cfg, &sdr);
    if (err != ESP_OK || sdr == NULL) {
        sdr = NULL;
        ESP_LOGE(TAG, "sdr_install: %s", sdr_err_name(err));
        return err != ESP_OK ? err : ESP_FAIL;
    }
    ESP_LOGI(TAG, "source %s installed on core %d", sdr_version_string(), (int)xPortGetCoreID());
    return ESP_OK;
}

static void radio_task(void* arg) {
    (void)arg;
    dsp_setup();

    esp_err_t err = radio_install();
    if (err != ESP_OK || sdr == NULL) {
        set_status(RADIO_ERROR, "Front end start failed: %s", sdr_err_name(err));
        vTaskDelete(NULL);
        return;
    }

    for (;;) {
        set_status(RADIO_NO_DEVICE, "%s", sdr_waiting_text());
        size_t count = 0;
        while (count == 0) {
            (void)sdr_refresh_devices(sdr);
            (void)sdr_device_count(sdr, &count);
            if (count == 0) vTaskDelay(pdMS_TO_TICKS(500));
        }

        set_status(RADIO_STARTING, "Starting receiver...");
        evt_disconnected = false;
        const uint32_t start_freq = g_set.freq_hz;
        const int      start_ppm  = g_set.ppm;
        int            rate_idx   = g_set.rate_idx;
        if (rate_idx < 0 || rate_idx >= SRC_RATE_COUNT) rate_idx = 0;
        g_src_rate = src_rate_table[rate_idx];
        dsp_set_rate(g_src_rate);
        (void)sdr_set_freq_correction(sdr, driver_ppm(start_ppm));
#ifndef CONFIG_SDRPLAY_NET
        usb_reserve_release();
#endif
        // The front end always streams at 1.152 MS/s: the RSPdx's MSi2500 stops at ~1.3 MS/s and the
        // source seam has no "minimum rate" capability, so the 576 kS/s mode is decimated here. The
        // LO stays fs/4 (of 1.152, or of 576) below the channel, which leaves the channel at +fs/4 of
        // the stream stage 1 sees either way.
        err = sdr_start(sdr, lo_for(start_freq), SRC_RATE_1152);
        if (err != ESP_OK) {
            // A frequency this front end cannot do is no reason to stay down: tune elsewhere and it starts.
            if (sdr_err_is_bad_freq(err)) status_cannot_tune(start_freq, err);
            else set_status(RADIO_ERROR, "Front end start failed: %s", sdr_err_name(err));
            for (int i = 0; i < 30 && g_set.freq_hz == start_freq; i++) vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        dev_caps = sdr_caps(sdr);

        sdr_device_info_t info;
        if (sdr_get_info(sdr, &info) == ESP_OK) {
            snprintf(g_stat.device_name, sizeof(g_stat.device_name), "%.24s %.30s", info.manufacturer, info.product);
        }
        snprintf(g_stat.profile_name, sizeof(g_stat.profile_name), "%s", sdr_profile_name(sdr));
        size_t ngains = 0;
        if (sdr_get_gains(sdr, g_stat.gains, MAX_GAINS, &ngains) != ESP_OK) ngains = 0;
        g_stat.gain_count = (int)ngains;
        status_streaming();

        stream_loop(start_freq, start_ppm, rate_idx);

        err = sdr_stop(sdr, 3000);
        if (err != ESP_OK) ESP_LOGW(TAG, "stop: %s", sdr_err_name(err));
        g_stat.effective_sps = 0;
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

// The driver needs six 16 kB DMA buffers from internal RAM and only asks for them once the dongle
// is there, long after everything else has taken its share and left the heap in pieces too small
// for them. Their room is set aside before the rest of the app starts and handed back just before
// the driver wants it.
#ifdef CONFIG_RSPDX_NATIVE
#define USB_RESERVE_COUNT 8
#else
#define USB_RESERVE_COUNT 6
#endif
#define USB_RESERVE_BYTES (16384 + 512)
static void* usb_reserve[USB_RESERVE_COUNT];

#ifndef CONFIG_SDRPLAY_NET
void radio_reserve_memory(void) {
#if defined(CONFIG_RSPDX_NATIVE) && defined(CONFIG_USB_HOST_DWC_DMA_CAP_MEMORY_IN_PSRAM)
    // The native RSPdx bulk transfers are allocated in PSRAM (CONFIG_USB_HOST_DWC_DMA_CAP_MEMORY_IN_PSRAM),
    // so this pool of internal DMA buffers is never used: holding ~135 KB back would only shrink the
    // heap the rest of the app needs.
    ESP_LOGI(TAG, "USB buffer reservation skipped: the RSPdx bulk transfers live in PSRAM");
    return;
#endif
    int reserved = 0;
    for (int i = 0; i < USB_RESERVE_COUNT; i++) {
        usb_reserve[i] = heap_caps_aligned_alloc(64, USB_RESERVE_BYTES, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
        if (usb_reserve[i] == NULL) ESP_LOGW(TAG, "USB buffer reservation %d failed", i);
        else reserved++;
    }
    ESP_LOGI(TAG, "USB buffers reserved: %d/%d, DMA free %u, largest %u", reserved, USB_RESERVE_COUNT,
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_DMA),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_DMA));
}

static void usb_reserve_release(void) {
    for (int i = 0; i < USB_RESERVE_COUNT; i++) {
        heap_caps_free(usb_reserve[i]);
        usb_reserve[i] = NULL;
    }
}
#else
void radio_reserve_memory(void) {}
#endif

void radio_start(void) {
    xTaskCreatePinnedToCore(radio_task, "radio_dsp", 16384, NULL, 17, NULL, 1);
}
