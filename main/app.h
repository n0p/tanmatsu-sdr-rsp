// SPDX-License-Identifier: AGPL-3.0-only
// Shared application state for the Tanmatsu SDR receiver.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "dsp.h"
#include "esp_err.h"
#include "sdkconfig.h"

#define APP_VERSION "0.3.2"

// ---- Rates ---------------------------------------------------------------------------------------
#define RTL_RATE      1152000u  // 28.8 MHz / 25, exact
#define RTL_LO_OFFSET (RTL_RATE / 4)  // channel sits at +fs/4 above the tuner LO
#define IF_RATE_NARROW 144000u  // stage 1 /8 (1.152) or /16 (2.304)
#define IF_RATE_WIDE   288000u  // stage 1 /4 (1.152) or /8 (2.304), broadcast FM
#define CH_RATE_48K    48000u   // NFM / AM / DMR channel rate, also the audio rate
#define CH_RATE_TETRA  72000u   // 4 samples per TETRA symbol
#define AUDIO_RATE     48000u

// Source rates the DSP chain can take without fractional resampling. Both keep the stage-1
// outputs at 144 kHz (narrow) and 288 kHz (WFM), so the decoders and audio path do not change.
#define SRC_RATE_1152  1152000u
#define SRC_RATE_576   576000u
#define SRC_RATE_2304  2304000u
#define SRC_RATE_COUNT 2
#define APP_SETTING_ANTENNA 1
extern const uint32_t src_rate_table[SRC_RATE_COUNT];
extern uint32_t       g_src_rate;  // source rate the DSP is currently running at

typedef enum {
    MODE_NFM = 0,
    MODE_AM,
    MODE_LSB,
    MODE_USB,
    MODE_WFM,
    MODE_DMR,
    MODE_TETRA,
    MODE_APRS,
    MODE_NXDN,
    MODE_P25,
    MODE_DSTAR,
    MODE_YSF,
    MODE_M17,  // last: the modes before it keep their numbers in saved settings and memories
    MODE_COUNT,
} demod_mode_t;

extern const char* const mode_names[MODE_COUNT];
// Mode by name, case-insensitive; -1 if unknown.
int mode_from_name(const char* name);

static inline bool mode_is_ssb(demod_mode_t m) {
    return m == MODE_LSB || m == MODE_USB;
}

// The receivers driven by main/digi_app.c (NXDN, P25, D-STAR and YSF ported from OpenRTX; M17 of
// our own). They are digital, but unlike DMR/TETRA they have no timeslots, so mode_is_digital()
// stays limited to the two native stacks.
static inline bool mode_is_digi_port(demod_mode_t m) {
    return m == MODE_NXDN || m == MODE_P25 || m == MODE_DSTAR || m == MODE_YSF || m == MODE_M17;
}

typedef enum {
    RADIO_NO_DEVICE = 0,
    RADIO_STARTING,
    RADIO_STREAMING,
    RADIO_ERROR,
} radio_status_t;

#define GAIN_AUTO     (-1)
#define MAX_GAINS     32
#define SNAP_LEN      2048
#define SCOPE_LEN     256

// Settings: written by the UI / console tasks, read by the DSP task.
typedef struct {
    volatile uint32_t     freq_hz;  // channel centre frequency
    volatile demod_mode_t mode;
    volatile int          gain_idx;  // index into gains[], or GAIN_AUTO
    volatile int          ppm;
    volatile int          squelch_db;  // dBFS threshold for NFM/AM audio, <= -120 = open
    volatile int          volume;      // 0..100, 0 = muted (amplifier off)
    volatile bool         zoom;        // spectrum source: false = wideband raw, true = IF stream
    volatile int          rate_idx;    // index into src_rate_table[]
    volatile int          vfo_mode;    // 0 = tuning moves the span, 1 = tuning moves the VFO
    volatile int          fft_bins_idx;// 0 = 2048, 1 = 1024, 2 = 512, 3 = 256
    volatile int          antenna;     // RSPdx-R2 port: 0 = A, 1 = B, 2 = C
    // Timeslot whose speech goes to the speaker: 0 = automatic (the first one that talks), or the
    // slot number (DMR 1..2, TETRA 1..4).
    volatile int          dmr_slot;
    volatile int          tetra_slot;
    volatile bool         tetra_follow;  // move to the traffic carrier a TETRA call announces
    volatile int          rec_format;    // rec_format_t (recfmt.h) of the next recording
    volatile bool         sds_log;       // received messages are also written to the SD card
} app_settings_t;

#define SQUELCH_OFF     (-200)
#define DMR_SLOTS       2
#define TETRA_SLOTS     4

static inline bool mode_is_digital(demod_mode_t m) {
    return m == MODE_DMR || m == MODE_TETRA;
}

// Status: written by the DSP task, read by the UI / console tasks.
typedef struct {
    volatile radio_status_t status;
    char                    status_text[64];
    char                    device_name[64];
    char                    profile_name[24];
    int                     gains[MAX_GAINS];  // tenth dB
    volatile int            gain_count;
    volatile uint32_t       effective_sps;
    volatile uint32_t       drops;       // driver-side lost blocks since start
    volatile uint32_t       cpu_permille;  // DSP task busy share
    volatile uint32_t       dec_permille;  // part of it spent in the DMR / TETRA decoder
    volatile float          chan_db;     // channel power, dBFS
    volatile uint8_t        adc_min, adc_max;  // raw ADC range over the last second
    volatile uint32_t       clip_permille;     // share of raw samples at the ADC rails
    volatile uint32_t       blocks;
    volatile uint32_t       blit_us;   // bsp_display_blit() of the last frame
    volatile uint32_t       ui_text_us;  // last frame: update_*() (FFT, labels, panel text)
    volatile uint32_t       ui_draw_us;  // last frame: spectrum + waterfall + widget + pastes
    volatile uint32_t       ui_spec_us;  // last frame: draw_spectrum() alone
    volatile uint32_t       ui_wf_us;    // last frame: draw_waterfall() alone
    volatile uint32_t       ui_total_us; // last frame: everything ui_frame() did
    // Worst case of each text stage since the last #STAT, in order: spectrum, view+band, scale, top,
    // panel, help. A single label rebuild by pax costs over a hundred milliseconds, and as the average
    // hides it, the peak is what has to be watched.
    volatile uint32_t       ui_max_us[6];
    volatile bool           squelch_open;
    volatile bool           direct;      // below 24 MHz: the RTL2832 samples the antenna itself, no tuner
    volatile bool           rtl_agc;     // ... with its digital AGC on
    volatile int32_t        soft_off_hz;  // SSB: tuned frequency minus the frequency the hardware sits on
} app_status_t;

extern app_settings_t g_set;
extern app_status_t   g_stat;

// ---- TETRA call following ----------------------------------------------------------------------
// What the decoder hears about the cell's traffic carriers. The DSP task writes it; the UI task
// polls it once per frame.
typedef struct {
    volatile uint32_t ann_seq;     // bumped for every speech call announcement
    volatile uint32_t target_hz;   // traffic carrier of that call
    volatile uint32_t main_hz;     // main carrier of the cell (SYSINFO)
    volatile uint32_t ul_freq_hz;  // uplink of the main carrier (SYSINFO), 0 if unknown
    volatile uint16_t call_id;
    volatile bool     speech;       // the announcement is a clear speech call
    volatile uint32_t activity_ms;  // esp_timer time of the last traffic frame on the tuned carrier
} tetra_dl_t;
extern tetra_dl_t g_tetra_dl;

// The follow that is running, for the screen: active, where it came from and where it is.
typedef struct {
    volatile bool     active;
    volatile uint32_t home_hz;
    volatile uint32_t target_hz;
    volatile uint16_t call_id;
} app_follow_t;
extern app_follow_t g_follow;

// ---- Radio / DSP task (radio.c) ------------------------------------------------------------------
void radio_reserve_memory(void);  // call before the rest of the app allocates
// Brings the USB front end up in the calling task; call it from app_main so the host interrupt is
// not taken on the DSP core. radio_start() calls it too if that was skipped.
esp_err_t radio_install(void);
void radio_start(void);
// The part of the spectrum a mode demodulates, in Hz relative to the tuned frequency (which is the
// suppressed carrier in the SSB modes, so their band lies to one side of it).
void mode_band_hz(demod_mode_t mode, int32_t* lo, int32_t* hi);

// Spectrum snapshots. The UI requests one, the DSP task fills it and bumps the sequence number.
typedef struct {
    volatile bool     req;
    volatile uint32_t seq;
    volatile bool     is_zoom;     // which source this snapshot came from
    volatile uint32_t rate;        // sample rate of the snapshot
    volatile uint32_t freq_hz;     // tuned frequency at capture time
    volatile int32_t  off_hz;      // where it sits in the snapshot, relative to the channel position
    uint8_t           raw[SNAP_LEN * 2];  // wideband: CU8 IQ (channel at +fs/4)
    cf32_t            iq[SNAP_LEN];       // zoom: IF stream, channel at 0 Hz
} snapshot_t;
extern snapshot_t g_snap;

// Small scope buffer for the UI widget: demodulated signal (real), or a constellation (TETRA): one
// point per symbol, scaled to an RMS radius of 1.
typedef struct {
    volatile uint32_t seq;
    volatile bool     is_iq;
    float             a[SCOPE_LEN];
    float             b[SCOPE_LEN];
} scope_t;
extern scope_t g_scope;

// ---- Capture taps (capture.c) --------------------------------------------------------------------
typedef enum {
    TAP_RAW = 0,  // CU8 IQ at g_src_rate, channel at +fs/4
    TAP_IF,       // CS16 IQ at the stage-1 rate
    TAP_CH,       // CS16 IQ at the channel rate (48k or 72k), before the channel filter
    TAP_FM,       // S16 discriminator output at 48k (pi rad == 32767)
    TAP_AUDIO,    // S16 mono audio at 48k
    TAP_COUNT,
} tap_t;

extern const char* const tap_names[TAP_COUNT];

typedef enum { CAP_IDLE = 0, CAP_ARMED, CAP_RECORDING, CAP_DONE } cap_state_t;

typedef struct {
    volatile cap_state_t state;
    tap_t                tap;
    uint8_t*             buf;
    size_t               size;
    volatile size_t      fill;
    float                trig_db;  // start when channel power exceeds this (<= -200: immediately)
    uint32_t             rate;
    uint32_t             freq_hz;
    demod_mode_t         mode;
} capture_t;
extern capture_t g_cap;

// Console task: allocate a PSRAM buffer for `ms` of the given tap and arm the capture. Recording
// starts with the next block whose channel power is >= trig_db.
bool cap_arm(tap_t tap, uint32_t ms, float trig_db);
void cap_release(void);
const char* cap_format(tap_t tap);

// Called from the DSP task.
void cap_feed_u8(tap_t tap, const uint8_t* data, size_t bytes, uint32_t rate);
void cap_feed_cf32(tap_t tap, const cf32_t* data, int n, uint32_t rate);
void cap_feed_f32(tap_t tap, const float* data, int n, float scale, uint32_t rate);
void cap_feed_s16(tap_t tap, const int16_t* data, int n, uint32_t rate);

// ---- Audio (audio.c) -----------------------------------------------------------------------------
void audio_init(void);
void audio_push(const int16_t* mono, int n);  // 48 kHz mono, from the DSP task
void audio_push_stereo(const int16_t* interleaved, int n);  // 48 kHz L,R pairs, from the DSP task
void audio_apply_volume(void);                // re-reads g_set.volume (and the headphone jack)

typedef struct {
    bool     i2s_ok;      // I2S channel found and started
    int      init_err;    // esp_err_t of the first failing set-up step, 0 = none
    int      vol_err, amp_err, last_write_err;
    bool     amplifier, headphones;
    int      codec_pct;   // what went to bsp_audio_set_volume()
    uint32_t chunks;      // 10 ms chunks accepted by the I2S driver (100 per second when it runs)
    uint32_t chunks_audio;  // ... of which taken from the ring (the rest was idle silence)
    uint32_t write_errors, overflows;
    uint32_t underruns;   // the ring ran empty while playing: at the end of every transmission, and ...
    uint32_t gaps;        // ... in the middle of one (samples arrived within 120 ms of an underrun)
    uint32_t fill;        // samples waiting in the ring
    uint32_t low_water;   // smallest fill seen right before a push while playing, since the last query
} audio_stats_t;
void audio_get_stats(audio_stats_t* out);

// ---- Recorder (rec.c) ----------------------------------------------------------------------------
// The audio that goes to the speaker, written to a file on the SD card while a recording runs.
// Everything the app writes to the card lives in one folder: recordings, message logs, screenshots.
// TETRA recordings and messages go into a folder per network in it, named MCC-MNC.
#define REC_MOUNT   "/sd"
#define REC_DIRNAME "tanmatsu-sdr-dv"
#define REC_DIR     REC_MOUNT "/" REC_DIRNAME
#define REC_DIR_OLD REC_MOUNT "/sdr-dv"  // what it was called at first: renamed when found
typedef enum { REC_IDLE = 0, REC_STARTING, REC_ON, REC_STOPPING } rec_state_t;
typedef struct {
    volatile rec_state_t state;
    char                 name[64];    // file of the running or the last recording, relative to REC_DIR
    volatile uint32_t    ms;          // audio in it
    volatile uint32_t    bytes;       // on the card (refreshed every few seconds)
    volatile uint32_t    dropped;     // samples lost because the card was too slow
    volatile uint32_t    enc_us_max, enc_us_avg, stack_free;  // longest single encoder call
    volatile int64_t     started_us;
} rec_status_t;
extern rec_status_t g_rec;
void rec_init(void);
void rec_toggle(void);     // start, or stop and close the file; reports through app_notice()
void rec_stop_wait(void);  // stop and wait until the file is closed and the card released
void rec_feed(const int16_t* pcm, int n);  // 48 kHz mono, from the DSP task
// The card, for anything else that wants to read it (console). Mounted on the first acquire,
// unmounted with the last release. On failure `why` says what is wrong.
bool rec_sd_acquire(char* why, size_t why_len);
void rec_sd_release(void);
// With the card acquired: makes sure REC_DIR exists, and the folder `sub` in it unless that is
// NULL or empty. False if it cannot be created (write protected, full).
bool rec_make_dir(const char* sub);
// The folder of a TETRA network inside REC_DIR.
void rec_plmn_dir(char* out, size_t len, unsigned mcc, unsigned mnc);
// DSP task, with every piece of TETRA speech that is recorded: the network it comes from.
void rec_note_plmn(unsigned mcc, unsigned mnc);

// ---- Received messages (msglog.c) ----------------------------------------------------------------
// TETRA short data (SDS) and status messages: the last ones are kept in memory for the F5 list,
// and with the "SDS log" setting on each one is also appended to a text file on the card,
//   <REC_DIR>/<MCC-MNC>/yyyymmdd-sds.txt
#define MSG_KEEP     32
#define MSG_TEXT_MAX 600  // the longest SDS (2047 bits) as hex digits, with its description
typedef struct {
    int64_t  time;      // time_t
    uint32_t freq_hz;
    bool     plmn;      // mcc / mnc are those of the cell it was received from
    uint16_t mcc, mnc;
    bool     to_card;   // the log was on when it arrived
    char     sys[8];    // "TETRA"
    char     from[28];  // SSI, or MCC-MNC-SSI when the sender gave its network; "?" if not in the message
    char     to[16];    // SSI, or "all"
    char     kind[8];   // "text", "status", "data"
    char     text[MSG_TEXT_MAX];  // UTF-8
} msg_t;
typedef struct {
    volatile uint32_t seen;     // messages received since the app started (repeats not counted)
    volatile uint32_t dup;      // repeats of a message within a few seconds, dropped
    volatile uint32_t written;  // lines written to the card
    volatile uint32_t errors;   // messages that could not be written
    volatile bool     card;     // the log holds the card right now
    char              file[64]; // last log file written, relative to REC_DIR
} msglog_status_t;
extern msglog_status_t g_msglog;
void msglog_init(void);
// DSP task. Never waits for the card.
void msglog_put(const char* sys, bool plmn, unsigned mcc, unsigned mnc, const char* from, const char* to,
                const char* kind, const char* text);
int  msglog_count(void);              // messages kept, 0..MSG_KEEP
bool msglog_get(int back, msg_t* out);  // 0 = the newest
void msglog_stop_wait(void);          // before the app exits: write what is pending, let go of the card

// ---- Screenshots (shot.c) ------------------------------------------------------------------------
void shot_init(void);
void shot_save(void);       // Fn+F6: the next frame, as a PNG file in REC_DIR; reports through app_notice()
void shot_stop_wait(void);  // before the app exits: finish the file that is being written
// For the console: a copy of the next frame in g_shot_buf. False if the display loop does not
// deliver one. After true, shot_release() when done with the buffer.
bool shot_grab(void);
void shot_release(void);

// ---- Console (console.c) -------------------------------------------------------------------------
void console_start(void);
// Screenshot hand-off (shot.c): the UI task copies the finished frame when asked.
extern volatile bool    g_shot_req;
extern volatile bool    g_shot_ready;
extern uint8_t*         g_shot_buf;
extern size_t           g_shot_size;

// ---- Memories (memory.c) -------------------------------------------------------------------------
// 10 banks of 10 memories (frequency + mode), kept in a text file on the internal FAT partition.
#define MEM_BANKS 10
#define MEM_SLOTS 10
#define MEM_FILE  "/int/sdr-dv/memories.txt"
void memo_init(void);
bool memo_get(int bank, int slot, uint32_t* freq_hz, demod_mode_t* mode);
// Stores the memory and rewrites the file. False if the file could not be written; the memory
// is then only kept until the app exits.
bool memo_set(int bank, int slot, uint32_t freq_hz, demod_mode_t mode);
// "ok", or why the file is not usable.
const char* memo_status(void);

// ---- Main task (main.c) --------------------------------------------------------------------------
// Memory key sequence in progress: M (load) or M S (save), waiting for a digit.
typedef enum { MEM_UI_IDLE = 0, MEM_UI_LOAD, MEM_UI_SAVE } mem_ui_t;
extern volatile mem_ui_t g_mem_ui;
extern volatile int      g_mem_bank;
// Settings menu (F2): the items in the order they are shown, column after column.
typedef enum {
    MENU_PPM = 0,
    MENU_GAIN,
    MENU_SQUELCH,
    MENU_STEP,
    MENU_SPAN,
    MENU_RATE,
    MENU_ANT,
    MENU_FFT_BINS,
    MENU_MODE,
    MENU_DMR_SLOT,
    MENU_TETRA_SLOT,
    MENU_TETRA_FOLLOW,
    MENU_BANK,
    MENU_REC_FORMAT,
    MENU_SDS_LOG,
    MENU_COUNT,
} menu_item_t;
extern volatile bool g_menu_open;
extern volatile int  g_menu_sel;
extern volatile bool g_mode_open;  // TAB: the mode picker covers the middle of the screen
extern volatile int  g_mode_sel;
void                 menu_item_text(int item, const char** label, char* value, size_t len);
// Squelch adjustment (S): + and - move the squelch level instead of the gain until S is pressed again.
extern volatile bool g_sq_adjust;
extern volatile bool g_help_open;  // F4: the list of keys covers the spectrum
extern volatile int  g_help_scroll;  // which rows of the key list are shown
extern volatile bool g_msgs_open;  // F5: ... or the list of received messages,
extern volatile int  g_msgs_scroll;  // which starts this many messages below the newest
extern volatile bool g_calls_open;   // Fn+F5: the call history, in the same place
extern volatile int  g_calls_scroll;  // which starts this many calls below the newest
// One-line message shown in place of the key help for a few seconds.
void                     app_notice(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
extern char              g_notice[96];
extern volatile int64_t  g_notice_until;  // esp_timer time

void settings_mark_dirty(void);
void app_exit_to_launcher(void);
// Remote key injection for testing: nav_key is a bsp_input_navigation_key_t or 0 (with the
// BSP_INPUT_MODIFIER_* bits held down with it), ascii a char or 0.
void     app_inject_key(int nav_key, uint32_t modifiers, char ascii);
// ... and a navigation key held down for a while: one call with down = true, one with false.
void     app_inject_key_edge(int nav_key, bool down);

// ---- LEDs A and B (leds.c) -----------------------------------------------------------------------
typedef struct {
    volatile uint32_t a, b;      // colours as written, 0xRRGGBB
    volatile float    snr_db;    // what A shows
    volatile int      setting;   // LED brightness of the device, percent
    volatile int      full;      // colour value used for "on"
    volatile uint32_t sends;     // I2C writes so far
    volatile int      err;       // result of the last one
} led_status_t;
extern led_status_t g_led;
void leds_init(void);    // hands the other LEDs back to the keyboard controller, A and B dark
void leds_update(void);  // every frame; does something four times a second
void leds_off(void);

// ---- Battery level (battery.c) -------------------------------------------------------------------
typedef struct {
    volatile int      pct;       // 0..100, smoothed; -1: no battery or no reading
    volatile bool     present;   // a battery is installed and was read
    volatile bool     charging;
    volatile bool     usb;       // a power supply is attached
    volatile uint16_t mv;        // battery voltage of the last reading
    volatile int      err;       // result of the last reading
} battery_status_t;
extern battery_status_t g_bat;
void battery_update(void);  // every frame; reads the battery every five seconds
extern volatile float g_ui_fps;
extern volatile int   g_step_idx;

// Tuning helpers shared by the keyboard and the console.
// The native RSPdx-R2 build tunes from its own plan, 1 kHz - 2 GHz, with the HF rows going through
// the tuner's AM input and its 120 MHz upconverter. One limit is ours: the source places the channel
// fs/4 above the tuner's LO (288 kHz at 1.152 MS/s), so a channel below that would need a negative
// LO. The floor here is therefore just above fs/4, not the chip's 1 kHz.
// The RTL-SDR build needs direct sampling (Blog V3 and compatibles) or an HF upconverter (V4) below
// 24 MHz, and the network bridge puts the channel fs/4 above its own LO as well.
#ifdef CONFIG_RSPDX_NATIVE
#define FREQ_MIN_HZ (SRC_RATE_1152 / 4 + 2000u)
#define FREQ_MAX_HZ 2000000000u
#elif defined(CONFIG_SDRPLAY_NET)
#define FREQ_MIN_HZ (100000u + RTL_LO_OFFSET)
#define FREQ_MAX_HZ 2000000000u
#else
#define FREQ_MIN_HZ (24000u + RTL_LO_OFFSET)
#define FREQ_MAX_HZ 1766000000u
#endif
#define DIRECT_SAMPLING_BELOW_HZ 24000000u
void app_set_freq(uint32_t hz);
void app_set_mode(demod_mode_t mode);
void app_set_gain_idx(int idx);
void app_set_volume(int volume);
void app_tetra_ul_toggle(void);  // Fn+U: the uplink of the TETRA cell, and back
