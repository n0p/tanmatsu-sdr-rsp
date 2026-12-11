// SPDX-License-Identifier: AGPL-3.0-only
// Native SDRplay RSPdx R2 front end on the Tanmatsu USB-A port.
//
// The protocol and the RSPdx-R2 sequences are ported from libmirisdr-6 (GPL-2.0-or-later,
// Copyright (C) 2013 Miroslav Slugen and contributors) and cross-checked against the Linux
// msi2500 driver and the SDRplay API. The firmware uploaded to the MSi2500 is msi2500-pps
// (MIT, Copyright (c) 2026 Bertold Van den Bergh), embedded in fw_pps.c.
//
// This driver covers enumeration, firmware upload, MSi2500 register access, the MSi001 SPI tunnel,
// the RSPdx-R2 init words, tuning (with the ppm correction on the PLL), the gain ladder, the
// antenna switch and the bulk IQ stream with its half-band decimation. Plan and measurements:
// ~/src/sdrplay-re/analysis/PORT_PLAN.md and docs/optimizaciones.md.

#include "sdr_source.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/stream_buffer.h"
#include "freertos/task.h"
#include "rspdx_internal.h"
#include "rspdx_perf.h"

static const char TAG[] = "rspdx";

#define RSPDX_VID 0x1df7
#define RSPDX_PID_R2 0x3060
#define RSPDX_PID_DX 0x3030
#define RSPDX_PID_ROM 0x2500

#define CMD_RESET 0x40
#define CMD_WREG 0x41
#define CMD_RREG 0x42
#define CMD_START 0x43
#define CMD_DOWNLOAD 0x44
#define CMD_STOP 0x45

#define USB_OUT_VENDOR \
    (USB_BM_REQUEST_TYPE_DIR_OUT | USB_BM_REQUEST_TYPE_TYPE_VENDOR | USB_BM_REQUEST_TYPE_RECIP_DEVICE)
#define USB_IN_VENDOR \
    (USB_BM_REQUEST_TYPE_DIR_IN | USB_BM_REQUEST_TYPE_TYPE_VENDOR | USB_BM_REQUEST_TYPE_RECIP_DEVICE)

#define FW_BLOCK 0x40
#define FW_CHUNK 64
#define FW_WAIT_MS 10000

#define HW_RATE 2304000u  // 1.152 MS/s is below the MSi2500 minimum; decimate by 2
#define OUT_RATE_1152 1152000u
#define OUT_RATE_2304 2304000u
#define RING_BYTES (1024 * 1024)
// The DSP task reads 16 kB at a time (radio.c READ_BYTES), like the RTL-SDR driver delivers it.
// When it waits on an empty ring it is woken once this much has arrived (every second or third
// transfer) rather than for each one; when the ring is not empty a read never waits.
#define RING_TRIGGER (16 * 1024)

extern const unsigned char msi2500pps_fw[];
extern const unsigned int  msi2500pps_fw_len;

esp_err_t rspdx_write_reg(struct sdr_source* s, uint8_t reg, uint32_t val) {
    uint32_t word = (uint32_t)reg | (val << 8);
    return rspdx_usb_control(&s->usb, USB_OUT_VENDOR, CMD_WREG,
                             (uint16_t)(word & 0xffff), (uint16_t)(word >> 16), NULL, NULL, 0, 1000);
}

esp_err_t rspdx_read_mem(struct sdr_source* s, uint16_t addr, uint8_t* out, size_t len) {
    size_t done = 0;
    while (done < len) {
        uint8_t  four[4];
        uint16_t n = (uint16_t)((len - done) > 4 ? 4 : (len - done));
        esp_err_t err = rspdx_usb_control(&s->usb, USB_IN_VENDOR,
                                          CMD_RREG, 0, (uint16_t)(addr - 0xC000 + done), NULL, four, 4, 1000);
        if (err != ESP_OK) return err;
        memcpy(out + done, four, n);
        done += n;
    }
    return ESP_OK;
}

// MSi001 over the MSi2500's register 9: 4-bit register address in the low nibble, 20-bit value.
// Every word that reaches the tuner passes here, so the shadow that lets rspdx_tune() skip a
// register the tuner already holds stays true (libmirisdr-6 reg.c, mirisdr_tuner_track).
esp_err_t rspdx_msi001_write(struct sdr_source* s, uint8_t reg, uint32_t val) {
    const uint32_t word = ((val & 0xfffff) << 4) | (reg & 0x0f);
    esp_err_t      err  = rspdx_write_reg(s, 0x09, word);
    if (err == ESP_OK) {
        s->msi001_reg[reg & 0x0f] = word;
        s->msi001_valid |= (uint16_t)(1u << (reg & 0x0f));
    } else {
        s->msi001_valid &= (uint16_t) ~(1u << (reg & 0x0f));
    }
    return err;
}

// ---- 2.304 -> 1.152 MS/s halfband --------------------------------------------------------------
//
// This runs in the USB event task on core 0, the core of the UI, for every sample. The first cut
// was a 31-tap float FIR over a circular buffer with two lrintf() library calls per output, about
// 550 instructions per output pair (objdump, -O2): more than core 0 has at 1.152 MS/s, so the UI
// task (priority 1) never ran. The half-band structure leaves 15 non-zero taps, symmetric about
// the centre: 7 pair sums, 8 multiplies per channel, in integers, about 93 instructions.
// Against the float version on 100 M host samples, 3.5 ppm of the outputs differ, by 1 LSB.

static struct sdr_source* the_source;  // for rspdx_get_perf()

static void hb_init(struct sdr_source* s) {
    const int M = HB_TAPS - 1;
    float     hb[HB_TAPS];
    float     sum = 0.0f;
    for (int n = 0; n < HB_TAPS; n++) {
        int   k = n - M / 2;
        float sinc = (k == 0) ? 0.5f : sinf(3.14159265358979f * 0.5f * (float)k) / (3.14159265358979f * (float)k);
        float w = 0.42f - 0.5f * cosf(2.0f * 3.14159265358979f * (float)n / (float)M) +
                  0.08f * cosf(4.0f * 3.14159265358979f * (float)n / (float)M);
        hb[n] = sinc * w;
        sum += hb[n];
    }
    for (int n = 0; n < HB_TAPS; n++) hb[n] /= sum;
    const float scale = (float)(1 << HB_SHIFT);
    for (int m = 0; m < HB_PAIRS; m++) {
        int n      = 2 + 2 * m;
        s->hb_q[m] = (int32_t)lrintf(0.5f * (hb[n] + hb[M - n]) * scale);
    }
    s->hb_c = (int32_t)lrintf(hb[M / 2] * scale);
    memset(s->hb_work, 0, sizeof(s->hb_work));
}

static inline uint8_t hb_out(int32_t acc) {
    int32_t v = (acc + (1 << (HB_SHIFT - 1))) >> HB_SHIFT;
    if (v > 127) v = 127;
    if (v < -128) v = -128;
    return (uint8_t)(v + 128);
}

// One block of 504 pairs in, 252 CU8 pairs out. x[2 * k] is the I of pair k of the work buffer;
// the output for block pair i (i even, as before: the first pair after hb_init() gives one) is
// centred on pair i + 15, with the newest pair i + 30.
static void hb_block(struct sdr_source* s, const int8_t* in, uint8_t* out) {
    int8_t* w = s->hb_work;
    memcpy(w + HB_HIST * 2, in, BLOCK_PAIRS * 2);
    const int32_t c = s->hb_c, q0 = s->hb_q[0], q1 = s->hb_q[1], q2 = s->hb_q[2], q3 = s->hb_q[3],
                  q4 = s->hb_q[4], q5 = s->hb_q[5], q6 = s->hb_q[6];
    for (int i = 0; i < BLOCK_PAIRS; i += 2) {
        const int8_t* x  = w + 2 * i;
        int32_t       yi = c * x[30] + q0 * (x[4] + x[56]) + q1 * (x[8] + x[52]) + q2 * (x[12] + x[48]) +
                     q3 * (x[16] + x[44]) + q4 * (x[20] + x[40]) + q5 * (x[24] + x[36]) + q6 * (x[28] + x[32]);
        int32_t yq = c * x[31] + q0 * (x[5] + x[57]) + q1 * (x[9] + x[53]) + q2 * (x[13] + x[49]) +
                     q3 * (x[17] + x[45]) + q4 * (x[21] + x[41]) + q5 * (x[25] + x[37]) + q6 * (x[29] + x[33]);
        *out++ = hb_out(yi);
        *out++ = hb_out(yq);
    }
    memmove(w, w + BLOCK_PAIRS * 2, HB_HIST * 2);
}

// The output of a whole USB transfer goes into the ring in one call: one critical section and at
// most one wake-up of the DSP task per transfer instead of one per 1 kB block.
static void stage_flush(struct sdr_source* s) {
    if (s->stage_n == 0) return;
    size_t sent = xStreamBufferSend(s->ring, s->stage, s->stage_n, 0);
    if (sent < s->stage_n) s->drops += (uint32_t)(s->stage_n - sent);
    s->perf_bytes += (uint32_t)sent;
    s->stage_n = 0;
}

static void process_block(struct sdr_source* s, const uint8_t* block) {
    const int8_t* p = (const int8_t*)(block + BLOCK_HDR);
    size_t        n = s->decim ? BLOCK_PAIRS : BLOCK_PAIRS * 2;
    if (s->stage_n + n > STAGE_BYTES) stage_flush(s);
    uint8_t* out = s->stage + s->stage_n;
    if (s->decim) {
        hb_block(s, p, out);
    } else {
        // 2.304 MS/s straight to the DSP: signed 8-bit to the CU8 the chain expects, four bytes
        // at a time (the stage is word aligned, every block lands at a multiple of 1008).
        memcpy(out, p, n);
        uint32_t* w = (uint32_t*)out;
        for (size_t i = 0; i < n / 4; i++) w[i] ^= 0x80808080u;
    }
    s->stage_n += n;
}

static void perf_roll(struct sdr_source* s, int64_t now);

// ---- block stream ------------------------------------------------------------------------------
//
// A bulk transfer holds a whole number of 1024-byte blocks while the grid is right, but the stream
// can start mid-block and a short or lost packet leaves the grid off at any point. The firmware
// stamps "BVDB" at header+8 of every block (msi2500-pps carries the same stamp libmirisdr reads at
// MIRISDR_FW_BLOCK), so every block is checked and the stream re-aligns on the next stamp instead
// of staying wrong until a restart.

static inline bool block_stamped(const uint8_t* blk) {
    return memcmp(blk + 8, "BVDB", 4) == 0;
}

// First offset >= from at which a stamped block starts; len when there is none. A "BVDB" inside
// sample data is not followed by another one a block later, so when a second header is in reach it
// has to agree.
static size_t find_block(const uint8_t* data, size_t from, size_t len) {
    for (size_t k = from; k + BLOCK_BYTES <= len; k++) {
        if (!block_stamped(data + k)) continue;
        if (k + 2 * BLOCK_BYTES <= len && !block_stamped(data + k + BLOCK_BYTES)) continue;
        return k;
    }
    return len;
}

static void bulk_consume(struct sdr_source* s, const uint8_t* data, size_t len) {
    size_t off = 0;

    if (!s->synced) {
        off = find_block(data, 0, len);
        if (off >= len) return;  // the stream has not started, or has not re-aligned yet
        s->synced  = true;
        s->carry_n = 0;
    }

    if (s->carry_n > 0) {
        // Finish the block the last transfer left part done (the tail was carried, so the rest of
        // it starts at data[0]).
        size_t take = BLOCK_BYTES - s->carry_n;
        if (take > len) take = len;
        memcpy(s->carry + s->carry_n, data, take);
        s->carry_n += take;
        off = take;
        if (s->carry_n < BLOCK_BYTES) goto out;  // still short: the next transfer ends it
        s->carry_n = 0;
        if (block_stamped(s->carry)) {
            process_block(s, s->carry);
        } else {
            // a packet went missing inside it: those bytes are of no use, find the grid again
            s->resyncs++;
            s->synced = false;
        }
    }

    while (off < len) {
        if (!s->synced) {
            size_t k = find_block(data, off, len);
            if (k >= len) goto out;  // the stamp is in the next transfer
            off       = k;
            s->synced = true;
        }
        if (len - off < BLOCK_BYTES) break;  // a tail: carried to the next transfer
        if (!block_stamped(data + off)) {
            // the grid moved: half a block was lost, or the transfer came short
            s->resyncs++;
            s->synced = false;
            off++;
            continue;
        }
        process_block(s, data + off);
        off += BLOCK_BYTES;
    }
    if (off < len) {
        s->carry_n = len - off;
        memcpy(s->carry, data + off, s->carry_n);
    }
out:
    stage_flush(s);
}

static void bulk_data(const uint8_t* data, size_t len, void* ctx) {
    struct sdr_source* s  = ctx;
    const int64_t      t0 = esp_timer_get_time();
    s->perf_urbs++;

    if (s->flush_drop > 0) {
        // sdr_flush(): this transfer was already on its way when the caller asked for the samples
        // in flight to go. Drop it whole; the first one after the queued URBs re-aligns on its stamp.
        s->flush_drop--;
        s->synced  = false;
        s->carry_n = 0;
        s->stage_n = 0;
    } else {
        bulk_consume(s, data, len);
    }

    const int64_t  t1  = esp_timer_get_time();
    const uint32_t dur = (uint32_t)(t1 - t0);
    s->perf_busy_us += dur;
    if (dur > s->perf_max_us) s->perf_max_us = dur;
    if (t1 - s->perf_t0 >= 1000000) perf_roll(s, t1);
}

// ---- diagnostics -------------------------------------------------------------------------------

static volatile rspdx_perf_t perf_last;
static volatile int64_t      perf_last_at;

// Called from the bulk callback once a second has gone by; publishes the window and starts the
// next. The first call after a (re)start only opens a window.
static void perf_roll(struct sdr_source* s, int64_t now) {
    int64_t span = now - s->perf_t0;
    if (s->perf_t0 != 0 && span > 0) {
        perf_last.out_sps     = (uint32_t)((int64_t)s->perf_bytes / 2 * 1000000 / span);
        perf_last.cb_permille = (uint32_t)(s->perf_busy_us * 1000 / span);
        perf_last.cb_max_us   = s->perf_max_us;
        perf_last.urbs        = (uint32_t)((int64_t)s->perf_urbs * 1000000 / span);
        perf_last_at          = now;
    }
    // A re-alignment is a loss event: say so once per second, not once per block.
    if (s->resyncs != s->resyncs_logged) {
        ESP_LOGW(TAG, "block grid lost %u time(s): re-aligned on the stream stamp",
                 (unsigned)s->resyncs);
        s->resyncs_logged = s->resyncs;
    }
    s->perf_t0      = now;
    s->perf_busy_us = 0;
    s->perf_bytes   = 0;
    s->perf_urbs    = 0;
    s->perf_max_us  = 0;
}

void rspdx_get_perf(rspdx_perf_t* out) {
    if (out == NULL) return;
    memset(out, 0, sizeof(*out));
    struct sdr_source* s = the_source;
    if (s == NULL || !s->streaming) return;
    if (esp_timer_get_time() - perf_last_at < 2500000) {
        out->out_sps     = perf_last.out_sps;
        out->cb_permille = perf_last.cb_permille;
        out->cb_max_us   = perf_last.cb_max_us;
        out->urbs        = perf_last.urbs;
    }
    out->ring_bytes = (uint32_t)xStreamBufferBytesAvailable(s->ring);
    out->ring_drops = s->drops;
}

// ADC PLL and register 7 for 2.304 MS/s, 504_S8, bulk (burst 4, decimation off).
static esp_err_t set_rate_2304(struct sdr_source* s) {
    static const int cand[] = {16, 14, 12, 10, 8};
    uint32_t         reg3 = 0, reg4 = 0;
    esp_err_t        err  = ESP_OK;
    for (unsigned t = 0; t < sizeof(cand) / sizeof(cand[0]); t++) {
        uint64_t vco   = (uint64_t)HW_RATE * (uint64_t)cand[t] * 12ULL;
        uint64_t n     = vco / 48000000ULL;
        uint64_t fract = (0x200000ULL * (vco % 48000000ULL) + 24000000ULL) / 48000000ULL;
        if (fract == 0x200000ULL) {
            n++;
            fract = 0;
        }
        reg3 = 3u | (((uint32_t)(cand[t] / 2 - 1) & 7u) << 2) | (((uint32_t)(fract >> 20) & 1u) << 7) |
               (((uint32_t)n & 0xfu) << 8) | (0x0du << 12) | (1u << 16);
        reg4 = (uint32_t)(fract & 0xfffffULL);
        err  = rspdx_write_reg(s, 0x04, reg4);
        if (err != ESP_OK) return err;
        err = rspdx_write_reg(s, 0x03, reg3);
        if (err != ESP_OK) return err;
        vTaskDelay(pdMS_TO_TICKS(1));  // let the VCO capacitance search settle
        uint8_t rd[4];
        if (rspdx_read_mem(s, 0xC000, rd, sizeof(rd)) != ESP_OK) break;
        uint8_t band = rd[0] & 0x0f;
        ESP_LOGI(TAG, "rate cand %d: reg3=%05x reg4=%05x band=%u", cand[t], (unsigned)reg3, (unsigned)reg4, band);
        if (band > 1 && band < 0x0e) break;
    }
    return rspdx_write_reg(s, 0x07, 0x0CD4);  // 504_S8 | (bulk burst 4 - 1) << 6 (libmirisdr debug)
}

static int fw_descriptor(const uint8_t* img, size_t size) {
    if (size < FW_BLOCK + 16 || memcmp(img + FW_BLOCK, "BVDB", 4) != 0) return -1;
    int at = img[FW_BLOCK + 12] | (img[FW_BLOCK + 13] << 8);
    if (at < 0 || (size_t)at + 18 > size || img[at] != 18 || img[at + 1] != 1) return -1;
    return at;
}

static void fw_patch(uint8_t* img, size_t size, uint16_t vid, uint16_t pid) {
    int at = fw_descriptor(img, size);
    if (at < 0) return;
    img[at + 8]  = (uint8_t)vid;
    img[at + 9]  = (uint8_t)(vid >> 8);
    img[at + 10] = (uint8_t)pid;
    img[at + 11] = (uint8_t)(pid >> 8);

    int sat = img[FW_BLOCK + 14] | (img[FW_BLOCK + 15] << 8);
    static const char serial[] = "00000001";
    const int         n        = (int)sizeof(serial) - 1;
    if (sat > 0 && (size_t)sat + 2 + 2 * n <= size) {
        img[sat]     = (uint8_t)(2 + 2 * n);
        img[sat + 1] = 3;
        for (int i = 0; i < n; i++) {
            img[sat + 2 + 2 * i] = (uint8_t)serial[i];
            img[sat + 3 + 2 * i] = 0;
        }
        img[at + 16] = 3;  // iSerialNumber
    }
}

static esp_err_t fw_upload(struct sdr_source* s) {
    const size_t len = msi2500pps_fw_len;
    uint8_t*     img = malloc(len);
    if (img == NULL) return ESP_ERR_NO_MEM;
    memcpy(img, msi2500pps_fw, len);
    fw_patch(img, len, RSPDX_VID, RSPDX_PID_R2);

    // The RSPdx-R2 boots its stock firmware from EEPROM. 0x44 is a ROM request: put GPIO_2
    // in input mode (no EEPROM boot) and reboot to ROM before uploading.
    (void)rspdx_write_reg(s, 0x08, 0xAA80);
    esp_err_t err = rspdx_usb_control(&s->usb, USB_OUT_VENDOR, CMD_RESET, 0, 0, NULL, NULL, 0, 2000);
    if (err == ESP_OK) {
        rspdx_usb_close_device(&s->usb);
        bool rom = false;
        for (int i = 0; i < 100 && !rom; i++) {
            vTaskDelay(pdMS_TO_TICKS(100));
            rom = rspdx_usb_find(&s->usb, RSPDX_VID, RSPDX_PID_R2) == ESP_OK ||
                  rspdx_usb_find(&s->usb, RSPDX_VID, RSPDX_PID_ROM) == ESP_OK;
        }
        if (!rom) {
            ESP_LOGE(TAG, "device did not come back after the ROM reset");
            free(img);
            return ESP_ERR_TIMEOUT;
        }
    } else {
        ESP_LOGW(TAG, "ROM reset failed (%s), trying a direct upload", esp_err_to_name(err));
    }

    err = ESP_OK;
    for (size_t off = 0; off < len; off += FW_CHUNK) {
        uint16_t n = (uint16_t)((len - off) > FW_CHUNK ? FW_CHUNK : (len - off));
        err = rspdx_usb_control(&s->usb, USB_OUT_VENDOR,
                                CMD_DOWNLOAD, (uint16_t)off, 0, img + off, NULL, n, 2000);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "firmware block at %u: %s", (unsigned)off, esp_err_to_name(err));
            break;
        }
    }
    free(img);
    if (err != ESP_OK) return err;

    ESP_LOGI(TAG, "firmware uploaded (%u bytes), rebooting to RAM", (unsigned)len);
    err = rspdx_usb_control(&s->usb, USB_OUT_VENDOR, CMD_RESET, 1, 0,
                            NULL, NULL, 0, 2000);
    if (err != ESP_OK) return err;
    rspdx_usb_close_device(&s->usb);
    err = rspdx_usb_wait(&s->usb, RSPDX_VID, RSPDX_PID_R2, FW_WAIT_MS);
    if (err == ESP_OK) vTaskDelay(pdMS_TO_TICKS(500));  // let the 8051 finish booting
    return err;
}

static esp_err_t init_hw(struct sdr_source* s) {
    esp_err_t err;
    // libmirisdr open: stop any stream, then the ADC, before the fixed init words.
    (void)rspdx_usb_control(&s->usb, USB_OUT_VENDOR, CMD_STOP, 0, 0, NULL, NULL, 0, 1000);
    err = rspdx_write_reg(s, 0x03, 0x00010000);  // ADC stop
    if (err) return err;
    // RSPdx-R2 init words (libmirisdr-6 sdrplay.c / hard.c, cross-checked with the service).
    err = rspdx_write_reg(s, 0x08, 0xEA80);  // GPIO3/2/1 outputs, GPIO0 input (MISO)
    if (err) return err;
    err = rspdx_write_reg(s, 0x09, 0x00000004);  // MSi001 reset / SPI mode (libmirisdr open)
    if (err) return err;
    s->msi001_valid = 0;  // the MSi001 just lost whatever it held
    s->fe_valid     = false;  // and so did the front-end expander (antenna/band word)
    s->fe_init      = false;
    err = rspdx_write_reg(s, 0x05, 0x00000C);
    if (err) return err;
    err = rspdx_write_reg(s, 0x00, 0x000200);
    if (err) return err;
    err = rspdx_write_reg(s, 0x02, 0x004801);
    if (err) return err;
    err = rspdx_msi001_write(s, 14, 0x00000);
    if (err) return err;
    err = rspdx_msi001_write(s, 5, 0x28BB8);
    if (err) return err;

    uint8_t id[16] = {0};
    if (rspdx_read_mem(s, 0x0040, id, sizeof(id)) == ESP_OK) {
        ESP_LOGI(TAG, "FW block @0x0040: %02x %02x %02x %02x %02x %02x %02x %02x", id[0], id[1], id[2], id[3],
                 id[4], id[5], id[6], id[7]);
    }
    return ESP_OK;
}

static esp_err_t find_any(struct sdr_source* s) {
    static const uint16_t pids[] = {RSPDX_PID_R2, RSPDX_PID_DX, 0x3050, RSPDX_PID_ROM};
    for (unsigned i = 0; i < sizeof(pids) / sizeof(pids[0]); i++) {
        if (rspdx_usb_find(&s->usb, RSPDX_VID, pids[i]) == ESP_OK) return ESP_OK;
    }
    return ESP_ERR_NOT_FOUND;
}

static esp_err_t ensure_ready(struct sdr_source* s) {
    if (!s->found) {
        if (find_any(s) != ESP_OK) return ESP_ERR_NOT_FOUND;
        s->found = true;
    }
    if (!s->fw_done) {
        esp_err_t err = fw_upload(s);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "firmware upload failed: %s", esp_err_to_name(err));
            return err;
        }
        err = init_hw(s);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "init failed: %s", esp_err_to_name(err));
            return err;
        }
        s->fw_done = true;
    }
    return ESP_OK;
}

esp_err_t sdr_install(const sdr_config_t* cfg, sdr_source_handle_t* out) {
    if (cfg == NULL || out == NULL) return ESP_ERR_INVALID_ARG;
    struct sdr_source* s = calloc(1, sizeof(*s));
    if (s == NULL) return ESP_ERR_NO_MEM;
    s->gain_idx = 16;
    s->out_rate = OUT_RATE_1152;
    s->decim    = true;
    s->antenna  = SDR_ANTENNA_A;  // the port the RSPdx-R2 powers up on
    s->ring     = xStreamBufferCreateWithCaps(RING_BYTES, RING_TRIGGER, MALLOC_CAP_SPIRAM);
    if (s->ring == NULL) s->ring = xStreamBufferCreateWithCaps(RING_BYTES, RING_TRIGGER, MALLOC_CAP_INTERNAL);
    if (s->ring == NULL) {
        free(s);
        return ESP_ERR_NO_MEM;
    }
    hb_init(s);
    esp_err_t err = rspdx_usb_install(&s->usb);
    if (err != ESP_OK) {
        vStreamBufferDeleteWithCaps(s->ring);
        free(s);
        return err;
    }
    if (find_any(s) == ESP_OK) s->found = true;
    the_source = s;
    *out = s;
    return ESP_OK;
}

esp_err_t sdr_refresh_devices(sdr_source_handle_t h) {
    if (h == NULL) return ESP_ERR_INVALID_ARG;
    if (!h->found) h->found = find_any(h) == ESP_OK;
    return ESP_OK;
}

esp_err_t sdr_device_count(sdr_source_handle_t h, size_t* count) {
    if (h == NULL || count == NULL) return ESP_ERR_INVALID_ARG;
    if (!h->found) h->found = find_any(h) == ESP_OK;
    *count = h->found ? 1 : 0;
    return ESP_OK;
}

esp_err_t sdr_start(sdr_source_handle_t h, uint32_t lo_hz, uint32_t rate_sps) {
    if (h == NULL) return ESP_ERR_INVALID_ARG;
    if (rate_sps != OUT_RATE_1152 && rate_sps != OUT_RATE_2304) return ESP_ERR_INVALID_ARG;
    h->out_rate = rate_sps;
    h->decim    = rate_sps == OUT_RATE_1152;
    h->freq     = lo_hz;
    h->synced   = false;
    h->carry_n  = 0;
    h->stage_n  = 0;
    h->perf_t0  = 0;
    h->flush_drop = 0;
    h->resyncs  = 0;
    h->resyncs_logged = 0;
    h->tune_row_khz = 0;  // the first tune of a stream reports itself on the console
    h->tune_ppm     = 0;
    // The whole tuner is written once per stream: the shadow may be from an earlier run, and a
    // restart is not worth trusting it over.
    h->msi001_valid = 0;
    if (h->decim) hb_init(h);
    esp_err_t err = ensure_ready(h);
    if (err != ESP_OK) return err;
    err = rspdx_tune(h, lo_hz + h->out_rate / 4);
    if (err != ESP_OK) return err;
    err = set_rate_2304(h);
    if (err != ESP_OK) return err;
    vTaskDelay(pdMS_TO_TICKS(50));
    err = rspdx_usb_stream_start(&h->usb, 3, bulk_data, h);
    if (err != ESP_OK) return err;
    vTaskDelay(pdMS_TO_TICKS(10));
    err = rspdx_write_reg(h, 0x10, 0x00000000);  // matches libmirisdr before CMD_START
    if (err != ESP_OK) {
        rspdx_usb_stream_stop(&h->usb);
        return err;
    }
    err = rspdx_usb_control(&h->usb, USB_OUT_VENDOR, CMD_START, 0, 0, NULL, NULL, 0, 1000);
    if (err != ESP_OK) {
        rspdx_usb_stream_stop(&h->usb);
        return err;
    }
    h->streaming = true;
    ESP_LOGI(TAG, "stream started at %.3f MHz, %u Hz out (%s)", lo_hz / 1e6, (unsigned)h->out_rate,
             h->decim ? "halfband /2" : "straight 504_S8");
    return ESP_OK;
}

esp_err_t sdr_stop(sdr_source_handle_t h, uint32_t timeout_ms) {
    (void)timeout_ms;
    if (h == NULL) return ESP_ERR_INVALID_ARG;
    if (h->streaming) {
        (void)rspdx_usb_control(&h->usb, USB_OUT_VENDOR, CMD_STOP, 0, 0, NULL, NULL, 0, 1000);
        rspdx_usb_stream_stop(&h->usb);
        h->streaming = false;
    }
    return ESP_OK;
}

esp_err_t sdr_read(sdr_source_handle_t h, uint8_t* buf, size_t max_bytes, uint32_t timeout_ms, size_t* got) {
    if (h == NULL || buf == NULL || got == NULL) return ESP_ERR_INVALID_ARG;
    *got = 0;
    if (!h->streaming) return ESP_ERR_INVALID_STATE;
    if (max_bytes & 1) max_bytes--;
    if (max_bytes == 0) return ESP_ERR_INVALID_ARG;
    size_t n = xStreamBufferReceive(h->ring, buf, max_bytes, pdMS_TO_TICKS(timeout_ms));
    if (n == 0) return ESP_ERR_TIMEOUT;
    *got = n;
    return ESP_OK;
}

esp_err_t sdr_flush(sdr_source_handle_t h) {
    if (h == NULL) return ESP_ERR_INVALID_ARG;
    // This runs in the DSP task, which is the ring's only reader, so draining it here is safe. The
    // USB callback on core 0 is the ring's only writer and it also owns stage_n and carry_n: it
    // clears them when it honours flush_drop. Touching them from here — or calling
    // xStreamBufferReset() while the producer is in the middle of a send — is the cross-core race
    // this used to have, and it could leave a slice of the old frequency in the ring.
    // flush_drop makes the callback throw away the transfers that were already in flight and
    // re-align the block grid on the next BVDB stamp; the stream itself goes on.
    h->flush_drop = RSPDX_USB_BULK_URBS;
    uint8_t junk[256];
    for (uint32_t i = 0; i < RING_BYTES / sizeof(junk) + 4; i++) {
        if (xStreamBufferReceive(h->ring, junk, sizeof(junk), 0) == 0) break;
    }
    return ESP_OK;
}

esp_err_t sdr_retune(sdr_source_handle_t h, uint32_t lo_hz) {
    if (h == NULL) return ESP_ERR_INVALID_ARG;
    h->freq = lo_hz;
    if (!h->fw_done) return ESP_OK;
    return rspdx_tune(h, lo_hz + h->out_rate / 4);
}

// Stored here and applied by the next rspdx_tune(), like esp_rtl_sdr does it for the RTL dongles.
// radio.c retunes after a change (driver_ppm() already put the sign in the driver's convention:
// a positive value moves the programmed LO up by that fraction).
esp_err_t sdr_set_freq_correction(sdr_source_handle_t h, int ppm) {
    if (h == NULL) return ESP_ERR_INVALID_ARG;
    h->ppm = ppm;
    return ESP_OK;
}

esp_err_t sdr_set_rtl_agc(sdr_source_handle_t h, bool enable) {
    (void)h;
    (void)enable;
    return ESP_ERR_NOT_SUPPORTED;
}

esp_err_t sdr_set_antenna(sdr_source_handle_t h, int antenna) {
    if (h == NULL) return ESP_ERR_INVALID_ARG;
    if (antenna < SDR_ANTENNA_A || antenna > SDR_ANTENNA_C) return ESP_ERR_INVALID_ARG;
    if (!h->fw_done) {
        // Nothing is programmed yet: the first tune writes the word with this port.
        h->antenna = antenna;
        return ESP_OK;
    }
    return rspdx_set_antenna(h, antenna);
}

esp_err_t sdr_set_gain(sdr_source_handle_t h, int idx) {
    if (h == NULL) return ESP_ERR_INVALID_ARG;
    h->gain_idx = idx;
    if (!h->fw_done) return ESP_OK;
    return rspdx_set_gain(h, idx);
}

esp_err_t sdr_get_gains(sdr_source_handle_t h, int* gains_tenth_db, int max, size_t* count) {
    (void)h;
    if (count == NULL) return ESP_ERR_INVALID_ARG;
    const int n = 29;
    if (gains_tenth_db != NULL) {
        for (int i = 0; i < n && i < max; i++) gains_tenth_db[i] = i * 10;
    }
    *count = (size_t)n;
    return ESP_OK;
}

uint32_t sdr_caps(sdr_source_handle_t h) {
    (void)h;
    return SDR_CAP_ANTENNA;  // three antenna ports on the front-end expander, A, B and C
}

esp_err_t sdr_get_info(sdr_source_handle_t h, sdr_device_info_t* info) {
    (void)h;
    if (info == NULL) return ESP_ERR_INVALID_ARG;
    memset(info, 0, sizeof(*info));
    snprintf(info->manufacturer, sizeof(info->manufacturer), "SDRplay");
    snprintf(info->product, sizeof(info->product), "RSPdx R2");
    return ESP_OK;
}

const char* sdr_profile_name(sdr_source_handle_t h) {
    (void)h;
    return "RSP";
}

esp_err_t sdr_get_metrics(sdr_source_handle_t h, sdr_metrics_t* out) {
    if (h == NULL || out == NULL) return ESP_ERR_INVALID_ARG;
    memset(out, 0, sizeof(*out));
    out->effective_sps       = h->streaming ? h->out_rate : 0;
    out->overruns            = h->resyncs;  // blocks lost in the transport: the grid had to be found again
    out->ring_overrun_blocks = h->drops;
    return ESP_OK;
}

const char* sdr_version_string(void) {
    return "rspdx-native 0.1";
}

const char* sdr_waiting_text(void) {
    return "No RSPdx R2 on the USB-A port";
}

const char* sdr_err_name(esp_err_t err) {
    switch (err) {
        case ESP_ERR_NOT_FOUND:
            return "RSPdx R2 not found";
        case ESP_ERR_TIMEOUT:
            return "USB timeout";
        default:
            return esp_err_to_name(err);
    }
}

bool sdr_err_is_timeout(esp_err_t err) {
    return err == ESP_ERR_TIMEOUT;
}

bool sdr_err_is_bad_freq(esp_err_t err) {
    return err == ESP_ERR_INVALID_ARG;
}
