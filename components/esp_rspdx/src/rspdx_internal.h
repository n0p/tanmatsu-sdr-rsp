// SPDX-License-Identifier: AGPL-3.0-only
// Shared state between rspdx.c (USB/stream) and rspdx_tune.c (MSi001/front-end).
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/stream_buffer.h"
#include "rspdx_usb.h"
#include "sdr_source.h"

// The stream: 1024-byte blocks, a 16-byte header and 504 signed 8-bit IQ pairs.
#define BLOCK_BYTES 1024
#define BLOCK_HDR   16
#define BLOCK_PAIRS 504

// 2.304 -> 1.152 MS/s halfband: 31 taps, of which only the centre and the seven symmetric pairs
// n = 2, 4 .. 14 (and 30 - n) are non-zero; the others are the zeros of the half-band sinc and
// the ends of the Blackman window. Integer taps in Q23 (the sum fits int32 for int8 input).
#define HB_TAPS  31
#define HB_HIST  (HB_TAPS - 1)  // input pairs carried from one block to the next
#define HB_PAIRS 7
#define HB_SHIFT 23

// Output collected over one USB transfer before it goes into the ring in one piece: 16 blocks
// of a 16 kB transfer give 8064 bytes after the halfband, 16128 without it.
#define STAGE_BYTES (8 * BLOCK_PAIRS * 2)

struct sdr_source {
    rspdx_usb_t usb;
    bool        found;
    bool        fw_done;
    bool        streaming;
    bool        fe_init;
    uint32_t    freq;
    int         gain_idx;
    int32_t     ppm;
    uint32_t    out_rate;
    bool        decim;
    int         antenna;   // SDR_ANTENNA_A/B/C, the port the expander switch selects
    uint16_t    fe_word;   // the plan's expander word last written, for a port change without a retune
    uint32_t    tune_row_khz;  // plan row of the last tune: a step inside it logs at debug level
    int32_t     tune_ppm;      // ppm the last tune used, to log a correction change

    // MSi001 shadow: the word ((val << 4) | reg) each register holds, one valid bit per register.
    // A retune sends only what changed; every word to the tuner goes through rspdx_msi001_write(),
    // which keeps this true (libmirisdr-6 reg.c, mirisdr_tuner_track).
    uint32_t    msi001_reg[16];
    uint16_t    msi001_valid;

    // Front-end expander shadow: the output word actually programmed, antenna bits included.
    uint16_t    fe_dir;
    bool        fe_valid;

    StreamBufferHandle_t ring;
    int32_t              hb_q[HB_PAIRS];  // taps n = 2, 4 .. 14 and their mirrors, Q23
    int32_t              hb_c;            // centre tap, Q23
    // Halfband input: HB_HIST pairs of history, then the payload of the current block.
    int8_t               hb_work[(HB_HIST + BLOCK_PAIRS) * 2] __attribute__((aligned(4)));
    uint8_t              stage[STAGE_BYTES] __attribute__((aligned(4)));
    size_t               stage_n;
    uint8_t              carry[BLOCK_BYTES];
    size_t               carry_n;
    bool                 synced;
    volatile uint32_t    drops;
    volatile uint32_t    resyncs;      // times the 1024-byte grid had to be found again
    uint32_t             resyncs_logged;
    volatile uint32_t    flush_drop;   // transfers sdr_flush() asked the callback to throw away

    // Measurements of the bulk callback, per second (see rspdx_perf.h).
    int64_t              perf_t0;
    int64_t              perf_busy_us;
    uint32_t             perf_bytes;
    uint32_t             perf_urbs;
    uint32_t             perf_max_us;
};

esp_err_t rspdx_write_reg(struct sdr_source* s, uint8_t reg, uint32_t val);
esp_err_t rspdx_read_mem(struct sdr_source* s, uint16_t addr, uint8_t* out, size_t len);
esp_err_t rspdx_msi001_write(struct sdr_source* s, uint8_t reg, uint32_t val);
esp_err_t rspdx_tune(struct sdr_source* s, uint32_t channel_hz);
esp_err_t rspdx_set_gain(struct sdr_source* s, int idx);
esp_err_t rspdx_set_antenna(struct sdr_source* s, int antenna);
