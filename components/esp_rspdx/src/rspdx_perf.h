// SPDX-License-Identifier: AGPL-3.0-only
// Diagnostics of the native RSPdx stream, for the console (#PERF). Not part of sdr_source.h:
// the RTL-SDR build has no such numbers.
#pragma once

#include <stdint.h>

typedef struct {
    uint32_t out_sps;      // CU8 pairs per second that reached the ring (measured, not the nominal rate)
    uint32_t cb_permille;  // share of core 0 spent in the bulk callback: block parser, halfband, ring send
    uint32_t cb_max_us;    // longest single callback in that second
    uint32_t urbs;         // bulk transfers completed in that second
    uint32_t ring_bytes;   // bytes waiting in the ring for the DSP task right now
    uint32_t ring_drops;   // bytes the ring had no room for, since the stream started
} rspdx_perf_t;

// The figures of the last complete second; all zero while nothing streams.
void rspdx_get_perf(rspdx_perf_t* out);
