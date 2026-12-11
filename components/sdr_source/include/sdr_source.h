// SPDX-License-Identifier: AGPL-3.0-only
// IQ source seam for the receiver.
//
// The DSP chain only needs three things from the front end: a CU8 stream at 1.152 MS/s with the
// channel parked at +fs/4, the ability to retune, and a gain ladder. Two implementations exist:
//
//   sdr_source_rtl.c   an RTL-SDR on the USB-A port (the default build)
//   sdrplay_net        an SDRplay RSPdx R2 behind the TCP bridge in tools/rspdx_bridge
//
// Only one of them is linked, selected by CONFIG_SDRPLAY_NET.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct sdr_source* sdr_source_handle_t;

// Capability bits used by radio.c. The network source has neither: it cannot do direct sampling
// and its gain ladder is its own.
#define SDR_CAP_DIRECT_SAMPLING (1u << 0)
#define SDR_CAP_RTL_AGC         (1u << 1)
#define SDR_CAP_ANTENNA         (1u << 2)  // more than one antenna input: sdr_set_antenna() does something

// Antenna inputs, as libmirisdr numbers them (MIRISDR_ANTENNA_A, _B, _C). Every front end has A,
// the only input an RTL-SDR has; the RSPdx-R2 adds B and C.
#define SDR_ANTENNA_A 0
#define SDR_ANTENNA_B 1
#define SDR_ANTENNA_C 2

typedef enum {
    SDR_EVT_DISCONNECTED = 0,
    SDR_EVT_ERROR,
} sdr_event_t;

typedef struct {
    int  code;
    char message[96];
} sdr_error_info_t;

typedef struct {
    char manufacturer[48];
    char product[48];
} sdr_device_info_t;

typedef struct {
    uint32_t effective_sps;
    uint32_t overruns;
    uint32_t consumer_drops;
    uint32_t ring_overrun_blocks;
    uint32_t slot_starve_blocks;
} sdr_metrics_t;

typedef struct {
    void (*event_cb)(sdr_event_t event, const void* payload, void* ctx);
    int transfer_bytes;
    int transfer_count;
    int task_core_id;
} sdr_config_t;

esp_err_t sdr_install(const sdr_config_t* cfg, sdr_source_handle_t* out);
esp_err_t sdr_refresh_devices(sdr_source_handle_t h);
esp_err_t sdr_device_count(sdr_source_handle_t h, size_t* count);
esp_err_t sdr_start(sdr_source_handle_t h, uint32_t lo_hz, uint32_t rate_sps);
esp_err_t sdr_stop(sdr_source_handle_t h, uint32_t timeout_ms);
esp_err_t sdr_read(sdr_source_handle_t h, uint8_t* buf, size_t max_bytes, uint32_t timeout_ms, size_t* got);
// Drops the samples already queued for the DSP (and, where the transport has them, the transfers in
// flight), so the next sdr_read() starts from the newest data. The stream keeps running; call it
// from the task that reads, after a retune. ESP_OK even when there was nothing to drop.
esp_err_t sdr_flush(sdr_source_handle_t h);
esp_err_t sdr_retune(sdr_source_handle_t h, uint32_t lo_hz);
esp_err_t sdr_set_freq_correction(sdr_source_handle_t h, int ppm);
// RTL2832 digital AGC (direct sampling only); not available on the network source.
esp_err_t sdr_set_rtl_agc(sdr_source_handle_t h, bool enable);
// Antenna input: SDR_ANTENNA_A/B/C. A is the only input most front ends have, and the only one
// they accept (ESP_ERR_NOT_SUPPORTED); the RSPdx-R2 switches its three ports. Stored and applied
// at once, whether or not a stream is running; ESP_ERR_INVALID_ARG for an input the board lacks.
esp_err_t sdr_set_antenna(sdr_source_handle_t h, int antenna);
// idx: 0 .. gain_count-1, or -1 for automatic gain.
esp_err_t sdr_set_gain(sdr_source_handle_t h, int idx);
esp_err_t sdr_get_gains(sdr_source_handle_t h, int* gains_tenth_db, int max, size_t* count);
uint32_t  sdr_caps(sdr_source_handle_t h);
esp_err_t sdr_get_info(sdr_source_handle_t h, sdr_device_info_t* info);
const char* sdr_profile_name(sdr_source_handle_t h);
esp_err_t sdr_get_metrics(sdr_source_handle_t h, sdr_metrics_t* out);
const char* sdr_version_string(void);
// Wording for the "waiting for a device" status line; the two sources differ.
const char* sdr_waiting_text(void);

const char* sdr_err_name(esp_err_t err);
bool        sdr_err_is_timeout(esp_err_t err);
bool        sdr_err_is_bad_freq(esp_err_t err);

#ifdef CONFIG_SDRPLAY_NET
// Endpoint of the RSPdx bridge. Stored in NVS under "rspnet"; defaults come from Kconfig.
void sdr_net_get_endpoint(char* host, size_t host_len, uint16_t* port);
esp_err_t sdr_net_set_endpoint(const char* host, uint16_t port);  // saves and reconnects
#else
static inline void sdr_net_get_endpoint(char* host, size_t host_len, uint16_t* port) {
    (void)host;
    (void)host_len;
    *port = 0;
}
static inline esp_err_t sdr_net_set_endpoint(const char* host, uint16_t port) {
    (void)host;
    (void)port;
    return ESP_ERR_NOT_SUPPORTED;
}
#endif

#ifdef __cplusplus
}
#endif
