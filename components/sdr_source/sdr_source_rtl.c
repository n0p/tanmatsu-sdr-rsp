// SPDX-License-Identifier: AGPL-3.0-only
// RTL-SDR implementation of the source seam: a thin pass-through to esp_rtl_sdr.

#include "sdr_source.h"

#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "esp_rtl_sdr.h"

struct sdr_source {
    esp_rtl_sdr_handle_t rtl;
    sdr_config_t         cfg;
};

static void forward_event(esp_rtl_sdr_event_t event, const void* payload, void* ctx) {
    struct sdr_source* s = ctx;
    if (s == NULL || s->cfg.event_cb == NULL) return;
    switch (event) {
        case ESP_RTL_SDR_EVT_DISCONNECTED:
            s->cfg.event_cb(SDR_EVT_DISCONNECTED, NULL, NULL);
            break;
        case ESP_RTL_SDR_EVT_ERROR: {
            const esp_rtl_sdr_error_info_t* e = payload;
            sdr_error_info_t                 out = {0};
            if (e != NULL) {
                out.code = (int)e->code;
                snprintf(out.message, sizeof(out.message), "%s", e->message);
            }
            s->cfg.event_cb(SDR_EVT_ERROR, &out, NULL);
            break;
        }
        default:
            break;
    }
}

esp_err_t sdr_install(const sdr_config_t* cfg, sdr_source_handle_t* out) {
    if (cfg == NULL || out == NULL) return ESP_ERR_INVALID_ARG;
    struct sdr_source* s = calloc(1, sizeof(*s));
    if (s == NULL) return ESP_ERR_NO_MEM;
    s->cfg               = *cfg;
    esp_rtl_sdr_config_t rc;
    esp_rtl_sdr_config_default(&rc);
    rc.event_cb         = forward_event;
    rc.event_ctx        = s;
    rc.delivery_mode    = ESP_RTL_SDR_DELIVERY_READ;
    rc.transfer_bytes   = (size_t)cfg->transfer_bytes;
    rc.transfer_count   = (size_t)cfg->transfer_count;
    rc.usb_task_core_id = (uint8_t)cfg->task_core_id;
    esp_err_t err       = esp_rtl_sdr_install(&rc, &s->rtl);
    if (err != ESP_OK) {
        free(s);
        return err;
    }
    *out = s;
    return ESP_OK;
}

esp_err_t sdr_refresh_devices(sdr_source_handle_t h) {
    return esp_rtl_sdr_refresh_device_list(h->rtl);
}

esp_err_t sdr_device_count(sdr_source_handle_t h, size_t* count) {
    return esp_rtl_sdr_get_device_count(h->rtl, count);
}

esp_err_t sdr_start(sdr_source_handle_t h, uint32_t lo_hz, uint32_t rate_sps) {
    esp_rtl_sdr_stream_config_t sc;
    esp_rtl_sdr_stream_config_default(&sc);
    sc.preset          = ESP_RTL_SDR_PRESET_CUSTOM_HZ;
    sc.frequency_hz    = lo_hz;
    sc.sample_rate_sps = rate_sps;
    return esp_rtl_sdr_start(h->rtl, &sc);
}

esp_err_t sdr_stop(sdr_source_handle_t h, uint32_t timeout_ms) {
    return esp_rtl_sdr_stop(h->rtl, timeout_ms);
}

esp_err_t sdr_read(sdr_source_handle_t h, uint8_t* buf, size_t max_bytes, uint32_t timeout_ms, size_t* got) {
    return esp_rtl_sdr_read(h->rtl, buf, max_bytes, timeout_ms, got);
}

// The ESP-RTL driver has no flush of its own: what the receiver is about to process sits in its own
// pull ring, behind sdr_read(). Draining it here with zero-timeout reads is what discards the
// samples captured at the old frequency; the receiver only runs its old read loop when this symbol
// is missing, and it no longer is, so the drain has to happen in here.
esp_err_t sdr_flush(sdr_source_handle_t h) {
    if (h == NULL) return ESP_ERR_INVALID_ARG;
    static uint8_t junk[4096];
    size_t         got = 0;
    // 64 x 16 KB was the old receiver-side drain; 4 KB x 256 covers twice that with less per-call
    // overhead and stops as soon as the ring is empty.
    for (int i = 0; i < 256; i++) {
        if (esp_rtl_sdr_read(h->rtl, junk, sizeof(junk), 0, &got) != ESP_OK || got == 0) break;
    }
    return ESP_OK;
}

esp_err_t sdr_retune(sdr_source_handle_t h, uint32_t lo_hz) {
    return esp_rtl_sdr_retune_hz(h->rtl, lo_hz);
}

esp_err_t sdr_set_freq_correction(sdr_source_handle_t h, int ppm) {
    return esp_rtl_sdr_set_freq_correction(h->rtl, ppm);
}

esp_err_t sdr_set_rtl_agc(sdr_source_handle_t h, bool enable) {
    return esp_rtl_sdr_set_rtl_agc(h->rtl, enable);
}

// The RTL-SDR's antenna input is the one on the connector; there is nothing to switch.
esp_err_t sdr_set_antenna(sdr_source_handle_t h, int antenna) {
    (void)h;
    (void)antenna;
    return ESP_ERR_NOT_SUPPORTED;
}

esp_err_t sdr_set_gain(sdr_source_handle_t h, int idx) {
    if (idx < 0) return esp_rtl_sdr_set_tuner_gain_mode(h->rtl, ESP_RTL_SDR_GAIN_MODE_AUTO);
    size_t n = 0;
    int    gains[32];
    if (esp_rtl_sdr_get_tuner_gains(h->rtl, gains, 32, &n) != ESP_OK || idx >= (int)n)
        return ESP_ERR_INVALID_ARG;
    return esp_rtl_sdr_set_tuner_gain(h->rtl, gains[idx]);
}

esp_err_t sdr_get_gains(sdr_source_handle_t h, int* gains_tenth_db, int max, size_t* count) {
    return esp_rtl_sdr_get_tuner_gains(h->rtl, gains_tenth_db, (size_t)max, count);
}

uint32_t sdr_caps(sdr_source_handle_t h) {
    uint32_t caps = esp_rtl_sdr_get_device_capabilities(h->rtl);
    uint32_t out  = 0;
    if (caps & ESP_RTL_SDR_CAP_DIRECT_SAMPLING) out |= SDR_CAP_DIRECT_SAMPLING;
    if (caps & ESP_RTL_SDR_CAP_RTL_AGC) out |= SDR_CAP_RTL_AGC;
    return out;
}

esp_err_t sdr_get_info(sdr_source_handle_t h, sdr_device_info_t* info) {
    esp_rtl_sdr_device_info_t ri;
    esp_err_t                 err = esp_rtl_sdr_get_device_info(h->rtl, &ri);
    if (err != ESP_OK) return err;
    memset(info, 0, sizeof(*info));
    snprintf(info->manufacturer, sizeof(info->manufacturer), "%s", ri.manufacturer);
    snprintf(info->product, sizeof(info->product), "%s", ri.product);
    return ESP_OK;
}

const char* sdr_profile_name(sdr_source_handle_t h) {
    return esp_rtl_sdr_profile_to_name(esp_rtl_sdr_get_profile(h->rtl));
}

esp_err_t sdr_get_metrics(sdr_source_handle_t h, sdr_metrics_t* out) {
    esp_rtl_sdr_metrics_t m;
    esp_err_t             err = esp_rtl_sdr_get_metrics(h->rtl, &m);
    if (err != ESP_OK) return err;
    out->effective_sps        = m.effective_sps;
    out->overruns             = m.overruns;
    out->consumer_drops       = m.consumer_drops;
    out->ring_overrun_blocks  = m.ring_overrun_blocks;
    out->slot_starve_blocks   = m.slot_starve_blocks;
    return ESP_OK;
}

const char* sdr_version_string(void) {
    return esp_rtl_sdr_get_version_string();
}

const char* sdr_waiting_text(void) {
    return "No RTL-SDR on the USB-A port";
}

const char* sdr_err_name(esp_err_t err) {
    return esp_rtl_sdr_err_to_name(err);
}

bool sdr_err_is_timeout(esp_err_t err) {
    return err == ESP_RTL_SDR_ERR_TIMEOUT || err == ESP_ERR_TIMEOUT;
}

bool sdr_err_is_bad_freq(esp_err_t err) {
    return err == ESP_RTL_SDR_ERR_BAD_FREQ;
}
