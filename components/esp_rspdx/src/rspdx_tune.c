// SPDX-License-Identifier: AGPL-3.0-only
// MSi001 tuner and RSPdx-R2 front-end for the native driver.
//
// Ported from libmirisdr-6 src/soft.c and src/sdrplay.c (GPL-2.0-or-later, Copyright (C) 2013
// Miroslav Slugen and contributors). Only the zero-IF path used by the receiver is kept; HF
// direct sampling and HDR are not implemented yet.

#include "rspdx_internal.h"

#include <math.h>
#include <stdint.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char TAG[] = "rspdx_tune";

// The last tune, for #STAT (main/console.c). The driver's log goes to the same USB CDC as the
// console protocol, so tools/tsdr.py cannot read it; these are what a tune can be checked with from
// the host: the plan row it picked, the synthesizer frequency, register 0 and the expander word.
volatile uint32_t g_rspdx_tune_row_khz;
volatile uint32_t g_rspdx_tune_flo_khz;
volatile uint32_t g_rspdx_tune_reg0;
volatile uint32_t g_rspdx_tune_exp;

#define MSI001_MODE_AM  0x01
#define MSI001_MODE_VHF 0x02
#define MSI001_MODE_B3  0x04
#define MSI001_MODE_B45 0x08
#define MSI001_MODE_BL  0x10

#define SDRPLAY_A0 (1u << 0)
#define SDRPLAY_A1 (1u << 1)
#define SDRPLAY_A2 (1u << 2)
#define SDRPLAY_A3 (1u << 3)
#define SDRPLAY_A4 (1u << 4)
#define SDRPLAY_A5 (1u << 5)
#define SDRPLAY_A6 (1u << 6)

#define RSP1B_VHF_B45   0xBFDF
#define RSP1B_B3_L      0x7FDF
#define RSP1B_30_60     0x3D5F
#define RSP1B_250_300   0x3F5F
#define RSP1B_300_380   0x3C5F
#define RSP1B_380_420   0x3E5F
#define RSP1B_2_12      0x3CFF  // the 2-12 MHz bank: B1 and B0 low
#define RSP1B_12_30     0x3EFF  // the 12-30 MHz bank: B0 low
#define DXR2_LPF2       0x3DFF  // the 2 MHz low pass: B1 low

typedef struct {
    uint32_t low_khz;
    uint8_t  mode;
    uint8_t  upconvert;
    uint8_t  am_port;
    uint8_t  lo_div;
    uint8_t  if1_low;
    uint16_t expander;
} plan_row_t;

// RSPdx-R2 plan, 1 kHz - 2 GHz (libmirisdr-6 src/soft.c, hw_switch_freq_plan_rspdxr2). Below
// 30 MHz the HF input comes in through the tuner's AM port with the upconverting mixer on, which
// moves it up by 120 MHz before the second mixer: the synthesizer runs at 120 MHz + the channel and
// if1_low is 0 (the high side). The 2 MHz low pass takes the bottom, then the 2-12 and 12-30 MHz
// banks, instead of the VHF/B3/B45 inputs the higher rows use.
static const plan_row_t plan[] = {
    {0,      MSI001_MODE_AM, 1, 1, 16, 0, DXR2_LPF2},
    {2000,   MSI001_MODE_AM, 1, 1, 16, 0, RSP1B_2_12},
    {12500,  MSI001_MODE_AM, 1, 1, 16, 0, RSP1B_12_30},
    {30000, MSI001_MODE_AM, 1, 1, 16, 0, RSP1B_30_60},
    {32000, MSI001_MODE_AM, 1, 1, 16, 0, RSP1B_30_60},
    {35000, MSI001_MODE_AM, 1, 1, 16, 0, RSP1B_30_60},
    {38000, MSI001_MODE_AM, 1, 1, 16, 0, RSP1B_30_60},
    {42000, MSI001_MODE_AM, 1, 1, 16, 0, RSP1B_30_60},
    {47000, MSI001_MODE_AM, 1, 1, 16, 0, RSP1B_30_60},
    {55000, MSI001_MODE_VHF, 0, 0, 32, 0, RSP1B_VHF_B45},
    {108000, MSI001_MODE_B3, 0, 0, 16, 0, RSP1B_B3_L},
    {250000, MSI001_MODE_B3, 0, 0, 16, 0, RSP1B_B3_L},
    {255000, MSI001_MODE_AM, 1, 1, 16, 6, RSP1B_250_300},
    {280000, MSI001_MODE_AM, 1, 1, 16, 7, RSP1B_250_300},
    {300000, MSI001_MODE_AM, 1, 1, 16, 7, RSP1B_300_380},
    {350000, MSI001_MODE_AM, 1, 1, 16, 7, RSP1B_380_420},
    {420000, MSI001_MODE_B45, 0, 0, 4, 0, RSP1B_VHF_B45},
    {960000, MSI001_MODE_BL, 0, 0, 2, 0, RSP1B_B3_L},
    {2000001, 0, 0, 0, 0, 0, 0},
};

static const plan_row_t* plan_row(uint32_t hz) {
    const plan_row_t* row = &plan[0];
    for (unsigned i = 0; i < sizeof(plan) / sizeof(plan[0]); i++) {
        if (hz / 1000 >= plan[i].low_khz) row = &plan[i];
        else break;
    }
    return row->mode ? row : NULL;
}

// MCP23S18 on the MSi2500 SPI master, chip select GPIO_3.
static esp_err_t fe_xfer(struct sdr_source* s, uint8_t reg, uint8_t val) {
    esp_err_t err = rspdx_write_reg(s, 0x08, 0xEA80 & ~(1u << 11));
    if (err) return err;
    err = rspdx_write_reg(s, 0x0B, 0x06);  // 3-byte SPI transfer
    if (err) return err;
    err = rspdx_write_reg(s, 0x0C, (uint32_t)val << 8);
    if (err) return err;
    err = rspdx_write_reg(s, 0x0D, 0x4000u | reg);
    if (err) return err;
    uint8_t b[4];
    for (int i = 0; i < 50; i++) {
        if (rspdx_read_mem(s, 0xC014, b, sizeof(b)) == ESP_OK && (b[0] & 0x30) == 0x30) break;
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    (void)rspdx_write_reg(s, 0x0B, 0);
    return rspdx_write_reg(s, 0x08, 0xEA80);
}

static esp_err_t fe_init(struct sdr_source* s) {
    if (s->fe_init) return ESP_OK;
    esp_err_t err = fe_xfer(s, 0x05, 0);  // IOCON
    for (uint8_t a = 0x02; a <= 0x0D; a++) {
        if ((err = fe_xfer(s, a, 0)) != ESP_OK) return err;
    }
    if ((err = fe_xfer(s, 0x14, 0)) != ESP_OK) return err;  // OLATA
    if ((err = fe_xfer(s, 0x15, 0)) != ESP_OK) return err;  // OLATB
    s->fe_init = true;
    return ESP_OK;
}

static esp_err_t fe_send(struct sdr_source* s, uint16_t word) {
    // The plan's word with this board's always-off pins and the antenna switch. MCP23S18 pins are
    // open drain: cleared = pulled low = the switch line active. RSPdx-R2 (libmirisdr-6
    // src/sdrplay.c, mirisdr_sdrplay_word): A2 low alone is port A, A3 low alone port B, both low
    // port C, both released joins A and B. A0 low is the direct-sampling amplifier, off here.
    uint16_t ant = SDRPLAY_A2;                    // A: A2 low, A3 released
    if (s->antenna == SDR_ANTENNA_B) ant = SDRPLAY_A3;
    else if (s->antenna == SDR_ANTENNA_C) ant = SDRPLAY_A2 | SDRPLAY_A3;
    uint16_t w = word & ~(SDRPLAY_A0 | ant);

    // A retune inside one band plans the same word, and the expander still holds it: nothing to
    // clock out. A port change always moves A2/A3, so it goes out as before.
    if (s->fe_valid && s->fe_dir == w) {
        s->fe_word = word;  // the plan word this port was written with
        return ESP_OK;
    }

    esp_err_t err = fe_init(s);
    if (err) return err;
    if ((err = fe_xfer(s, 0x00, (uint8_t)w)) != ESP_OK) return err;         // IODIRA
    err = fe_xfer(s, 0x01, (uint8_t)(w >> 8));                            // IODIRB
    if (err == ESP_OK) {
        s->fe_dir   = w;
        s->fe_valid = true;
        s->fe_word  = word;  // the plan word this port was written with
        g_rspdx_tune_exp = w;  // #STAT: the word the expander actually holds
    }
    return err;
}

static uint32_t gain_word(int idx) {
    if (idx < 0) idx = 16;
    if (idx > 28) idx = 28;
    int gr    = 59 - (idx * 59) / 28;
    int lna   = idx >= 10;
    int mixer = idx >= 4;
    return (uint32_t)(gr & 0x3f) | ((uint32_t)mixer << 8) | ((uint32_t)lna << 9);
}

// Send an MSi001 register unless the tuner already holds it. Every word goes through
// rspdx_msi001_write(), which keeps the shadow, so the comparison is against what the chip was
// last told. force writes it again regardless (register 2, which starts the calibration).
// *sent tells whether anything went out.
static esp_err_t msi001_set(struct sdr_source* s, uint8_t reg, uint32_t val, bool force, bool* sent) {
    if (sent != NULL) *sent = false;
    const uint32_t word = ((val & 0xfffff) << 4) | (reg & 0x0f);
    const uint8_t  r    = reg & 0x0f;
    if (!force && (s->msi001_valid & (1u << r)) && s->msi001_reg[r] == word) return ESP_OK;
    esp_err_t err = rspdx_msi001_write(s, reg, val);
    if (err == ESP_OK && sent != NULL) *sent = true;
    return err;
}

esp_err_t rspdx_tune(struct sdr_source* s, uint32_t channel_hz) {
    const plan_row_t* row = plan_row(channel_hz);
    if (row == NULL) return ESP_ERR_INVALID_ARG;

    uint32_t lo     = channel_hz - s->out_rate / 4;
    int64_t  offset = 0;
    if (row->mode == MSI001_MODE_AM && row->upconvert && !row->if1_low) offset = 120000000LL;
    int64_t flo = (int64_t)lo + offset - (int64_t)row->if1_low * 24000000LL;
    if (flo <= 0) return ESP_ERR_INVALID_ARG;

    // The crystal's error, in the convention the rest of the driver takes ppm in: the value is
    // added to the frequency programmed (esp_rtl_sdr does the same for the RTL2832's tuner), and
    // radio.c's driver_ppm() hands over the opposite of the user's "Freq. corr.". Correcting the
    // PLL is what moves the received signal onto the dial; the ADC clock's error is a fraction of
    // a hertz at 2.304 MS/s and the chain would not see it.
    if (s->ppm != 0) flo += flo * s->ppm / 1000000;
    if (flo <= 0) return ESP_ERR_INVALID_ARG;

    uint32_t reg0 = 0, reg2 = 0, reg3 = 0, reg5 = 0;
    if (row->mode == MSI001_MODE_AM) {
        reg0 |= MSI001_MODE_AM | ((uint32_t)row->upconvert << 5) | ((uint32_t)row->am_port << 7);
    } else {
        reg0 |= row->mode;
    }
    reg0 |= 1u << 6;   // RF synthesizer on
    reg0 |= 3u << 8;   // zero IF
    reg0 |= 4u << 10;  // 5 MHz IF filter
    uint32_t xsel = row->if1_low ? (uint32_t)(7 - row->if1_low) : 2;  // 24 MHz crystal
    reg0 |= xsel << 13;

    uint64_t fvco = (uint64_t)flo * row->lo_div;
    uint64_t n    = fvco / 96000000ULL;
    if (n > 0x3f) return ESP_ERR_INVALID_ARG;

    uint64_t thresh = 96000000ULL / row->lo_div;
    uint64_t frac   = (fvco % 96000000ULL) / row->lo_div;
    uint64_t a = thresh, b = frac;
    while (b) {
        uint64_t c = a % b;
        a = b;
        b = c;
    }
    uint64_t g = a ? a : 1;
    thresh /= g;
    frac /= g;
    uint64_t scale = (thresh + 4094) / 4095;
    thresh         = (thresh + scale / 2) / scale;
    frac           = (frac + scale / 2) / scale;
    if (frac >= thresh) {
        n++;
        frac = 0;
    }

    uint64_t rfvco = (96000000ULL * (n * thresh * 4096ULL + frac * 4096ULL)) / (thresh * 4096ULL * row->lo_div);
    int64_t  afc   = ((int64_t)flo - (int64_t)rfvco) * (int64_t)(thresh * 4096ULL * row->lo_div) / 96000000LL;
    reg3           = (uint32_t)(afc & 4095);
    reg5           = (uint32_t)(thresh & 0xfff) | (0x28u << 12);
    reg2           = (uint32_t)(frac & 0xfff) | ((uint32_t)(n & 0x3f) << 12);

    // Wake the tuner, then frequency, filter and synthesizer. Register 2 starts the calibration, so
    // it goes last and follows any change of 0, 3 or 5; a word the tuner already holds is not sent
    // again (libmirisdr-6 soft.c, mirisdr_tune_send, and reg.c mirisdr_tuner_write). A step inside
    // one band is then two writes, not seven.
    const bool asleep = !(s->msi001_valid & 1u) || s->msi001_reg[0] == 0;  // 0 is the standby word
    bool       synth = false, sent = false;
    esp_err_t  err;
    if (asleep) {
        // Waking: register 0 first, so the synthesizer runs before register 2 starts its band search.
        if ((err = msi001_set(s, 0, reg0, true, &sent)) != ESP_OK) return err;
        synth = true;
    }
    if ((err = msi001_set(s, 14, 0, false, &sent)) != ESP_OK) return err;
    if ((err = msi001_set(s, 6, 0x20001, false, &sent)) != ESP_OK) return err;
    if ((err = msi001_set(s, 3, reg3, false, &sent)) != ESP_OK) return err;
    synth |= sent;
    if ((err = msi001_set(s, 0, reg0, false, &sent)) != ESP_OK) return err;
    synth |= sent;
    if ((err = msi001_set(s, 5, reg5, false, &sent)) != ESP_OK) return err;
    synth |= sent;
    if ((err = msi001_set(s, 2, reg2, synth, &sent)) != ESP_OK) return err;
    if (sent) vTaskDelay(pdMS_TO_TICKS(2));  // the calibration that register 2 started
    if ((err = msi001_set(s, 1, gain_word(s->gain_idx), false, NULL)) != ESP_OK) return err;
    if ((err = fe_send(s, row->expander)) != ESP_OK) return err;

    // A step inside one band is the common case (and LSB/USB step in 10 Hz): log it at debug level,
    // since a line on the console costs more than the two USB writes it reports. A new band or a new
    // ppm value is worth a line of its own.
    if (s->tune_row_khz == row->low_khz && s->tune_ppm == s->ppm) {
        ESP_LOGD(TAG, "tuned %.6f MHz: ppm %+d, flo %.4f MHz, reg2=%05x reg3=%03x", channel_hz / 1e6,
                 (int)s->ppm, flo / 1e6, (unsigned)reg2, (unsigned)reg3);
    } else {
        ESP_LOGI(TAG, "tuned %.3f MHz: row %u kHz, mode %u, div %u, ppm %+d, flo %.4f MHz, reg0=%05x reg2=%05x reg3=%03x reg5=%05x exp=%04x ant %c",
                 channel_hz / 1e6, (unsigned)row->low_khz, row->mode, row->lo_div, (int)s->ppm, flo / 1e6,
                 (unsigned)reg0, (unsigned)reg2, (unsigned)reg3, (unsigned)reg5, row->expander,
                 'A' + s->antenna);
    }
    s->tune_row_khz = row->low_khz;
    s->tune_ppm     = s->ppm;
    g_rspdx_tune_row_khz = row->low_khz;
    g_rspdx_tune_flo_khz = (uint32_t)(flo / 1000);
    g_rspdx_tune_reg0    = reg0;
    g_rspdx_tune_exp     = s->fe_dir;
    return ESP_OK;
}

esp_err_t rspdx_set_gain(struct sdr_source* s, int idx) {
    s->gain_idx = idx;
    return rspdx_msi001_write(s, 1, gain_word(idx));
}

// Antenna port. The switch sits on the front-end expander, after the tuner, so a port change is
// the same word again with other A2/A3 bits: no retune, no disturbance of the band filter or the
// MSi001's calibration. Before the first tune there is no plan word to keep, so only the choice
// is stored and rspdx_tune() writes it.
esp_err_t rspdx_set_antenna(struct sdr_source* s, int antenna) {
    if (antenna < SDR_ANTENNA_A || antenna > SDR_ANTENNA_C) return ESP_ERR_INVALID_ARG;
    s->antenna = antenna;
    if (s->fe_word == 0) return ESP_OK;
    esp_err_t err = fe_send(s, s->fe_word);
    if (err == ESP_OK) ESP_LOGI(TAG, "antenna %c", 'A' + antenna);
    return err;
}
