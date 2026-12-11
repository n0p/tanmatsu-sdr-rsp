// SPDX-License-Identifier: AGPL-3.0-only
// Minimal USB host transport for the SDRplay RSPdx R2 (Mirics MSi2500 bridge).
//
// Only what the native driver needs: install the host, open the receiver, vendor control
// transfers, the bulk stream and close.
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "usb/usb_host.h"

// Bulk transfers the transport keeps in flight (16 kB each). sdr_flush() uses the count to know
// how many transfers still carry samples from before the flush.
#define RSPDX_USB_BULK_URBS 8

typedef struct {
    usb_host_client_handle_t client;
    usb_device_handle_t      dev;
    TaskHandle_t             event_task;
    TaskHandle_t             host_task;
    SemaphoreHandle_t        ctrl_sem;
    usb_transfer_t*          ctrl;
    volatile esp_err_t       ctrl_status;
    volatile uint16_t        ctrl_len;
    volatile bool            ctrl_busy;
    volatile bool            stop;
    bool                     host_installed;
    bool                     client_registered;
    uint16_t                 vid;
    uint16_t                 pid;
    uint8_t                  stream_ep;

    // Bulk stream (endpoint 0x81, alternate setting 3)
    usb_transfer_t*          bulk[RSPDX_USB_BULK_URBS];
    int                      bulk_count;
    void (*bulk_cb)(const uint8_t* data, size_t len, void* ctx);
    void*                    bulk_ctx;
    volatile bool            bulk_run;
    SemaphoreHandle_t        bulk_done;
} rspdx_usb_t;

esp_err_t rspdx_usb_install(rspdx_usb_t* usb);
// Enumerates and opens the first device with this VID/PID. Does not need the device present.
esp_err_t rspdx_usb_find(rspdx_usb_t* usb, uint16_t vid, uint16_t pid);
// Closes the current device but keeps the host/client alive.
void rspdx_usb_close_device(rspdx_usb_t* usb);
// Waits up to timeout_ms for the device to appear again after a firmware reboot.
esp_err_t rspdx_usb_wait(rspdx_usb_t* usb, uint16_t vid, uint16_t pid, uint32_t timeout_ms);
// Synchronous vendor control transfer. `out` for OUT data, `in` for IN data.
esp_err_t rspdx_usb_control(rspdx_usb_t* usb, uint8_t bm_request_type, uint8_t request,
                            uint16_t value, uint16_t index, const void* out, void* in,
                            uint16_t length, uint32_t timeout_ms);
// Bulk stream on endpoint 0x81. alt 3 selects BULK; the callback runs from the USB event task.
esp_err_t rspdx_usb_stream_start(rspdx_usb_t* usb, uint8_t alt,
                                 void (*cb)(const uint8_t* data, size_t len, void* ctx), void* ctx);
void rspdx_usb_stream_stop(rspdx_usb_t* usb);
void rspdx_usb_uninstall(rspdx_usb_t* usb);
