// SPDX-License-Identifier: AGPL-3.0-only
// USB host transport for the RSPdx R2. See rspdx_usb.h.

#include "rspdx_usb.h"

#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "usb/usb_helpers.h"

static const char TAG[] = "rspdx_usb";

#define CTRL_BUF_BYTES (4096 + sizeof(usb_setup_packet_t))
#define BULK_BYTES     16384
#define BULK_URBS      RSPDX_USB_BULK_URBS

static void bulk_cb(usb_transfer_t* xfer) {
    rspdx_usb_t* usb = xfer->context;
    if (xfer->status == USB_TRANSFER_STATUS_COMPLETED && xfer->actual_num_bytes > 0 && usb->bulk_cb != NULL) {
        usb->bulk_cb(xfer->data_buffer, (size_t)xfer->actual_num_bytes, usb->bulk_ctx);
    }
    if (usb->bulk_run) {
        xfer->num_bytes = BULK_BYTES;
        if (usb_host_transfer_submit(xfer) == ESP_OK) return;
    }
    if (usb->bulk_done != NULL) xSemaphoreGive(usb->bulk_done);
}

static void ctrl_cb(usb_transfer_t* xfer) {
    rspdx_usb_t* usb = xfer->context;
    usb->ctrl_status = (xfer->status == USB_TRANSFER_STATUS_COMPLETED) ? ESP_OK : ESP_FAIL;
    usb->ctrl_len    = (xfer->actual_num_bytes > (int)sizeof(usb_setup_packet_t))
                           ? (uint16_t)(xfer->actual_num_bytes - sizeof(usb_setup_packet_t))
                           : 0;
    usb->ctrl_busy   = false;
    xSemaphoreGive(usb->ctrl_sem);
}

static void client_event_cb(const usb_host_client_event_msg_t* msg, void* arg) {
    (void)arg;
    if (msg->event == USB_HOST_CLIENT_EVENT_NEW_DEV) {
        ESP_LOGI(TAG, "NEW_DEV addr %u", msg->new_dev.address);
    } else if (msg->event == USB_HOST_CLIENT_EVENT_DEV_GONE) {
        ESP_LOGW(TAG, "DEV_GONE");
    }
}

// Both tasks sleep until the host library has something for them; rspdx_usb_uninstall() wakes
// them with the unblock calls. (They used to wake every 10 ms to look at the stop flag.)
static void host_lib_task(void* arg) {
    rspdx_usb_t* usb = arg;
    while (!usb->stop) {
        uint32_t flags = 0;
        (void)usb_host_lib_handle_events(portMAX_DELAY, &flags);
    }
    usb->host_task = NULL;
    vTaskDelete(NULL);
}

static void event_task(void* arg) {
    rspdx_usb_t* usb = arg;
    while (!usb->stop) (void)usb_host_client_handle_events(usb->client, portMAX_DELAY);
    usb->event_task = NULL;
    vTaskDelete(NULL);
}

esp_err_t rspdx_usb_install(rspdx_usb_t* usb) {
    if (usb == NULL) return ESP_ERR_INVALID_ARG;
    memset(usb, 0, sizeof(*usb));
    usb->ctrl_sem = xSemaphoreCreateBinary();
    if (usb->ctrl_sem == NULL) return ESP_ERR_NO_MEM;

    usb_host_config_t host = {
        .intr_flags          = ESP_INTR_FLAG_LEVEL1,
        .root_port_unpowered = false,
    };
    esp_err_t err = usb_host_install(&host);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "usb_host_install: %s", esp_err_to_name(err));
        goto fail;
    }
    usb->host_installed = true;
    ESP_LOGI(TAG, "usb_host_install ok (root port powered at install)");
    /* root_port_unpowered=false: the host library already powered the port.
     * Calling usb_host_lib_set_root_port_power(true) here returns
     * ESP_ERR_INVALID_STATE on this IDF version. */

    if (xTaskCreatePinnedToCore(host_lib_task, "rspdx_usb_lib", 4096, usb, 9, &usb->host_task, 0) != pdPASS) {
        err = ESP_ERR_NO_MEM;
        goto fail;
    }

    usb_host_client_config_t cc = {
        .is_synchronous    = false,
        .max_num_event_msg = 8,
        .async =
            {
                .client_event_callback = client_event_cb,
                .callback_arg          = usb,
            },
    };
    err = usb_host_client_register(&cc, &usb->client);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "client_register: %s", esp_err_to_name(err));
        goto fail;
    }
    usb->client_registered = true;

    if (xTaskCreatePinnedToCore(event_task, "rspdx_usb", 8192, usb, 9, &usb->event_task, 0) != pdPASS) {
        err = ESP_ERR_NO_MEM;
        goto fail;
    }

    err = usb_host_transfer_alloc(CTRL_BUF_BYTES, 0, &usb->ctrl);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "transfer_alloc: %s", esp_err_to_name(err));
        goto fail;
    }
    usb->ctrl->callback = ctrl_cb;
    usb->ctrl->context  = usb;
    return ESP_OK;

fail:
    rspdx_usb_uninstall(usb);
    return err;
}

void rspdx_usb_close_device(rspdx_usb_t* usb) {
    if (usb == NULL || usb->dev == NULL) return;
    (void)usb_host_interface_release(usb->client, usb->dev, 0);
    (void)usb_host_device_close(usb->client, usb->dev);
    usb->dev = NULL;
}

esp_err_t rspdx_usb_find(rspdx_usb_t* usb, uint16_t vid, uint16_t pid) {
    if (usb == NULL || !usb->client_registered) return ESP_ERR_INVALID_STATE;
    rspdx_usb_close_device(usb);

    uint8_t addrs[16];
    int     count = 0;
    esp_err_t err = usb_host_device_addr_list_fill(sizeof(addrs), addrs, &count);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "addr_list_fill: %s", esp_err_to_name(err));
        return err;
    }

    static int     last_count = -1;
    static int64_t last_log_us;
    const int64_t  now_us = esp_timer_get_time();
    const bool     log_devs = (count != last_count) || (now_us - last_log_us > 5000000);
    if (log_devs) {
        ESP_LOGI(TAG, "USB addresses: %d", count);
        last_count = count;
        last_log_us = now_us;
    }
    /* Do not power-cycle the root port here: usb_host_lib_set_root_port_power(false)
     * trips assert(hub_root_stop, ret == ESP_OK) in IDF 6.0.2 when the host is idle. */

    for (int i = 0; i < count; i++) {
        usb_device_handle_t dev = NULL;
        if (usb_host_device_open(usb->client, addrs[i], &dev) != ESP_OK) continue;
        const usb_device_desc_t* desc = NULL;
        if (log_devs && usb_host_get_device_descriptor(dev, &desc) == ESP_OK && desc != NULL) {
            ESP_LOGI(TAG, "  addr %u: %04x:%04x bcd %04x", addrs[i], desc->idVendor, desc->idProduct, desc->bcdDevice);
        }
        if (usb_host_get_device_descriptor(dev, &desc) == ESP_OK && desc != NULL &&
            desc->idVendor == vid && desc->idProduct == pid) {
            err = usb_host_interface_claim(usb->client, dev, 0, 0);
            if (err != ESP_OK) {
                ESP_LOGW(TAG, "interface claim: %s", esp_err_to_name(err));
                (void)usb_host_device_close(usb->client, dev);
                continue;
            }
            usb->dev = dev;
            usb->vid = vid;
            usb->pid = pid;
            ESP_LOGI(TAG, "found %04x:%04x at address %u", vid, pid, addrs[i]);
            return ESP_OK;
        }
        (void)usb_host_device_close(usb->client, dev);
    }
    return ESP_ERR_NOT_FOUND;
}

esp_err_t rspdx_usb_wait(rspdx_usb_t* usb, uint16_t vid, uint16_t pid, uint32_t timeout_ms) {
    const TickType_t start = xTaskGetTickCount();
    for (;;) {
        rspdx_usb_close_device(usb);
        vTaskDelay(pdMS_TO_TICKS(100));
        if (rspdx_usb_find(usb, vid, pid) == ESP_OK) return ESP_OK;
        if ((xTaskGetTickCount() - start) * portTICK_PERIOD_MS >= timeout_ms) return ESP_ERR_TIMEOUT;
    }
}

esp_err_t rspdx_usb_control(rspdx_usb_t* usb, uint8_t bm_request_type, uint8_t request,
                            uint16_t value, uint16_t index, const void* out, void* in,
                            uint16_t length, uint32_t timeout_ms) {
    if (usb == NULL || usb->dev == NULL || usb->ctrl == NULL) return ESP_ERR_INVALID_STATE;
    if (usb->ctrl_busy) return ESP_ERR_INVALID_STATE;
    if (length > CTRL_BUF_BYTES - sizeof(usb_setup_packet_t)) return ESP_ERR_INVALID_ARG;

    usb_transfer_t*          xfer  = usb->ctrl;
    usb_setup_packet_t*      setup = (usb_setup_packet_t*)xfer->data_buffer;
    setup->bmRequestType = bm_request_type;
    setup->bRequest      = request;
    setup->wValue        = value;
    setup->wIndex        = index;
    setup->wLength       = length;
    if ((bm_request_type & USB_BM_REQUEST_TYPE_DIR_IN) == 0 && length > 0 && out != NULL) {
        memcpy(xfer->data_buffer + sizeof(usb_setup_packet_t), out, length);
    }
    xfer->num_bytes       = sizeof(usb_setup_packet_t) + length;
    xfer->device_handle   = usb->dev;
    xfer->bEndpointAddress = 0;
    xfer->timeout_ms      = timeout_ms;

    usb->ctrl_status = ESP_FAIL;
    usb->ctrl_len    = 0;
    usb->ctrl_busy   = true;
    (void)xSemaphoreTake(usb->ctrl_sem, 0);

    esp_err_t err = usb_host_transfer_submit_control(usb->client, xfer);
    if (err != ESP_OK) {
        usb->ctrl_busy = false;
        return err;
    }
    if (xSemaphoreTake(usb->ctrl_sem, pdMS_TO_TICKS(timeout_ms + 250)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    if (usb->ctrl_status != ESP_OK) return ESP_FAIL;
    if ((bm_request_type & USB_BM_REQUEST_TYPE_DIR_IN) != 0 && length > 0 && in != NULL) {
        uint16_t got = usb->ctrl_len < length ? usb->ctrl_len : length;
        memcpy(in, xfer->data_buffer + sizeof(usb_setup_packet_t), got);
        if (got < length) memset((uint8_t*)in + got, 0, length - got);
    }
    return ESP_OK;
}

esp_err_t rspdx_usb_stream_start(rspdx_usb_t* usb, uint8_t alt,
                                 void (*cb)(const uint8_t* data, size_t len, void* ctx), void* ctx) {
    if (usb == NULL || usb->dev == NULL || cb == NULL) return ESP_ERR_INVALID_STATE;
    if (usb->bulk_run) return ESP_OK;
    if (usb->bulk_count > 0) return ESP_ERR_INVALID_STATE;  // a previous stop could not drain

    const usb_config_desc_t* cfg = NULL;
    if (usb_host_get_active_config_descriptor(usb->dev, &cfg) == ESP_OK && cfg != NULL) {
        for (uint8_t a = 0; a < 6; a++) {
            int off = 0;
            const usb_intf_desc_t* intf = usb_parse_interface_descriptor(cfg, 0, a, &off);
            if (intf == NULL) continue;
            ESP_LOGI(TAG, "intf 0 alt %u: %u endpoints", a, intf->bNumEndpoints);
            for (int i = 0; i < intf->bNumEndpoints; i++) {
                int eoff = 0;
                const usb_ep_desc_t* ep = usb_parse_endpoint_descriptor_by_index(intf, i, cfg->wTotalLength, &eoff);
                if (ep != NULL) {
                    ESP_LOGI(TAG, "  ep 0x%02x attr 0x%02x mps %u", ep->bEndpointAddress, ep->bmAttributes,
                             ep->wMaxPacketSize);
                }
            }
        }
        int off = 0;
        const usb_intf_desc_t* intf = usb_parse_interface_descriptor(cfg, 0, alt, &off);
        if (intf != NULL) {
            int eoff = 0;
            const usb_ep_desc_t* ep = usb_parse_endpoint_descriptor_by_index(intf, 0, cfg->wTotalLength, &eoff);
            if (ep != NULL) usb->stream_ep = ep->bEndpointAddress;
        }
    }
    if (usb->stream_ep == 0) usb->stream_ep = 0x81;

    (void)usb_host_interface_release(usb->client, usb->dev, 0);
    esp_err_t err = usb_host_interface_claim(usb->client, usb->dev, 0, alt);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "claim alt %u: %s", alt, esp_err_to_name(err));
        return err;
    }
    /* The espressif/usb host component claims the interface but does not send
     * SET_INTERFACE; without it the device stays at alt 0 and EP1 never exists. */
    err = rspdx_usb_control(usb, 0x01, 0x0B, alt, 0, NULL, NULL, 0, 1000);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SET_INTERFACE alt %u: %s", alt, esp_err_to_name(err));
        return err;
    }

    usb->bulk_cb  = cb;
    usb->bulk_ctx = ctx;
    usb->bulk_done = xSemaphoreCreateCounting(BULK_URBS, 0);
    if (usb->bulk_done == NULL) return ESP_ERR_NO_MEM;
    usb->bulk_run = true;
    usb->bulk_count = 0;

    for (int i = 0; i < BULK_URBS; i++) {
        usb_transfer_t* x = NULL;
        const int isoc_packets = (alt == 1) ? 3 : (alt == 2) ? 1 : (alt == 4) ? 2 : 0;
        err = usb_host_transfer_alloc(BULK_BYTES, isoc_packets, &x);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "transfer_alloc(%d, %d): %s", BULK_BYTES, isoc_packets, esp_err_to_name(err));
            break;
        }
        x->device_handle    = usb->dev;
        x->bEndpointAddress = usb->stream_ep;
        x->num_bytes        = BULK_BYTES;
        x->callback         = bulk_cb;
        x->context          = usb;
        x->timeout_ms       = 0;
        err = usb_host_transfer_submit(x);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "transfer_submit(alt %u, %d bytes): %s", alt, BULK_BYTES, esp_err_to_name(err));
            usb_host_transfer_free(x);
            break;
        }
        usb->bulk[i] = x;
        usb->bulk_count++;
    }

    if (err != ESP_OK || usb->bulk_count == 0) {
        ESP_LOGE(TAG, "bulk start: %s", esp_err_to_name(err));
        usb->bulk_run = false;
        (void)usb_host_endpoint_halt(usb->dev, usb->stream_ep);
        vTaskDelay(pdMS_TO_TICKS(50));
        (void)usb_host_endpoint_clear(usb->dev, usb->stream_ep);
        for (int i = 0; i < usb->bulk_count; i++) usb_host_transfer_free(usb->bulk[i]);
        usb->bulk_count = 0;
        vSemaphoreDelete(usb->bulk_done);
        usb->bulk_done = NULL;
        return err != ESP_OK ? err : ESP_FAIL;
    }
    ESP_LOGI(TAG, "bulk stream on alt %u: %d x %d bytes", alt, usb->bulk_count, BULK_BYTES);
    return ESP_OK;
}

void rspdx_usb_stream_stop(rspdx_usb_t* usb) {
    if (usb == NULL || !usb->bulk_run) return;
    usb->bulk_run = false;
    if (usb->dev != NULL) {
        (void)usb_host_endpoint_halt(usb->dev, usb->stream_ep);
    }
    bool drained = true;
    for (int i = 0; i < usb->bulk_count; i++) {
        if (xSemaphoreTake(usb->bulk_done, pdMS_TO_TICKS(250)) != pdTRUE) drained = false;
    }
    if (usb->dev != NULL) (void)usb_host_endpoint_clear(usb->dev, usb->stream_ep);
    if (drained) {
        for (int i = 0; i < usb->bulk_count; i++) {
            if (usb->bulk[i] != NULL) usb_host_transfer_free(usb->bulk[i]);
            usb->bulk[i] = NULL;
        }
        usb->bulk_count = 0;
        if (usb->bulk_done != NULL) {
            vSemaphoreDelete(usb->bulk_done);
            usb->bulk_done = NULL;
        }
    } else {
        // Callbacks may still arrive: keep the semaphore and the transfers alive rather than
        // freeing objects the USB stack still owns. The stream cannot restart until they drain.
        ESP_LOGE(TAG, "bulk transfers still in flight; stream left stopped with %d allocated", usb->bulk_count);
    }
}

void rspdx_usb_uninstall(rspdx_usb_t* usb) {
    if (usb == NULL) return;
    rspdx_usb_stream_stop(usb);
    usb->stop = true;
    if (usb->event_task != NULL && usb->client_registered) (void)usb_host_client_unblock(usb->client);
    if (usb->host_task != NULL && usb->host_installed) (void)usb_host_lib_unblock();
    if (usb->event_task != NULL || usb->host_task != NULL) {
        for (int i = 0; i < 50 && (usb->event_task != NULL || usb->host_task != NULL); i++) vTaskDelay(pdMS_TO_TICKS(10));
    }
    rspdx_usb_close_device(usb);
    if (usb->ctrl != NULL) {
        usb_host_transfer_free(usb->ctrl);
        usb->ctrl = NULL;
    }
    if (usb->client_registered) {
        usb_host_client_deregister(usb->client);
        usb->client_registered = false;
    }
    if (usb->host_installed) {
        usb_host_uninstall();
        usb->host_installed = false;
    }
    if (usb->ctrl_sem != NULL) {
        vSemaphoreDelete(usb->ctrl_sem);
        usb->ctrl_sem = NULL;
    }
}
