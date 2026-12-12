/*
 * SPDX-License-Identifier: MIT
 *
 * TinyUSB custom Vendor Bulk class driver (MI_00) + CDC-ACM bridge (MI_01).
 */

#include "wch_linke_usb.h"

#include <string.h>
#include "esp_log.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "tinyusb.h"
#include "tusb.h"
#include "tusb_cdc_acm.h"
#include "device/usbd_pvt.h"
#include "usb_descriptors.h"

static const char *TAG = "WCH_USB";

// Aligned buffers for the 4 WCH-LinkE Vendor Bulk endpoints
CFG_TUSB_MEM_SECTION CFG_TUSB_MEM_ALIGN static uint8_t s_ep1_rx_buf[WCHLINK_EP_MPS];
CFG_TUSB_MEM_SECTION CFG_TUSB_MEM_ALIGN static uint8_t s_ep1_tx_buf[WCHLINK_EP_MPS];
CFG_TUSB_MEM_SECTION CFG_TUSB_MEM_ALIGN static uint8_t s_ep2_rx_buf[WCHLINK_EP_MPS];
CFG_TUSB_MEM_SECTION CFG_TUSB_MEM_ALIGN static uint8_t s_ep2_tx_buf[WCHLINK_EP_MPS];

// Class driver state (mutated inside tud_task context)
static uint8_t  s_rhport = 0;
static volatile bool s_mounted = false;
static volatile bool s_cmd_rx_paused = false;
static volatile bool s_data_rx_paused = false;
static volatile uint16_t s_cmd_tx_len = 0;
static volatile uint16_t s_data_tx_len = 0;
static volatile uint32_t s_usb_reset_gen = 0;
static volatile wch_usb_stats_t s_stats = { 0 };

// Synchronization with worker task
static QueueHandle_t     s_cmd_rx_queue    = NULL; // Holds 8 x 64B commands (EP 0x01 never stays stuck un-armed)
static SemaphoreHandle_t s_cmd_tx_done_sem = NULL;
static SemaphoreHandle_t s_data_tx_done_sem = NULL;
static QueueHandle_t     s_data_rx_queue   = NULL; // Holds 72 x 64B = 4608B (> full 4KB pack)

static wch_cdc_rx_cb_t          s_cdc_rx_cb = NULL;
static wch_cdc_line_coding_cb_t s_cdc_line_coding_cb = NULL;

//--------------------------------------------------------------------+
// Deferred helpers executed safely inside TinyUSB task context
// IMPORTANT: Never call ESP_LOG*, vprintf, or blocking UART APIs here!
//--------------------------------------------------------------------+
static void defer_arm_cmd_rx(void *param) {
    (void)param;
    if (s_mounted && !usbd_edpt_busy(s_rhport, EP_WCHLINK_CMD_OUT)) {
        if (uxQueueSpacesAvailable(s_cmd_rx_queue) > 0) {
            s_cmd_rx_paused = false;
            usbd_edpt_xfer(s_rhport, EP_WCHLINK_CMD_OUT, s_ep1_rx_buf, WCHLINK_EP_MPS, false);
        }
    }
}

static void defer_arm_data_rx(void *param) {
    (void)param;
    if (s_mounted && s_data_rx_paused && !usbd_edpt_busy(s_rhport, EP_WCHLINK_DATA_OUT)) {
        if (uxQueueSpacesAvailable(s_data_rx_queue) > 0) {
            s_data_rx_paused = false;
            usbd_edpt_xfer(s_rhport, EP_WCHLINK_DATA_OUT, s_ep2_rx_buf, WCHLINK_EP_MPS, false);
        }
    }
}

static void defer_send_cmd_tx(void *param) {
    (void)param;
    if (!s_mounted) {
        xSemaphoreGive(s_cmd_tx_done_sem);
        return;
    }
    if (usbd_edpt_busy(s_rhport, EP_WCHLINK_CMD_IN)) {
        // Host abandoned reading previous reply on EP 0x81; never violate TinyUSB TU_ASSERT
        s_stats.cmd_tx_busy_drop++;
        xSemaphoreGive(s_cmd_tx_done_sem);
        return;
    }
    if (!usbd_edpt_xfer(s_rhport, EP_WCHLINK_CMD_IN, s_ep1_tx_buf, s_cmd_tx_len, false)) {
        xSemaphoreGive(s_cmd_tx_done_sem);
    }
}

static void defer_send_data_tx(void *param) {
    (void)param;
    if (!s_mounted) {
        xSemaphoreGive(s_data_tx_done_sem);
        return;
    }
    if (usbd_edpt_busy(s_rhport, EP_WCHLINK_DATA_IN)) {
        xSemaphoreGive(s_data_tx_done_sem);
        return;
    }
    if (!usbd_edpt_xfer(s_rhport, EP_WCHLINK_DATA_IN, s_ep2_tx_buf, s_data_tx_len, false)) {
        xSemaphoreGive(s_data_tx_done_sem);
    }
}

//--------------------------------------------------------------------+
// Custom TinyUSB Class Driver for WCH-LinkE Vendor Bulk (Interface 0)
//--------------------------------------------------------------------+
static void wch_drv_init(void) {
    s_mounted = false;
    s_cmd_rx_paused = false;
    s_data_rx_paused = false;
}

static bool wch_drv_deinit(void) {
    s_mounted = false;
    return true;
}

static void wch_drv_reset(uint8_t rhport) {
    (void)rhport;
    s_usb_reset_gen++;
    s_stats.reset_cnt++;
    s_mounted = false;
    s_cmd_rx_paused = false;
    s_data_rx_paused = false;

    if (s_cmd_rx_queue) {
        xQueueReset(s_cmd_rx_queue);
    }
    if (s_data_rx_queue) {
        xQueueReset(s_data_rx_queue);
    }
    if (s_cmd_tx_done_sem) {
        xSemaphoreGive(s_cmd_tx_done_sem);
    }
    if (s_data_tx_done_sem) {
        xSemaphoreGive(s_data_tx_done_sem);
    }
}

static uint16_t wch_drv_open(uint8_t rhport, tusb_desc_interface_t const *desc_intf, uint16_t max_len) {
    if (desc_intf->bInterfaceClass != TUSB_CLASS_VENDOR_SPECIFIC ||
        desc_intf->bInterfaceSubClass != 0x80 ||
        desc_intf->bInterfaceProtocol != 0x55) {
        return 0;
    }

    uint16_t drv_len = sizeof(tusb_desc_interface_t);
    uint8_t const *p_desc = tu_desc_next(desc_intf);
    int opened = 0;

    for (uint8_t i = 0; i < desc_intf->bNumEndpoints; i++) {
        if (drv_len + sizeof(tusb_desc_endpoint_t) > max_len) {
            return 0;
        }
        tusb_desc_endpoint_t const *desc_ep = (tusb_desc_endpoint_t const *)p_desc;
        if (desc_ep->bDescriptorType != TUSB_DESC_ENDPOINT) {
            return 0;
        }
        if (!usbd_edpt_open(rhport, desc_ep)) {
            return 0;
        }
        drv_len += desc_ep->bLength;
        p_desc = tu_desc_next(p_desc);
        opened++;
    }

    if (opened != 4) {
        return 0;
    }

    s_rhport = rhport;
    s_mounted = true;
    s_cmd_rx_paused = false;
    s_data_rx_paused = false;
    s_stats.open_cnt++;

    if (s_cmd_rx_queue) {
        xQueueReset(s_cmd_rx_queue);
    }
    if (s_data_rx_queue) {
        xQueueReset(s_data_rx_queue);
    }

    // Arm both OUT endpoints immediately
    usbd_edpt_xfer(rhport, EP_WCHLINK_CMD_OUT,  s_ep1_rx_buf, WCHLINK_EP_MPS, false);
    usbd_edpt_xfer(rhport, EP_WCHLINK_DATA_OUT, s_ep2_rx_buf, WCHLINK_EP_MPS, false);

    return drv_len;
}

static bool wch_drv_control_xfer_cb(uint8_t rhport, uint8_t stage, tusb_control_request_t const *request) {
    // Handle CLEAR_FEATURE(ENDPOINT_HALT) from Windows WCHLinkW64.SYS pipe resets
    if (stage == CONTROL_STAGE_SETUP &&
        request->bmRequestType_bit.type == TUSB_REQ_TYPE_STANDARD &&
        request->bmRequestType_bit.recipient == TUSB_REQ_RCPT_ENDPOINT &&
        request->bRequest == TUSB_REQ_CLEAR_FEATURE &&
        request->wValue == TUSB_REQ_FEATURE_EDPT_HALT) {
        uint8_t ep = (uint8_t)(request->wIndex & 0xFFU);
        if (ep == EP_WCHLINK_CMD_OUT && s_mounted && !usbd_edpt_busy(rhport, EP_WCHLINK_CMD_OUT)) {
            s_cmd_rx_paused = false;
            usbd_edpt_xfer(rhport, EP_WCHLINK_CMD_OUT, s_ep1_rx_buf, WCHLINK_EP_MPS, false);
        } else if (ep == EP_WCHLINK_DATA_OUT && s_mounted && !usbd_edpt_busy(rhport, EP_WCHLINK_DATA_OUT)) {
            s_data_rx_paused = false;
            usbd_edpt_xfer(rhport, EP_WCHLINK_DATA_OUT, s_ep2_rx_buf, WCHLINK_EP_MPS, false);
        } else if (ep == EP_WCHLINK_CMD_IN) {
            if (s_cmd_tx_done_sem) xSemaphoreGive(s_cmd_tx_done_sem);
        } else if (ep == EP_WCHLINK_DATA_IN) {
            if (s_data_tx_done_sem) xSemaphoreGive(s_data_tx_done_sem);
        }
        return true;
    }
    return false;
}

static bool wch_drv_xfer_cb(uint8_t rhport, uint8_t ep_addr, xfer_result_t result, uint32_t xferred_bytes) {
    if (ep_addr == EP_WCHLINK_CMD_OUT) {
        if (result == XFER_RESULT_SUCCESS && xferred_bytes > 0 && xferred_bytes <= WCHLINK_EP_MPS) {
            wch_usb_pkt_t pkt;
            pkt.len = (uint16_t)xferred_bytes;
            memcpy(pkt.data, s_ep1_rx_buf, xferred_bytes);
            if (xQueueSend(s_cmd_rx_queue, &pkt, 0) == pdTRUE) {
                s_stats.cmd_rx_cnt++;
            }
        }
        if (s_mounted) {
            if (uxQueueSpacesAvailable(s_cmd_rx_queue) > 0) {
                usbd_edpt_xfer(rhport, EP_WCHLINK_CMD_OUT, s_ep1_rx_buf, WCHLINK_EP_MPS, false);
            } else {
                s_cmd_rx_paused = true;
            }
        }
        return true;
    }

    if (ep_addr == EP_WCHLINK_CMD_IN) {
        s_stats.cmd_tx_cnt++;
        xSemaphoreGive(s_cmd_tx_done_sem);
        return true;
    }

    if (ep_addr == EP_WCHLINK_DATA_OUT) {
        if (result == XFER_RESULT_SUCCESS && xferred_bytes > 0 && xferred_bytes <= WCHLINK_EP_MPS) {
            wch_usb_pkt_t pkt;
            pkt.len = (uint16_t)xferred_bytes;
            memcpy(pkt.data, s_ep2_rx_buf, xferred_bytes);
            if (xQueueSend(s_data_rx_queue, &pkt, 0) == pdTRUE) {
                s_stats.data_rx_cnt++;
            }
        }
        if (s_mounted) {
            if (uxQueueSpacesAvailable(s_data_rx_queue) > 0) {
                usbd_edpt_xfer(rhport, EP_WCHLINK_DATA_OUT, s_ep2_rx_buf, WCHLINK_EP_MPS, false);
            } else {
                s_data_rx_paused = true;
            }
        }
        return true;
    }

    if (ep_addr == EP_WCHLINK_DATA_IN) {
        s_stats.data_tx_cnt++;
        xSemaphoreGive(s_data_tx_done_sem);
        return true;
    }

    return true;
}

static const usbd_class_driver_t s_wchlink_class_driver = {
    .name            = "WCH_LINKE",
    .init            = wch_drv_init,
    .deinit          = wch_drv_deinit,
    .reset           = wch_drv_reset,
    .open            = wch_drv_open,
    .control_xfer_cb = wch_drv_control_xfer_cb,
    .xfer_cb         = wch_drv_xfer_cb,
    .xfer_isr        = NULL,
    .sof             = NULL,
};

usbd_class_driver_t const *usbd_app_driver_get_cb(uint8_t *driver_count) {
    *driver_count = 1;
    return &s_wchlink_class_driver;
}

//--------------------------------------------------------------------+
// CDC-ACM callbacks (MI_01 Virtual Serial Port) - NON-BLOCKING ONLY!
//--------------------------------------------------------------------+
static void cdc_rx_callback(int itf, cdcacm_event_t *event) {
    (void)event;
    uint8_t buf[64];
    size_t rx_size = 0;
    while (tinyusb_cdcacm_read((tinyusb_cdcacm_itf_t)itf, buf, sizeof(buf), &rx_size) == ESP_OK && rx_size > 0) {
        s_stats.cdc_rx_cnt += (uint32_t)rx_size;
        if (s_cdc_rx_cb) {
            s_cdc_rx_cb(buf, rx_size);
        }
    }
}

static void cdc_line_coding_callback(int itf, cdcacm_event_t *event) {
    (void)itf;
    s_stats.cdc_lc_cnt++;
    if (s_cdc_line_coding_cb && event && event->line_coding_changed_data.p_line_coding) {
        const cdc_line_coding_t *lc = event->line_coding_changed_data.p_line_coding;
        s_cdc_line_coding_cb(lc->bit_rate, lc->stop_bits, lc->parity, lc->data_bits);
    }
}

//--------------------------------------------------------------------+
// Public API
//--------------------------------------------------------------------+
esp_err_t wch_linke_usb_init(wch_cdc_rx_cb_t cdc_rx_cb, wch_cdc_line_coding_cb_t line_coding_cb) {
    s_cdc_rx_cb = cdc_rx_cb;
    s_cdc_line_coding_cb = line_coding_cb;

    s_cmd_rx_queue     = xQueueCreate(8, sizeof(wch_usb_pkt_t));
    s_cmd_tx_done_sem  = xSemaphoreCreateBinary();
    s_data_tx_done_sem = xSemaphoreCreateBinary();
    s_data_rx_queue    = xQueueCreate(72, sizeof(wch_usb_pkt_t));
    if (!s_cmd_rx_queue || !s_cmd_tx_done_sem || !s_data_tx_done_sem || !s_data_rx_queue) {
        return ESP_ERR_NO_MEM;
    }

    usb_descriptors_init();

    int str_cnt = 0;
    const char **str_desc = usb_descriptors_get_strings(&str_cnt);

    const tinyusb_config_t tusb_cfg = {
        .device_descriptor        = usb_descriptors_get_device(),
        .string_descriptor        = str_desc,
        .string_descriptor_count  = str_cnt,
        .external_phy             = false,
        .configuration_descriptor = usb_descriptors_get_config(),
    };

    esp_err_t err = tinyusb_driver_install(&tusb_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "tinyusb_driver_install failed: %s", esp_err_to_name(err));
        return err;
    }

    const tinyusb_config_cdcacm_t acm_cfg = {
        .usb_dev                      = TINYUSB_USBDEV_0,
        .cdc_port                     = TINYUSB_CDC_ACM_0,
        .callback_rx                  = cdc_rx_callback,
        .callback_line_coding_changed = cdc_line_coding_callback,
    };
    err = tusb_cdc_acm_init(&acm_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "tusb_cdc_acm_init failed: %s", esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "TinyUSB WCH-LinkE composite device initialized (1A86:8010, Slave mode)");
    return ESP_OK;
}

bool wch_linke_usb_is_mounted(void) {
    return s_mounted;
}

void wch_linke_usb_get_stats(wch_usb_stats_t *out) {
    if (out) {
        out->open_cnt         = s_stats.open_cnt;
        out->reset_cnt        = s_stats.reset_cnt;
        out->cmd_rx_cnt       = s_stats.cmd_rx_cnt;
        out->cmd_tx_cnt       = s_stats.cmd_tx_cnt;
        out->cmd_tx_busy_drop = s_stats.cmd_tx_busy_drop;
        out->data_rx_cnt      = s_stats.data_rx_cnt;
        out->data_tx_cnt      = s_stats.data_tx_cnt;
        out->cdc_rx_cnt       = s_stats.cdc_rx_cnt;
        out->cdc_lc_cnt       = s_stats.cdc_lc_cnt;
    }
}

bool wch_linke_usb_recv_cmd(wch_usb_pkt_t *pkt_out, TickType_t timeout_ticks) {
    if (!pkt_out || !s_cmd_rx_queue) {
        return false;
    }
    if (xQueueReceive(s_cmd_rx_queue, pkt_out, timeout_ticks) != pdTRUE) {
        return false;
    }
    if (s_cmd_rx_paused) {
        usbd_defer_func(defer_arm_cmd_rx, NULL, false);
    }
    return true;
}

void wch_linke_usb_release_cmd_rx(void) {
    // EP 0x01 is already auto-rearmed in wch_drv_xfer_cb; only nudge if paused
    if (s_mounted && s_cmd_rx_paused) {
        usbd_defer_func(defer_arm_cmd_rx, NULL, false);
    }
}

bool wch_linke_usb_send_cmd_resp(const uint8_t *data, size_t len, uint32_t timeout_ms) {
    if (!data || len == 0 || len > WCHLINK_EP_MPS || !s_mounted) {
        return false;
    }
    uint32_t gen = s_usb_reset_gen;
    (void)xSemaphoreTake(s_cmd_tx_done_sem, 0); // Clear stale signal
    memcpy(s_ep1_tx_buf, data, len);
    s_cmd_tx_len = (uint16_t)len;
    usbd_defer_func(defer_send_cmd_tx, NULL, false);

    if (xSemaphoreTake(s_cmd_tx_done_sem, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
        return false;
    }
    return (s_usb_reset_gen == gen) && s_mounted;
}

bool wch_linke_usb_recv_data(wch_usb_pkt_t *pkt_out, TickType_t timeout_ticks) {
    if (!pkt_out || !s_data_rx_queue) {
        return false;
    }
    if (xQueueReceive(s_data_rx_queue, pkt_out, timeout_ticks) != pdTRUE) {
        return false;
    }
    if (s_data_rx_paused) {
        usbd_defer_func(defer_arm_data_rx, NULL, false);
    }
    return true;
}

void wch_linke_usb_flush_data_rx(void) {
    if (!s_data_rx_queue) {
        return;
    }
    xQueueReset(s_data_rx_queue);
    if (s_data_rx_paused) {
        usbd_defer_func(defer_arm_data_rx, NULL, false);
    }
}

bool wch_linke_usb_send_data(const uint8_t *data, size_t len, uint32_t timeout_ms) {
    if (!data || len == 0 || !s_mounted) {
        return false;
    }
    uint32_t gen = s_usb_reset_gen;
    size_t sent = 0;

    while (sent < len) {
        if (!s_mounted || s_usb_reset_gen != gen) {
            return false;
        }
        size_t chunk = len - sent;
        if (chunk > WCHLINK_EP_MPS) {
            chunk = WCHLINK_EP_MPS;
        }
        (void)xSemaphoreTake(s_data_tx_done_sem, 0);
        memcpy(s_ep2_tx_buf, data + sent, chunk);
        s_data_tx_len = (uint16_t)chunk;
        usbd_defer_func(defer_send_data_tx, NULL, false);

        if (xSemaphoreTake(s_data_tx_done_sem, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
            return false;
        }
        if (s_usb_reset_gen != gen || !s_mounted) {
            return false;
        }
        sent += chunk;
    }
    return true;
}

void wch_linke_usb_cdc_write(const uint8_t *data, size_t len) {
    if (!data || len == 0 || !tud_mounted()) {
        return;
    }
    if (tud_cdc_n_write_available(TINYUSB_CDC_ACM_0) == 0) {
        return;
    }
    tinyusb_cdcacm_write_queue(TINYUSB_CDC_ACM_0, data, len);
    tinyusb_cdcacm_write_flush(TINYUSB_CDC_ACM_0, 0);
}
