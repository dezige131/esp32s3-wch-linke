/*
 * SPDX-License-Identifier: MIT
 *
 * USB device, configuration, string, and MS OS 2.0 descriptors for WCH-LinkE.
 */

#pragma once

#include <stdint.h>
#include "tusb.h"

#ifdef __cplusplus
extern "C" {
#endif

// WCH-LinkE (RISC-V mode) USB IDs
#define WCHLINK_USB_VID         0x1A86
#define WCHLINK_USB_PID         0x8010
#define WCHLINK_USB_BCD_DEVICE  0x0222 // Matches fw 2.22 (v3.6 / v42)

// Interfaces
enum {
    ITF_NUM_WCHLINK = 0, // MI_00: Vendor Bulk (Cmd + Data)
    ITF_NUM_CDC     = 1, // MI_01: CDC-ACM Control
    ITF_NUM_CDC_DATA= 2, //        CDC-ACM Data
    ITF_NUM_TOTAL   = 3,
};

// Endpoints (uses 5 IN endpoints total including EP0 -> exact fit for ESP32-S3 OTG_NUM_IN_EPS=5)
#define EP_WCHLINK_CMD_OUT  0x01
#define EP_WCHLINK_CMD_IN   0x81
#define EP_WCHLINK_DATA_OUT 0x02
#define EP_WCHLINK_DATA_IN  0x82
#define EP_CDC_NOTIF        0x83
#define EP_CDC_OUT          0x04
#define EP_CDC_IN           0x84

#define WCHLINK_EP_MPS      64

// MS OS 2.0 vendor request code
#define VENDOR_REQUEST_MICROSOFT 0x20

void usb_descriptors_init(void);
const tusb_desc_device_t *usb_descriptors_get_device(void);
const uint8_t            *usb_descriptors_get_config(void);
const char              **usb_descriptors_get_strings(int *count_out);

#ifdef __cplusplus
}
#endif
