/*
 * SPDX-License-Identifier: MIT
 *
 * USB descriptors emulating a WCH-LinkE composite probe (VID 0x1A86, PID 0x8010).
 */

#include "usb_descriptors.h"

#include <stdio.h>
#include <string.h>
#include "esp_mac.h"

//--------------------------------------------------------------------+
// Device Descriptor (USB 2.01 for BOS / MS OS 2.0 WinUSB auto-bind)
//--------------------------------------------------------------------+
static const tusb_desc_device_t s_desc_device = {
    .bLength            = sizeof(tusb_desc_device_t),
    .bDescriptorType    = TUSB_DESC_DEVICE,
    .bcdUSB             = 0x0201,
    .bDeviceClass       = TUSB_CLASS_MISC,
    .bDeviceSubClass    = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol    = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0    = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor           = WCHLINK_USB_VID,
    .idProduct          = WCHLINK_USB_PID,
    .bcdDevice          = WCHLINK_USB_BCD_DEVICE,
    .iManufacturer      = 0x01,
    .iProduct           = 0x02,
    .iSerialNumber      = 0x03,
    .bNumConfigurations = 0x01,
};

//--------------------------------------------------------------------+
// Configuration Descriptor
//   MI_00: Interface 0 - Vendor Bulk (0xFF/0x80/0x55) with 4 endpoints:
//          0x01 OUT, 0x81 IN, 0x02 OUT, 0x82 IN (all 64B Bulk)
//   MI_01: Interface 1+2 - CDC-ACM Virtual Serial Port (UART / SDI Print)
//--------------------------------------------------------------------+
#define WCHLINK_ITF_DESC_LEN (9 + 4 * 7)
#define CONFIG_TOTAL_LEN     (TUD_CONFIG_DESC_LEN + WCHLINK_ITF_DESC_LEN + TUD_CDC_DESC_LEN)

static const uint8_t s_desc_configuration[] = {
    // Config descriptor: config #1, 3 interfaces, string idx 0, 100 mA
    TUD_CONFIG_DESCRIPTOR(1, ITF_NUM_TOTAL, 0, CONFIG_TOTAL_LEN, 0x00, 100),

    // Interface 0: WCH-LinkRV Vendor Bulk (4 endpoints)
    9, TUSB_DESC_INTERFACE, ITF_NUM_WCHLINK, 0, 4,
    TUSB_CLASS_VENDOR_SPECIFIC, 0x80, 0x55, 4,

    // EP 0x01 Bulk OUT (Command OUT)
    7, TUSB_DESC_ENDPOINT, EP_WCHLINK_CMD_OUT, TUSB_XFER_BULK, U16_TO_U8S_LE(WCHLINK_EP_MPS), 0,
    // EP 0x81 Bulk IN  (Command IN)
    7, TUSB_DESC_ENDPOINT, EP_WCHLINK_CMD_IN,  TUSB_XFER_BULK, U16_TO_U8S_LE(WCHLINK_EP_MPS), 0,
    // EP 0x02 Bulk OUT (Data OUT)
    7, TUSB_DESC_ENDPOINT, EP_WCHLINK_DATA_OUT, TUSB_XFER_BULK, U16_TO_U8S_LE(WCHLINK_EP_MPS), 0,
    // EP 0x82 Bulk IN  (Data IN)
    7, TUSB_DESC_ENDPOINT, EP_WCHLINK_DATA_IN,  TUSB_XFER_BULK, U16_TO_U8S_LE(WCHLINK_EP_MPS), 0,

    // Interface 1 & 2: CDC-ACM Virtual COM Port (includes IAD)
    TUD_CDC_DESCRIPTOR(ITF_NUM_CDC, 5, EP_CDC_NOTIF, 8, EP_CDC_OUT, EP_CDC_IN, WCHLINK_EP_MPS),
};

_Static_assert(sizeof(s_desc_configuration) == CONFIG_TOTAL_LEN, "Config descriptor length mismatch");

//--------------------------------------------------------------------+
// String Descriptors
//--------------------------------------------------------------------+
static char s_serial_str[16] = "ESP32S3WCH01";
static const char s_lang_id[2] = { 0x09, 0x04 }; // English (US)

static const char *s_string_desc[] = {
    s_lang_id,          // 0: Supported language
    "wch.cn",           // 1: Manufacturer
    "WCH-Link",         // 2: Product (matches probe-rs / wlink / OpenOCD expectations)
    s_serial_str,       // 3: Serial Number (populated from ESP32-S3 MAC)
    "WCH-LinkRV",       // 4: Interface 0 (MI_00)
    "WCH-Link Serial",  // 5: Interface 1 (MI_01)
};

void usb_descriptors_init(void) {
    uint8_t mac[6] = { 0 };
    if (esp_read_mac(mac, ESP_MAC_WIFI_STA) == ESP_OK) {
        snprintf(s_serial_str, sizeof(s_serial_str), "%02X%02X%02X%02X%02X%02X",
                 mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    }
}

const tusb_desc_device_t *usb_descriptors_get_device(void) {
    return &s_desc_device;
}

const uint8_t *usb_descriptors_get_config(void) {
    return s_desc_configuration;
}

const char **usb_descriptors_get_strings(int *count_out) {
    if (count_out) {
        *count_out = (int)(sizeof(s_string_desc) / sizeof(s_string_desc[0]));
    }
    return s_string_desc;
}

//--------------------------------------------------------------------+
// BOS + MS OS 2.0 Descriptors (Auto-binds WinUSB on MI_00 on clean Windows;
// WCH's official wchlinkwdm.inf still takes priority if installed)
//--------------------------------------------------------------------+
#define BOS_TOTAL_LEN     (TUD_BOS_DESC_LEN + TUD_BOS_MICROSOFT_OS_DESC_LEN)
#define MS_OS_20_DESC_LEN 0xB2

static const uint8_t s_desc_bos[] = {
    TUD_BOS_DESCRIPTOR(BOS_TOTAL_LEN, 1),
    TUD_BOS_MS_OS_20_DESCRIPTOR(MS_OS_20_DESC_LEN, VENDOR_REQUEST_MICROSOFT),
};

static const uint8_t s_desc_ms_os_20[] = {
    // Set header: length (10), type (0x0000), Win 8.1+ (0x06030000), total length
    U16_TO_U8S_LE(0x000A), U16_TO_U8S_LE(MS_OS_20_SET_HEADER_DESCRIPTOR),
    U32_TO_U8S_LE(0x06030000), U16_TO_U8S_LE(MS_OS_20_DESC_LEN),

    // Configuration subset header: length (8), type (0x0001), config idx 0, reserved, total length
    U16_TO_U8S_LE(0x0008), U16_TO_U8S_LE(MS_OS_20_SUBSET_HEADER_CONFIGURATION),
    0, 0, U16_TO_U8S_LE(MS_OS_20_DESC_LEN - 0x0A),

    // Function subset header: length (8), type (0x0002), first interface = ITF_NUM_WCHLINK (0)
    U16_TO_U8S_LE(0x0008), U16_TO_U8S_LE(MS_OS_20_SUBSET_HEADER_FUNCTION),
    ITF_NUM_WCHLINK, 0, U16_TO_U8S_LE(MS_OS_20_DESC_LEN - 0x0A - 0x08),

    // MS OS 2.0 Compatible ID descriptor: WINUSB
    U16_TO_U8S_LE(0x0014), U16_TO_U8S_LE(MS_OS_20_FEATURE_COMPATBLE_ID),
    'W', 'I', 'N', 'U', 'S', 'B', 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,

    // MS OS 2.0 Registry property descriptor: DeviceInterfaceGUIDs (REG_MULTI_SZ)
    // Value: "{CDB3B5AD-293B-4663-AA36-1AAE46463776}\0\0"
    U16_TO_U8S_LE(0x0084), U16_TO_U8S_LE(MS_OS_20_FEATURE_REG_PROPERTY),
    U16_TO_U8S_LE(0x0007), // REG_MULTI_SZ
    U16_TO_U8S_LE(0x002A), // Property name length = 42 bytes
    'D', 0, 'e', 0, 'v', 0, 'i', 0, 'c', 0, 'e', 0, 'I', 0, 'n', 0,
    't', 0, 'e', 0, 'r', 0, 'f', 0, 'a', 0, 'c', 0, 'e', 0, 'G', 0,
    'U', 0, 'I', 0, 'D', 0, 's', 0, 0, 0,
    U16_TO_U8S_LE(0x0050), // Property data length = 80 bytes
    '{', 0, 'C', 0, 'D', 0, 'B', 0, '3', 0, 'B', 0, '5', 0, 'A', 0,
    'D', 0, '-', 0, '2', 0, '9', 0, '3', 0, 'B', 0, '-', 0, '4', 0,
    '6', 0, '6', 0, '3', 0, '-', 0, 'A', 0, 'A', 0, '3', 0, '6', 0,
    '-', 0, '1', 0, 'A', 0, 'A', 0, 'E', 0, '4', 0, '6', 0, '4', 0,
    '6', 0, '3', 0, '7', 0, '7', 0, '6', 0, '}', 0, 0, 0, 0, 0,
};

_Static_assert(sizeof(s_desc_ms_os_20) == MS_OS_20_DESC_LEN, "MS OS 2.0 descriptor length mismatch");

uint8_t const *tud_descriptor_bos_cb(void) {
    return s_desc_bos;
}

bool tud_vendor_control_xfer_cb(uint8_t rhport, uint8_t stage, tusb_control_request_t const *request) {
    if (stage != CONTROL_STAGE_SETUP) {
        return true;
    }
    if (request->bRequest == VENDOR_REQUEST_MICROSOFT && request->wIndex == 7) {
        return tud_control_xfer(rhport, request, (void *)(uintptr_t)s_desc_ms_os_20, MS_OS_20_DESC_LEN);
    }
    return false;
}
