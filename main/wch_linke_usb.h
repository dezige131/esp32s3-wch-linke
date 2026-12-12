/*
 * SPDX-License-Identifier: MIT
 *
 * TinyUSB custom Vendor Bulk class driver + CDC-ACM interface for WCH-LinkE.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint16_t len;
    uint8_t  data[64];
} wch_usb_pkt_t;

typedef struct {
    uint32_t open_cnt;
    uint32_t reset_cnt;
    uint32_t cmd_rx_cnt;
    uint32_t cmd_tx_cnt;
    uint32_t cmd_tx_busy_drop;
    uint32_t data_rx_cnt;
    uint32_t data_tx_cnt;
    uint32_t cdc_rx_cnt;
    uint32_t cdc_lc_cnt;
} wch_usb_stats_t;

typedef void (*wch_cdc_rx_cb_t)(const uint8_t *data, size_t len);
typedef void (*wch_cdc_line_coding_cb_t)(uint32_t baudrate, uint8_t stop_bits, uint8_t parity, uint8_t data_bits);

esp_err_t wch_linke_usb_init(wch_cdc_rx_cb_t cdc_rx_cb, wch_cdc_line_coding_cb_t line_coding_cb);
bool      wch_linke_usb_is_mounted(void);
void      wch_linke_usb_get_stats(wch_usb_stats_t *out);

// Command channel (EP 0x01 OUT / 0x81 IN) - exact USB packet boundaries
bool wch_linke_usb_recv_cmd(wch_usb_pkt_t *pkt_out, TickType_t timeout_ticks);
void wch_linke_usb_release_cmd_rx(void);
bool wch_linke_usb_send_cmd_resp(const uint8_t *data, size_t len, uint32_t timeout_ms);

// Data channel (EP 0x02 OUT / 0x82 IN) - raw binary stream in <= 64B packets
bool wch_linke_usb_recv_data(wch_usb_pkt_t *pkt_out, TickType_t timeout_ticks);
void wch_linke_usb_flush_data_rx(void);
bool wch_linke_usb_send_data(const uint8_t *data, size_t len, uint32_t timeout_ms);

// CDC virtual serial channel (MI_01) - UART1 bridge & SDI print output
void wch_linke_usb_cdc_write(const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif
