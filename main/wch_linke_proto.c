/*
 * SPDX-License-Identifier: MIT
 *
 * WCH-LinkE USB bulk command & programming protocol handler (RISC-V mode).
 * Compatible with MounRiver Studio / WCH OpenOCD, wlink, minichlink, and probe-rs.
 */

#include "wch_linke_proto.h"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include "ch32v20x_registers.h"
#include "esp_log.h"
#if CONFIG_WCHLINK_DIAG_ENABLE
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#endif
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "rvswd_ch32v20x.h"
#include "wch_linke_usb.h"

static const char *TAG = "WCH_PROTO";

// Reported as WCH-LinkE fw 2.22 (v3.6 / v42), variant 0x12 (LinkE), mode 0x00 (RISC-V)
#define PROBE_FW_MAJOR 0x02
#define PROBE_FW_MINOR 0x16
#define PROBE_VARIANT  0x12
#define PROBE_MODE_RV  0x00

typedef enum {
    DATA_MODE_IDLE = 0,
    DATA_MODE_STUB,          // Receiving & discarding host RAM flash stub on EP 0x02
    DATA_MODE_FLASH_WRITE,   // Receiving 4096B (or last aligned 256B) packs on EP 0x02
    DATA_MODE_DRAIN_PADDING, // Draining trailing OpenOCD 0xFF padding up to 4096B
    DATA_MODE_NONFULL_PAGE,  // Receiving < 256B partial write from OpenOCD (cmd 0x0A)
} data_mode_t;

static rvswd_handle_t    *s_rvswd = NULL;
static ch32_target_info_t s_target = { 0 };
static volatile bool      s_sdi_print_enabled = false;

static data_mode_t s_data_mode = DATA_MODE_IDLE;
static uint32_t    s_write_region_addr = CH32V20X_CODE_FLASH_BASE;
static uint32_t    s_write_region_len  = 0;
static uint32_t    s_flash_cur_addr    = CH32V20X_CODE_FLASH_BASE;
static uint32_t    s_flash_remaining   = 0;
static bool        s_flash_verify      = true;

static uint32_t    s_read_region_addr  = CH32V20X_CODE_FLASH_BASE;
static uint32_t    s_read_region_len   = 0;

static uint32_t    s_nf_addr = 0;
static uint32_t    s_nf_len  = 0;

static uint8_t     s_pack_buf[4096];
static uint32_t    s_pack_pos = 0;

// Cached last DMI transaction for DMI_OP_NOP (0x00)
static uint8_t  s_last_dmi_addr = 0;
static uint32_t s_last_dmi_data = 0;

static inline uint32_t read_be32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8)  | ((uint32_t)p[3]);
}

static inline void write_be32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)(v);
}

static uint32_t normalize_flash_addr(uint32_t addr) {
    // CH32V203 aliases 0x00000000 -> 0x08000000, but FLASH controller requires physical 0x08000000+
    if (addr < CH32V20X_CODE_FLASH_BASE) {
        return CH32V20X_CODE_FLASH_BASE + addr;
    }
    return addr;
}

static void log_hex_frame(const char *dir, const uint8_t *buf, size_t len) {
#if CONFIG_LOG_MAXIMUM_LEVEL >= ESP_LOG_DEBUG
    char hex[64];
    size_t n = (len > 16) ? 16 : len;
    int pos = 0;
    for (size_t i = 0; i < n && pos < (int)sizeof(hex) - 4; i++) {
        pos += snprintf(&hex[pos], sizeof(hex) - (size_t)pos, "%02x ", buf[i]);
    }
    ESP_LOGD(TAG, "%s[%u]: %s%s", dir, (unsigned)len, hex, (len > 16) ? "..." : "");
#else
    (void)dir;
    (void)buf;
    (void)len;
#endif
}

static void send_std_reply(uint8_t cmd, const uint8_t *payload, uint8_t len) {
    uint8_t resp[64];
    if (len > 60) {
        len = 60;
    }
    resp[0] = 0x82;
    resp[1] = cmd;
    resp[2] = len;
    if (len > 0 && payload) {
        memcpy(&resp[3], payload, len);
    }
    if (cmd != 0x08 && cmd != 0xFE) {
        log_hex_frame("TX", resp, (size_t)(3 + len));
    }
    wch_linke_usb_send_cmd_resp(resp, (size_t)(3 + len), 2000);
}

static void send_err_reply(uint8_t reason, uint8_t code) {
    uint8_t resp[4] = { 0x81, reason, 0x01, code };
    log_hex_frame("TX_ERR", resp, sizeof(resp));
    wch_linke_usb_send_cmd_resp(resp, sizeof(resp), 2000);
}

static bool force_erase_target(bool use_nrst) {
    ESP_LOGW(TAG, "Special erase requested (use_nrst=%d)", use_nrst);
    for (int attempt = 0; attempt < 5; attempt++) {
        if (use_nrst && s_rvswd->nrst != GPIO_NUM_NC) {
            rvswd_set_nrst(s_rvswd, RVSWD_NRST_LOW);
            vTaskDelay(pdMS_TO_TICKS(5));
            rvswd_reset(s_rvswd);
            rvswd_write(s_rvswd, CH32_DM_SHDWCFGR, CH32_CFGR_KEY | CH32_CFGR_OUTEN);
            rvswd_write(s_rvswd, CH32_DM_CFGR,     CH32_CFGR_KEY | CH32_CFGR_OUTEN);
            rvswd_write(s_rvswd, CH32_DM_DMCONTROL, 0x80000001UL);
            rvswd_set_nrst(s_rvswd, RVSWD_NRST_FLOATING);
            vTaskDelay(pdMS_TO_TICKS(5));
        } else {
            rvswd_reset(s_rvswd);
            rvswd_write(s_rvswd, CH32_DM_SHDWCFGR, CH32_CFGR_KEY | CH32_CFGR_OUTEN);
            rvswd_write(s_rvswd, CH32_DM_CFGR,     CH32_CFGR_KEY | CH32_CFGR_OUTEN);
            rvswd_write(s_rvswd, CH32_DM_DMCONTROL, 0x80000003UL);
            vTaskDelay(pdMS_TO_TICKS(5));
            rvswd_write(s_rvswd, CH32_DM_DMCONTROL, 0x80000001UL);
        }
        if (ch32v20x_halt_microprocessor(s_rvswd) == RVSWD_OK) {
            if (ch32v20x_mass_erase(s_rvswd)) {
                ESP_LOGI(TAG, "Special erase succeeded");
                return true;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    ESP_LOGE(TAG, "Special erase failed");
    return false;
}

static void handle_cmd_control_0d(const uint8_t *payload, uint8_t plen) {
    if (plen == 0) {
        send_err_reply(0x55, 0x01);
        return;
    }
    uint8_t sub = payload[0];

    switch (sub) {
        case 0x01: { // GetProbeInfo
            s_sdi_print_enabled = false;
            s_data_mode = DATA_MODE_IDLE;
            wch_linke_usb_flush_data_rx();
            const uint8_t info[4] = { PROBE_FW_MAJOR, PROBE_FW_MINOR, PROBE_VARIANT, PROBE_MODE_RV };
            send_std_reply(0x0D, info, 4);
            break;
        }
        case 0x02: { // AttachChip
            s_sdi_print_enabled = false;
            s_data_mode = DATA_MODE_IDLE;
            wch_linke_usb_flush_data_rx();
            if (ch32v20x_attach(s_rvswd, &s_target) == RVSWD_OK) {
                uint8_t out[5];
                out[0] = s_target.family;
                write_be32(&out[1], s_target.chip_id);
                send_std_reply(0x0D, out, 5);
            } else {
                s_target.attached = false;
                send_err_reply(0x55, 0x01);
            }
            break;
        }
        case 0x03: { // RedetectChip (unlock flash keys without touching clocks)
            if (s_target.attached) {
                ch32v20x_write_memory_word(s_rvswd, CH32V20X_FLASH_KEYR,     CH32V20X_FLASH_KEY1);
                ch32v20x_write_memory_word(s_rvswd, CH32V20X_FLASH_KEYR,     CH32V20X_FLASH_KEY2);
                ch32v20x_write_memory_word(s_rvswd, CH32V20X_FLASH_MODEKEYR, CH32V20X_FLASH_KEY1);
                ch32v20x_write_memory_word(s_rvswd, CH32V20X_FLASH_MODEKEYR, CH32V20X_FLASH_KEY2);
            }
            send_std_reply(0x0D, &sub, 1);
            break;
        }
        case 0x04: { // GetRomRamSplit
            uint8_t mode = 0;
            if (s_target.attached) {
                ch32v20x_get_ram_rom_mode(s_rvswd, &mode);
            }
            send_std_reply(0x0D, &mode, 1);
            break;
        }
        case 0x05: { // SetRomRamSplit (accept)
            uint8_t ok = (plen >= 2) ? payload[1] : 0;
            send_std_reply(0x0D, &ok, 1);
            break;
        }
        case 0x08:   // EraseCodeFlash by RST pin
        case 0x0F: { // EraseCodeFlash by PowerOff
            bool ok = force_erase_target(sub == 0x08);
            uint8_t status = ok ? 0x0F : 0x00;
            send_std_reply(0x0D, &status, 1);
            break;
        }
        case 0x09: // 3V3 ON
        case 0x0A: // 3V3 OFF
        case 0x0B: // 5V ON
        case 0x0C: // 5V OFF
            send_std_reply(0x0D, &sub, 1);
            break;

        case 0x0E: { // wlink SetRSTPin: [0x0e, 0x13/0x14/0x15]
            uint8_t rst_op = (plen >= 2) ? payload[1] : 0x15;
            if (rst_op == 0x13)      rvswd_set_nrst(s_rvswd, RVSWD_NRST_LOW);
            else if (rst_op == 0x14) rvswd_set_nrst(s_rvswd, RVSWD_NRST_HIGH);
            else                     rvswd_set_nrst(s_rvswd, RVSWD_NRST_FLOATING);
            uint8_t ok = 0x00;
            send_std_reply(0x0D, &ok, 1);
            break;
        }
        case 0x13: // OpenOCD RstOut LOW
            rvswd_set_nrst(s_rvswd, RVSWD_NRST_LOW);
            { uint8_t ok = 0x00; send_std_reply(0x0D, &ok, 1); }
            break;
        case 0x14: // OpenOCD RstOut HIGH
            rvswd_set_nrst(s_rvswd, RVSWD_NRST_HIGH);
            { uint8_t ok = 0x00; send_std_reply(0x0D, &ok, 1); }
            break;
        case 0x15: // OpenOCD RstOut FLOATING
            rvswd_set_nrst(s_rvswd, RVSWD_NRST_FLOATING);
            { uint8_t ok = 0x00; send_std_reply(0x0D, &ok, 1); }
            break;

        case 0xEE: { // SDI print enable/disable & wire mode
            uint8_t flag = (plen >= 2) ? payload[1] : 0x01;
            if (flag == 0x00) {
                // Enable SDI print: resume target if halted so target firmware can print
                if (s_target.attached) {
                    rvswd_write(s_rvswd, CH32_DM_DATA0, 0);
                    ch32v20x_resume_microprocessor(s_rvswd);
                }
                s_sdi_print_enabled = true;
                ESP_LOGI(TAG, "SDI print enabled");
            } else if (flag == 0x01) {
                s_sdi_print_enabled = false;
                ESP_LOGI(TAG, "SDI print disabled");
            }
            uint8_t ok = 0x00;
            send_std_reply(0x0D, &ok, 1);
            break;
        }
        case 0xFF: { // DetachChip / OptEnd
            s_sdi_print_enabled = false;
            s_data_mode = DATA_MODE_IDLE;
            wch_linke_usb_flush_data_rx();
            ch32v20x_detach(s_rvswd);
            s_target.attached = false;
            send_std_reply(0x0D, &sub, 1);
            break;
        }
        default: {
            ESP_LOGD(TAG, "Unhandled 0x0D subcmd 0x%02x", sub);
            send_std_reply(0x0D, &sub, 1);
            break;
        }
    }
}

static void handle_cmd_dmi_08(const uint8_t *payload, uint8_t plen) {
    if (plen < 6) {
        send_err_reply(0x55, 0x01);
        return;
    }
    uint8_t  addr = payload[0] & 0x7F;
    uint32_t data = read_be32(&payload[1]);
    uint8_t  op   = payload[5];
    uint8_t  status = 0; // 0 = success, 2 = failed, 3 = busy

    if (!s_rvswd->bus_active) {
        rvswd_acquire(s_rvswd);
    }

    if (op == 0) { // NOP: return cached previous DMI result
        addr = s_last_dmi_addr;
        data = s_last_dmi_data;
        status = 0;
    } else if (op == 1) { // READ
        rvswd_result_t r = RVSWD_FAIL;
        for (int i = 0; i < 3; i++) {
            r = rvswd_read(s_rvswd, addr, &data);
            if (r == RVSWD_OK) break;
        }
        status = (r == RVSWD_OK) ? 0 : 2;
        s_last_dmi_addr = addr;
        s_last_dmi_data = data;
    } else if (op == 2) { // WRITE
        rvswd_result_t r = rvswd_write(s_rvswd, addr, data);
        status = (r == RVSWD_OK) ? 0 : 2;
        s_last_dmi_addr = addr;
        s_last_dmi_data = data;
    } else {
        status = 2;
    }

    uint8_t out[6];
    out[0] = addr;
    write_be32(&out[1], data);
    out[5] = status;
    send_std_reply(0x08, out, 6);
}

static void handle_cmd_config_06(const uint8_t *payload, uint8_t plen) {
    if (plen == 0) {
        send_err_reply(0x55, 0x01);
        return;
    }
    uint8_t sub = payload[0];
    switch (sub) {
        case 0x01: { // CheckReadProtect -> 0x01 protected, 0x02 unprotected
            bool is_prot = false;
            ch32v20x_is_read_protected(s_rvswd, &is_prot);
            uint8_t flag = is_prot ? 0x01 : 0x02;
            send_std_reply(0x06, &flag, 1);
            break;
        }
        case 0x04: { // CheckWriteProtect -> 0x11 protected, 0x00 unprotected
            bool is_prot = false;
            ch32v20x_is_write_protected(s_rvswd, &is_prot);
            uint8_t flag = is_prot ? 0x11 : 0x00;
            send_std_reply(0x06, &flag, 1);
            break;
        }
        case 0x02:   // Unprotect (optionally with [user, d0, d1, wrp0..3])
        case 0x03: { // Protect
            uint8_t rdpr = (sub == 0x02) ? 0xA5 : 0x00;
            uint8_t user = 0xFF, d0 = 0xFF, d1 = 0xFF;
            uint8_t w0 = 0xFF, w1 = 0xFF, w2 = 0xFF, w3 = 0xFF;
            if (plen >= 8) {
                user = payload[1];
                d0   = payload[2];
                d1   = payload[3];
                w0   = payload[4];
                w1   = payload[5];
                w2   = payload[6];
                w3   = payload[7];
            } else {
                // Preserve current USER/DATA/WRPR when not specified
                uint32_t ob[4] = { 0 };
                if (ch32v20x_read_option_bytes_raw(s_rvswd, ob)) {
                    user = (uint8_t)((ob[0] >> 16) & 0xFF);
                    d0   = (uint8_t)((ob[1] >> 0)  & 0xFF);
                    d1   = (uint8_t)((ob[1] >> 16) & 0xFF);
                    if (sub == 0x03) {
                        w0 = (uint8_t)((ob[2] >> 0)  & 0xFF);
                        w1 = (uint8_t)((ob[2] >> 16) & 0xFF);
                        w2 = (uint8_t)((ob[3] >> 0)  & 0xFF);
                        w3 = (uint8_t)((ob[3] >> 16) & 0xFF);
                    }
                }
            }
            if (ch32v20x_write_option_bytes(s_rvswd, rdpr, user, d0, d1, w0, w1, w2, w3)) {
                send_std_reply(0x06, &sub, 1);
            } else {
                send_err_reply(0x55, 0x02);
            }
            break;
        }
        default:
            send_std_reply(0x06, &sub, 1);
            break;
    }
}

static void handle_cmd_chip_info_11(void) {
    // Raw 20-byte reply (NO 0x82 frame header!) per real WCH-LinkE protocol:
    // [0..1]  = 0xFF 0xFF
    // [2..3]  = flash_size_kb (BE16)
    // [4..7]  = UID0 (BE32)
    // [8..11] = UID1 (BE32)
    // [12..15]= UID2 (BE32)
    // [16..19]= chip_id (BE32)
    uint8_t raw[20];
    raw[0] = 0xFF;
    raw[1] = 0xFF;
    raw[2] = (uint8_t)(s_target.flash_size_kb >> 8);
    raw[3] = (uint8_t)(s_target.flash_size_kb & 0xFF);
    write_be32(&raw[4],  s_target.uid[0]);
    write_be32(&raw[8],  s_target.uid[1]);
    write_be32(&raw[12], s_target.uid[2]);
    write_be32(&raw[16], s_target.chip_id);
    log_hex_frame("TX_RAW20", raw, sizeof(raw));
    wch_linke_usb_send_cmd_resp(raw, sizeof(raw), 2000);
}

static void handle_cmd_program_02(const uint8_t *payload, uint8_t plen, bool *cmd_rx_released) {
    if (plen == 0) {
        send_err_reply(0x55, 0x01);
        return;
    }
    uint8_t sub = payload[0];

    switch (sub) {
        case 0x01: { // EraseFlash (full chip mass erase)
            ESP_LOGI(TAG, "Mass erasing target flash...");
            ch32v20x_halt_microprocessor(s_rvswd);
            if (ch32v20x_mass_erase(s_rvswd)) {
                send_std_reply(0x02, &sub, 1);
            } else {
                send_err_reply(0x55, 0x01);
            }
            break;
        }
        case 0x02:   // WriteFlash
        case 0x04: { // WriteFlashAndVerify
            s_flash_verify = true;
            // Ensure we are in flash write mode (OpenOCD skips 0x02/0x04, wlink sends 0x02)
            if (s_data_mode != DATA_MODE_FLASH_WRITE) {
                s_data_mode = DATA_MODE_FLASH_WRITE;
                s_pack_pos = 0;
            }
            send_std_reply(0x02, &sub, 1);
            break;
        }
        case 0x05: { // WriteFlashOP (host will send stub binary on EP 0x02)
            wch_linke_usb_flush_data_rx();
            s_data_mode = DATA_MODE_STUB;
            s_pack_pos = 0;
            send_std_reply(0x02, &sub, 1);
            break;
        }
        case 0x06: { // Prepare
            send_std_reply(0x02, &sub, 1);
            break;
        }
        case 0x07:   // Confirm after stub written (normal)
        case 0x0B: { // Confirm after stub written (page-erase / multi-write)
            // Drain all stub packets that arrived on EP 0x02
            wch_linke_usb_flush_data_rx();
            ch32v20x_halt_microprocessor(s_rvswd);
            if (!ch32v20x_unlock_flash(s_rvswd)) {
                ESP_LOGE(TAG, "Failed to unlock flash before programming");
                s_data_mode = DATA_MODE_IDLE;
                send_err_reply(0x55, 0x02);
                break;
            }
            s_flash_cur_addr  = normalize_flash_addr(s_write_region_addr);
            s_flash_remaining = s_write_region_len;
            s_pack_pos        = 0;
            s_data_mode       = DATA_MODE_FLASH_WRITE;
            ESP_LOGI(TAG, "Ready to write %" PRIu32 " bytes at 0x%08" PRIx32,
                     s_flash_remaining, s_flash_cur_addr);
            send_std_reply(0x02, &sub, 1);
            break;
        }
        case 0x08: { // EndProgram
            // Flush any tail bytes not yet programmed (edge case if host sent exact unpadded len)
            if (s_data_mode == DATA_MODE_FLASH_WRITE && s_pack_pos > 0) {
                ch32v20x_write_flash(s_rvswd, s_flash_cur_addr, s_pack_buf, s_pack_pos, s_flash_verify, NULL);
            }
            ch32v20x_lock_flash(s_rvswd);
            wch_linke_usb_flush_data_rx();
            s_data_mode = DATA_MODE_IDLE;
            s_pack_pos = 0;
            ESP_LOGI(TAG, "Flash programming session ended");
            send_std_reply(0x02, &sub, 1);
            break;
        }
        case 0x0C: { // Fast bulk ReadMemory -> reply on EP 0x81, then stream on EP 0x82
            send_std_reply(0x02, &sub, 1);
            wch_linke_usb_release_cmd_rx();
            *cmd_rx_released = true;

            uint32_t addr = s_read_region_addr;
            uint32_t rem  = (s_read_region_len + 3UL) & ~3UL; // word aligned
            uint32_t words[64]; // 256 bytes per block

            while (rem > 0) {
                uint32_t chunk_bytes = (rem > sizeof(words)) ? sizeof(words) : rem;
                uint32_t chunk_words = chunk_bytes / 4;
                if (!ch32v20x_read_memory_block(s_rvswd, addr, words, chunk_words)) {
                    memset(words, 0xFF, chunk_bytes);
                }
                // WCH-LinkE fast-read transmits every 32-bit word byte-reversed (big-endian)
                for (uint32_t i = 0; i < chunk_words; i++) {
                    words[i] = __builtin_bswap32(words[i]);
                }
                if (!wch_linke_usb_send_data((const uint8_t *)words, chunk_bytes, 3000)) {
                    ESP_LOGW(TAG, "Fast read USB send aborted at 0x%08" PRIx32, addr);
                    break;
                }
                addr += chunk_bytes;
                rem  -= chunk_bytes;
            }
            break;
        }
        default:
            send_std_reply(0x02, &sub, 1);
            break;
    }
}

static void handle_command_packet(const wch_usb_pkt_t *pkt) {
    bool cmd_rx_released = false;

    if (pkt->len < 3 || pkt->data[0] != 0x81) {
        ESP_LOGW(TAG, "Invalid command frame (len=%u, b0=0x%02x)", pkt->len, pkt->len ? pkt->data[0] : 0);
        wch_linke_usb_release_cmd_rx();
        return;
    }

    uint8_t cmd  = pkt->data[1];
    uint8_t plen = pkt->data[2];
    if ((uint16_t)(3 + plen) > pkt->len) {
        plen = (uint8_t)(pkt->len - 3);
    }
    const uint8_t *payload = &pkt->data[3];
    if (cmd != 0x08 && cmd != 0xFE) {
        log_hex_frame("RX", pkt->data, pkt->len);
    }

    switch (cmd) {
        case 0x01: { // SetWriteMemoryRegion: [addr:be32, len:be32]
            if (plen >= 8) {
                s_write_region_addr = read_be32(&payload[0]);
                s_write_region_len  = read_be32(&payload[4]);
            }
            uint8_t ok = 0x01;
            send_std_reply(0x01, &ok, 1);
            break;
        }
        case 0x02: { // Program operations
            handle_cmd_program_02(payload, plen, &cmd_rx_released);
            break;
        }
        case 0x03: { // SetReadMemoryRegion: [addr:be32, len:be32]
            if (plen >= 8) {
                s_read_region_addr = read_be32(&payload[0]);
                s_read_region_len  = read_be32(&payload[4]);
            }
            uint8_t ok = 0x01;
            send_std_reply(0x03, &ok, 1);
            break;
        }
        case 0x06: { // ConfigChip (Read/Write protection & option bytes)
            handle_cmd_config_06(payload, plen);
            break;
        }
        case 0x08: { // DmiOp
            handle_cmd_dmi_08(payload, plen);
            break;
        }
        case 0x0A: { // WriteNonFullPage (OpenOCD): [addr:be32, len:u8]
            if (plen >= 5) {
                s_nf_addr = normalize_flash_addr(read_be32(&payload[0]));
                s_nf_len  = payload[4];
                s_pack_pos = 0;
                wch_linke_usb_flush_data_rx();
                s_data_mode = DATA_MODE_NONFULL_PAGE;
            }
            uint8_t ok = 0x01;
            send_std_reply(0x0A, &ok, 1);
            break;
        }
        case 0x0B: { // Reset: 0x01=Soft, 0x02=Chip, 0x03=Normal
            uint8_t sub = (plen >= 1) ? payload[0] : 0x01;
            if (sub == 0x01) {
                ch32v20x_soft_reset(s_rvswd);
            } else if (sub == 0x03) {
                ch32v20x_chip_reset(s_rvswd, true);
            } else {
                ch32v20x_chip_reset(s_rvswd, false);
            }
            send_std_reply(0x0B, &sub, 1);
            break;
        }
        case 0x0C: { // SetSpeed: [family, speed]
            if (plen >= 2) {
                uint8_t sp = payload[1];
                if (sp == 1)      rvswd_set_speed(s_rvswd, RVSWD_SPEED_HIGH);
                else if (sp == 2) rvswd_set_speed(s_rvswd, RVSWD_SPEED_MEDIUM);
                else              rvswd_set_speed(s_rvswd, RVSWD_SPEED_LOW);
            }
            uint8_t ok = 0x01;
            send_std_reply(0x0C, &ok, 1);
            break;
        }
        case 0x0D: { // Probe control
            handle_cmd_control_0d(payload, plen);
            break;
        }
        case 0x0E: { // DisableDebug (CH5xx only, accept gracefully)
            uint8_t ok = 0x01;
            send_std_reply(0x0E, &ok, 1);
            break;
        }
        case 0x11: { // ChipInfo (raw 20-byte reply)
            handle_cmd_chip_info_11();
            break;
        }
#if CONFIG_WCHLINK_DIAG_ENABLE
        case 0xFD: { // Diagnostic: live RVSWD pin/wiring probe [mode: 0=norm, 1=swap, 3=electrical sense]
            uint8_t mode = (plen >= 1) ? payload[0] : 0;
            wch_usb_stats_t st;
            wch_linke_usb_get_stats(&st);

            if (mode == 3) {
                // Electrical connection + drive-low loopback test on SWDIO, SWCLK, NRST:
                // Per pin: [floating, pull-up, pull-down, drive-low-readback]
                rvswd_release(s_rvswd);
                gpio_num_t pins[3] = { s_rvswd->swdio, s_rvswd->swclk, s_rvswd->nrst };
                uint8_t out[18] = { 0 };
                out[0] = mode;
                for (int i = 0; i < 3; i++) {
                    if (pins[i] < 0) continue;
                    gpio_set_direction(pins[i], GPIO_MODE_INPUT);
                    gpio_set_pull_mode(pins[i], GPIO_FLOATING);
                    esp_rom_delay_us(50);
                    int v_flt = gpio_get_level(pins[i]);
                    gpio_set_pull_mode(pins[i], GPIO_PULLUP_ONLY);
                    esp_rom_delay_us(50);
                    int v_pu = gpio_get_level(pins[i]);
                    gpio_set_pull_mode(pins[i], GPIO_PULLDOWN_ONLY);
                    esp_rom_delay_us(50);
                    int v_pd = gpio_get_level(pins[i]);
                    // Drive LOW loopback test (verifies pin is not hard-shorted to 3.3V)
                    gpio_set_direction(pins[i], GPIO_MODE_INPUT_OUTPUT);
                    gpio_set_level(pins[i], 0);
                    esp_rom_delay_us(20);
                    int v_dl = gpio_get_level(pins[i]);
                    gpio_set_level(pins[i], 1);
                    gpio_set_direction(pins[i], GPIO_MODE_INPUT);

                    out[1 + i * 4 + 0] = (uint8_t)v_flt;
                    out[1 + i * 4 + 1] = (uint8_t)v_pu;
                    out[1 + i * 4 + 2] = (uint8_t)v_pd;
                    out[1 + i * 4 + 3] = (uint8_t)v_dl;
                }
                rvswd_init(s_rvswd);
                write_be32(&out[13], (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS));
                send_std_reply(0xFD, out, 17);
                break;
            }

            // mode 0 = normal pins, mode 1 = swapped SWDIO/SWCLK pins
            rvswd_handle_t probe_h = *s_rvswd;
            if (mode == 1) {
                probe_h.swdio = s_rvswd->swclk;
                probe_h.swclk = s_rvswd->swdio;
            }
            rvswd_set_speed(&probe_h, RVSWD_SPEED_LOW);
            int dio = -1, clk = -1;
            rvswd_sample_pins(&probe_h, &dio, &clk);
            rvswd_write(&probe_h, CH32_DM_SHDWCFGR, CH32_CFGR_KEY | CH32_CFGR_OUTEN);
            rvswd_write(&probe_h, CH32_DM_CFGR,     CH32_CFGR_KEY | CH32_CFGR_OUTEN);
            rvswd_write(&probe_h, CH32_DM_SHDWCFGR, CH32_CFGR_KEY | CH32_CFGR_OUTEN);
            rvswd_write(&probe_h, CH32_DM_CFGR,     CH32_CFGR_KEY | CH32_CFGR_OUTEN);
            rvswd_write(&probe_h, CH32_DM_DMCONTROL, 0x80000001UL);
            rvswd_write(&probe_h, CH32_DM_DMCONTROL, 0x80000001UL);
            uint8_t wst = probe_h.last_write_status;
            uint32_t dmstatus = 0, chipid = 0;
            rvswd_result_t r_st = rvswd_read(&probe_h, CH32_DM_DMSTATUS, &dmstatus);
            uint8_t rst1 = probe_h.last_read_status;
            uint8_t tail1 = probe_h.last_read_tail;
            rvswd_result_t r_id = rvswd_read(&probe_h, CH32_DM_CHIPID,   &chipid);
            rvswd_release(&probe_h);

            uint8_t out[28];
            out[0] = (uint8_t)dio;
            out[1] = (uint8_t)clk;
            out[2] = (uint8_t)(int8_t)r_st;
            out[3] = (uint8_t)(int8_t)r_id;
            write_be32(&out[4],  dmstatus);
            write_be32(&out[8],  chipid);
            write_be32(&out[12], st.cmd_rx_cnt);
            write_be32(&out[16], st.cmd_tx_cnt);
            write_be32(&out[20], (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS));
            out[24] = wst;
            out[25] = rst1;
            out[26] = tail1;
            out[27] = probe_h.last_read_status;
            send_std_reply(0xFD, out, sizeof(out));
            break;
        }
        case 0xFE: { // Diagnostic: read 56-byte chunk of ASCII diag log ring buffer [page]
            uint8_t page = (plen >= 1) ? payload[0] : 0;
            char chunk[56];
            size_t n = wch_diag_read_log_chunk((size_t)page * sizeof(chunk), chunk, sizeof(chunk));
            uint8_t resp[64];
            resp[0] = 0x82;
            resp[1] = 0xFE;
            resp[2] = (uint8_t)n;
            if (n > 0) {
                memcpy(&resp[3], chunk, n);
            }
            wch_linke_usb_send_cmd_resp(resp, (size_t)(3 + n), 1000);
            break;
        }
#endif // CONFIG_WCHLINK_DIAG_ENABLE
        default: {
            ESP_LOGW(TAG, "Unknown cmd 0x%02x (plen=%u)", cmd, plen);
            uint8_t ok = 0x00;
            send_std_reply(cmd, &ok, 1);
            break;
        }
    }

    if (!cmd_rx_released) {
        wch_linke_usb_release_cmd_rx();
    }
}

static void process_pending_data_packets(void) {
    wch_usb_pkt_t dpkt;

    while (wch_linke_usb_recv_data(&dpkt, 0)) {
        switch (s_data_mode) {
            case DATA_MODE_IDLE:
            case DATA_MODE_STUB:
            case DATA_MODE_DRAIN_PADDING:
                // Discard stub or trailing 0xFF padding cleanly without stalling EP 0x02
                break;

            case DATA_MODE_FLASH_WRITE: {
                uint32_t expected_pack = (s_flash_remaining >= 4096UL)
                    ? 4096UL
                    : (((s_flash_remaining + 255UL) / 256UL) * 256UL);
                if (expected_pack == 0) {
                    expected_pack = 256UL;
                }

                uint32_t copy_len = dpkt.len;
                if (s_pack_pos + copy_len > sizeof(s_pack_buf)) {
                    copy_len = sizeof(s_pack_buf) - s_pack_pos;
                }
                memcpy(&s_pack_buf[s_pack_pos], dpkt.data, copy_len);
                s_pack_pos += copy_len;

                if (s_pack_pos >= expected_pack) {
                    bool ok = ch32v20x_write_flash(s_rvswd, s_flash_cur_addr,
                                                   s_pack_buf, expected_pack,
                                                   s_flash_verify, NULL);
                    s_flash_cur_addr += expected_pack;
                    if (s_flash_remaining > expected_pack) {
                        s_flash_remaining -= expected_pack;
                    } else {
                        s_flash_remaining = 0;
                    }

                    // Preserve any excess bytes belonging to next pack (shouldn't happen on 64B aligned)
                    uint32_t leftover = s_pack_pos - expected_pack;
                    if (leftover > 0 && s_flash_remaining > 0) {
                        memmove(s_pack_buf, &s_pack_buf[expected_pack], leftover);
                        s_pack_pos = leftover;
                    } else {
                        s_pack_pos = 0;
                    }

                    const uint8_t ack[4] = { 0x41, 0x01, 0x01, ok ? 0x04 : 0x05 };
                    wch_linke_usb_send_data(ack, sizeof(ack), 3000);

                    if (!ok || s_flash_remaining == 0) {
                        s_data_mode = DATA_MODE_DRAIN_PADDING;
                    }
                }
                break;
            }

            case DATA_MODE_NONFULL_PAGE: {
                uint32_t copy_len = dpkt.len;
                if (s_pack_pos + copy_len > sizeof(s_pack_buf)) {
                    copy_len = sizeof(s_pack_buf) - s_pack_pos;
                }
                memcpy(&s_pack_buf[s_pack_pos], dpkt.data, copy_len);
                s_pack_pos += copy_len;

                if (s_pack_pos >= s_nf_len) {
                    bool ok = ch32v20x_write_flash_partial(s_rvswd, s_nf_addr, s_pack_buf, s_nf_len);
                    const uint8_t ack[4] = { 0x41, 0x01, 0x01, ok ? 0x02 : 0x05 };
                    wch_linke_usb_send_data(ack, sizeof(ack), 3000);
                    s_pack_pos = 0;
                    s_data_mode = DATA_MODE_IDLE;
                }
                break;
            }
        }
    }
}

static void poll_sdi_print_once(void) {
    uint32_t d0 = 0;
    if (rvswd_read(s_rvswd, CH32_DM_DATA0, &d0) != RVSWD_OK) {
        return;
    }
    uint8_t count = (uint8_t)(d0 & 0xFFUL);
    if (count >= 1 && count <= 7) {
        uint32_t d1 = 0;
        if (count > 3) {
            if (rvswd_read(s_rvswd, CH32_DM_DATA1, &d1) != RVSWD_OK) {
                return;
            }
        }
        uint8_t chars[7] = {
            (uint8_t)((d0 >> 8)  & 0xFF),
            (uint8_t)((d0 >> 16) & 0xFF),
            (uint8_t)((d0 >> 24) & 0xFF),
            (uint8_t)((d1 >> 0)  & 0xFF),
            (uint8_t)((d1 >> 8)  & 0xFF),
            (uint8_t)((d1 >> 16) & 0xFF),
            (uint8_t)((d1 >> 24) & 0xFF),
        };
        // Ack target mailbox first so target firmware can continue immediately
        rvswd_write(s_rvswd, CH32_DM_DATA0, 0);
        wch_linke_usb_cdc_write(chars, count);
    }
}

void wch_linke_proto_init(rvswd_handle_t *rvswd) {
    s_rvswd = rvswd;
    memset(&s_target, 0, sizeof(s_target));
    s_data_mode = DATA_MODE_IDLE;
    s_sdi_print_enabled = false;
}

bool wch_linke_proto_is_sdi_print_active(void) {
    return s_sdi_print_enabled;
}

void wch_linke_proto_task(void *arg) {
    (void)arg;
    ESP_LOGI(TAG, "WCH-LinkE protocol task started");

    wch_usb_pkt_t cmd_pkt;
    while (1) {
        // Always drain incoming data EP packets when expecting bulk transfers
        process_pending_data_packets();

        TickType_t wait_ticks = pdMS_TO_TICKS(10);
        if (wait_ticks == 0) {
            wait_ticks = 1;
        }
        if (s_data_mode != DATA_MODE_IDLE || s_sdi_print_enabled) {
            wait_ticks = 1; // Fast polling during data transfers or SDI print
        }

        if (wch_linke_usb_recv_cmd(&cmd_pkt, wait_ticks)) {
            handle_command_packet(&cmd_pkt);
        } else if (s_sdi_print_enabled && s_data_mode == DATA_MODE_IDLE) {
            poll_sdi_print_once();
        }
    }
}
