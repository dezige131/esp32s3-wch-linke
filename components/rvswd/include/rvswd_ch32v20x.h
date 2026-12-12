/*
 * SPDX-License-Identifier: MIT
 *
 * High-level CH32V20x/CH32V30x Debug Module and Flash programming API over RVSWD.
 *
 * Derived from Nicolai Electronics esp32-component-rvswd:
 *   https://github.com/Nicolai-Electronics/esp32-component-rvswd
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "rvswd.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*ch32v20x_status_callback)(char const *msg, uint8_t progress);

typedef struct ch32_target_info {
    uint8_t  family;        // WCH-Link family byte (0x05 = CH32V20x)
    uint32_t chip_id;       // DBGMCU / DMCHIPID (e.g. 0x203D0500 for CH32V203F8U6)
    uint16_t flash_size_kb; // Flash size in KiB (e.g. 64 for F8U6)
    uint32_t uid[3];        // ESIG UID words at 0x1FFFF7E8/EC/F0
    bool     attached;
} ch32_target_info_t;

// Attach / Detach / Reset / Halt / Resume
rvswd_result_t ch32v20x_attach(rvswd_handle_t *handle, ch32_target_info_t *info_out);
rvswd_result_t ch32v20x_detach(rvswd_handle_t *handle);
rvswd_result_t ch32v20x_halt_microprocessor(rvswd_handle_t *handle);
rvswd_result_t ch32v20x_resume_microprocessor(rvswd_handle_t *handle);
rvswd_result_t ch32v20x_soft_reset(rvswd_handle_t *handle);
rvswd_result_t ch32v20x_chip_reset(rvswd_handle_t *handle, bool use_nrst);
rvswd_result_t ch32v20x_reset_microprocessor_and_run(rvswd_handle_t *handle);

// CPU & Memory access
bool ch32v20x_write_cpu_reg(rvswd_handle_t *handle, uint16_t regno, uint32_t value);
bool ch32v20x_read_cpu_reg(rvswd_handle_t *handle, uint16_t regno, uint32_t *value_out);
bool ch32v20x_read_memory_word(rvswd_handle_t *handle, uint32_t address, uint32_t *value_out);
bool ch32v20x_write_memory_word(rvswd_handle_t *handle, uint32_t address, uint32_t value);
bool ch32v20x_write_memory_halfword(rvswd_handle_t *handle, uint32_t address, uint16_t value);
bool ch32v20x_read_memory_block(rvswd_handle_t *handle, uint32_t address, uint32_t *out, size_t word_count);
bool ch32v20x_write_memory_block(rvswd_handle_t *handle, uint32_t address, const uint32_t *in, size_t word_count);

// Flash operations
bool ch32v20x_unlock_flash(rvswd_handle_t *handle);
bool ch32v20x_lock_flash(rvswd_handle_t *handle);
bool ch32v20x_clear_running_operations(rvswd_handle_t *handle);
bool ch32v20x_mass_erase(rvswd_handle_t *handle);
bool ch32v20x_erase_flash_block(rvswd_handle_t *handle, uint32_t addr);
bool ch32v20x_write_flash_block(rvswd_handle_t *handle, uint32_t addr, void const *data256, bool verify);
bool ch32v20x_write_flash(rvswd_handle_t *handle, uint32_t addr, void const *data, size_t data_len,
                          bool verify, ch32v20x_status_callback status_callback);
bool ch32v20x_write_flash_partial(rvswd_handle_t *handle, uint32_t addr, void const *data, size_t len);

// Option bytes & protection
bool ch32v20x_read_option_bytes_raw(rvswd_handle_t *handle, uint32_t ob_out[4]);
bool ch32v20x_is_read_protected(rvswd_handle_t *handle, bool *protected_out);
bool ch32v20x_is_write_protected(rvswd_handle_t *handle, bool *protected_out);
bool ch32v20x_get_ram_rom_mode(rvswd_handle_t *handle, uint8_t *mode_out);
bool ch32v20x_write_option_bytes(rvswd_handle_t *handle, uint8_t rdpr, uint8_t user,
                                 uint8_t data0, uint8_t data1,
                                 uint8_t wrpr0, uint8_t wrpr1, uint8_t wrpr2, uint8_t wrpr3);

#ifdef __cplusplus
}
#endif
