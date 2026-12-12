/*
 * SPDX-License-Identifier: MIT
 *
 * CH32V20x/CH32V30x Debug Module, memory access, and fast 256-byte Flash
 * programming over 2-wire RVSWD (using RISC-V PROGBUF + DMABSTRACTAUTO).
 *
 * Derived from Nicolai Electronics esp32-component-rvswd:
 *   https://github.com/Nicolai-Electronics/esp32-component-rvswd
 */

#include "rvswd_ch32v20x.h"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include "ch32v20x_registers.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/task.h"

static const char *TAG = "CH32V20X";

// Verified via riscv32-esp-elf-as -march=rv32imac:
// pb_read32_inc:      c.lw a0,0(a1); c.addi a1,4; c.ebreak
static const uint32_t PB_READ32_INC[2]      = { 0x05914188UL, 0x00019002UL };
// pb_write32_inc:     c.sw a0,0(a1); c.addi a1,4; c.ebreak
static const uint32_t PB_WRITE32_INC[2]     = { 0x0591c188UL, 0x00019002UL };
// pb_write16:         sh a0,0(a1); c.ebreak
static const uint32_t PB_WRITE16[2]         = { 0x00a59023UL, 0x00019002UL };
// pb_flash_word_wait: c.sw a0,0(a1); c.addi a1,4; 1: c.lw a3,0(a2); c.andi a3,2; c.bnez a3,1b; c.ebreak
static const uint32_t PB_FLASH_WORD_WAIT[3] = { 0x0591c188UL, 0x8a894214UL, 0x9002fef5UL };

static rvswd_result_t dmi_write(rvswd_handle_t *h, uint8_t reg, uint32_t val) {
    return rvswd_write(h, reg, val);
}

static rvswd_result_t dmi_read(rvswd_handle_t *h, uint8_t reg, uint32_t *val) {
    rvswd_result_t res = RVSWD_FAIL;
    for (int attempt = 0; attempt < 3; attempt++) {
        res = rvswd_read(h, reg, val);
        if (res == RVSWD_OK) {
            return RVSWD_OK;
        }
    }
    return res;
}

static bool wait_abstract_idle(rvswd_handle_t *h) {
    for (int i = 0; i < 200; i++) {
        uint32_t acs = 0;
        if (dmi_read(h, CH32_DM_ABSTRACTCS, &acs) != RVSWD_OK) {
            return false;
        }
        if ((acs & (1UL << 12)) == 0) { // busy bit clear
            uint32_t cmderr = (acs >> 8) & 0x7UL;
            if (cmderr != 0) {
                dmi_write(h, CH32_DM_ABSTRACTCS, 0x00000700UL);
                return false;
            }
            return true;
        }
        esp_rom_delay_us(50);
    }
    return false;
}

static uint8_t detect_family_from_chip_id(uint32_t chip_id) {
    uint32_t prefix = chip_id & 0xFFF00000UL;
    switch (prefix) {
        case 0x20300000UL:
        case 0x20800000UL:
            return 0x05; // CH32V20x
        case 0x30300000UL:
        case 0x30500000UL:
        case 0x30700000UL:
            return 0x06; // CH32V30x
        case 0x03500000UL:
            return 0x0D; // CH32X035
        case 0x10300000UL:
            return 0x0E; // CH32L103
        case 0x25000000UL:
            return 0x01; // CH32V103
        case 0x64300000UL:
            return 0x0C; // CH643
        case 0x20500000UL:
            return 0xCE; // CH32V205
        default:
            return 0x05; // Default to CH32V20x
    }
}

rvswd_result_t ch32v20x_halt_microprocessor(rvswd_handle_t *handle) {
    dmi_write(handle, CH32_DM_DMCONTROL, 0x80000001UL);
    dmi_write(handle, CH32_DM_DMCONTROL, 0x80000001UL);

    for (int timeout = 0; timeout < 25; timeout++) {
        uint32_t dmstatus = 0;
        if (dmi_read(handle, CH32_DM_DMSTATUS, &dmstatus) == RVSWD_OK) {
            if (((dmstatus >> 8) & 0x3UL) == 0x3UL) {
                dmi_write(handle, CH32_DM_DMCONTROL, 0x00000001UL);
                return RVSWD_OK;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    ESP_LOGE(TAG, "Failed to halt target");
    return RVSWD_FAIL;
}

rvswd_result_t ch32v20x_resume_microprocessor(rvswd_handle_t *handle) {
    dmi_write(handle, CH32_DM_DMCONTROL, 0x00000001UL);
    dmi_write(handle, CH32_DM_DMCONTROL, 0x40000001UL);

    for (int timeout = 0; timeout < 20; timeout++) {
        uint32_t dmstatus = 0;
        if (dmi_read(handle, CH32_DM_DMSTATUS, &dmstatus) == RVSWD_OK) {
            if (((dmstatus >> 10) & 0x3UL) == 0x3UL) {
                dmi_write(handle, CH32_DM_DMCONTROL, 0x00000001UL);
                return RVSWD_OK;
            }
        }
        dmi_write(handle, CH32_DM_DMCONTROL, 0x40000001UL);
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    ESP_LOGE(TAG, "Failed to resume target");
    return RVSWD_FAIL;
}

rvswd_result_t ch32v20x_reset_microprocessor_and_run(rvswd_handle_t *handle) {
    dmi_write(handle, CH32_DM_DMCONTROL, 0x80000001UL);
    dmi_write(handle, CH32_DM_DMCONTROL, 0x00000001UL);
    dmi_write(handle, CH32_DM_DMCONTROL, 0x00000003UL); // ndmreset

    for (int timeout = 0; timeout < 25; timeout++) {
        uint32_t dmstatus = 0;
        if (dmi_read(handle, CH32_DM_DMSTATUS, &dmstatus) == RVSWD_OK) {
            if (((dmstatus >> 18) & 0x3UL) == 0x3UL) {
                break;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }

    dmi_write(handle, CH32_DM_DMCONTROL, 0x00000001UL);
    vTaskDelay(pdMS_TO_TICKS(5));
    dmi_write(handle, CH32_DM_DMCONTROL, 0x10000001UL); // ackhavereset
    vTaskDelay(pdMS_TO_TICKS(5));
    dmi_write(handle, CH32_DM_DMCONTROL, 0x00000001UL);
    return RVSWD_OK;
}

rvswd_result_t ch32v20x_soft_reset(rvswd_handle_t *handle) {
    // Matches real WCH-LinkE (81 0b 01 01): haltreq + PFIC SYSRST -> halted at reset vector
    if (ch32v20x_halt_microprocessor(handle) != RVSWD_OK) {
        return ch32v20x_chip_reset(handle, false);
    }
    // Assert haltreq so core halts cleanly out of reset
    dmi_write(handle, CH32_DM_DMCONTROL, 0x80000001UL);
    ch32v20x_write_memory_word(handle, CH32V20X_PFIC_CFGR, CH32V20X_PFIC_CFGR_SYSRST);
    vTaskDelay(pdMS_TO_TICKS(15));

    // Re-assert haltreq and ack havereset
    dmi_write(handle, CH32_DM_DMCONTROL, 0x80000001UL);
    dmi_write(handle, CH32_DM_DMCONTROL, 0x90000001UL); // haltreq + ackhavereset
    vTaskDelay(pdMS_TO_TICKS(5));
    return ch32v20x_halt_microprocessor(handle);
}

rvswd_result_t ch32v20x_chip_reset(rvswd_handle_t *handle, bool use_nrst) {
    if (use_nrst && handle->nrst != GPIO_NUM_NC) {
        rvswd_set_nrst(handle, RVSWD_NRST_LOW);
        vTaskDelay(pdMS_TO_TICKS(10));
        rvswd_set_nrst(handle, RVSWD_NRST_FLOATING);
        vTaskDelay(pdMS_TO_TICKS(10));
        rvswd_reset(handle);
        dmi_write(handle, CH32_DM_SHDWCFGR, CH32_CFGR_KEY | CH32_CFGR_OUTEN);
        dmi_write(handle, CH32_DM_CFGR,     CH32_CFGR_KEY | CH32_CFGR_OUTEN);
        return ch32v20x_halt_microprocessor(handle);
    }

    dmi_write(handle, CH32_DM_DMCONTROL, 0x80000003UL); // haltreq + ndmreset
    vTaskDelay(pdMS_TO_TICKS(10));
    dmi_write(handle, CH32_DM_DMCONTROL, 0x80000001UL); // release ndmreset, stay halted
    vTaskDelay(pdMS_TO_TICKS(10));
    dmi_write(handle, CH32_DM_DMCONTROL, 0x90000001UL); // ackhavereset
    vTaskDelay(pdMS_TO_TICKS(5));
    dmi_write(handle, CH32_DM_DMCONTROL, 0x00000001UL);
    return ch32v20x_halt_microprocessor(handle);
}

static bool try_halt_and_check_dm(rvswd_handle_t *handle, uint32_t *dmstatus_out, rvswd_result_t *read_res_out) {
    // Activate Debug Module (dmactive=1) and request halt BEFORE reading DMSTATUS!
    dmi_write(handle, CH32_DM_DMCONTROL, 0x80000001UL);
    dmi_write(handle, CH32_DM_DMCONTROL, 0x80000001UL);

    rvswd_result_t last_res = RVSWD_FAIL;
    uint32_t dmstatus = 0;

    for (int timeout = 0; timeout < 15; timeout++) {
        last_res = dmi_read(handle, CH32_DM_DMSTATUS, &dmstatus);
        if (last_res == RVSWD_OK && dmstatus != 0 && dmstatus != 0xFFFFFFFFUL) {
            if (((dmstatus >> 8) & 0x3UL) == 0x3UL) {
                dmi_write(handle, CH32_DM_DMCONTROL, 0x00000001UL);
                if (dmstatus_out) *dmstatus_out = dmstatus;
                if (read_res_out) *read_res_out = last_res;
                return true;
            }
        }
        // Re-assert haltreq in case target just came out of reset
        dmi_write(handle, CH32_DM_DMCONTROL, 0x80000001UL);
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    if (dmstatus_out) *dmstatus_out = dmstatus;
    if (read_res_out) *read_res_out = last_res;
    return false;
}

rvswd_result_t ch32v20x_attach(rvswd_handle_t *handle, ch32_target_info_t *info_out) {
    if (!handle || !info_out) {
        return RVSWD_INVALID_ARGS;
    }
    memset(info_out, 0, sizeof(*info_out));

#if CONFIG_LOG_MAXIMUM_LEVEL >= ESP_LOG_DEBUG
    int idle_dio = -1, idle_clk = -1;
    rvswd_sample_pins(handle, &idle_dio, &idle_clk);
    ESP_LOGD(TAG, "Attach start: idle SWDIO=%d SWCLK=%d speed=%d", idle_dio, idle_clk, (int)handle->speed);
#endif

    rvswd_speed_t saved_speed = handle->speed;
    uint32_t dmstatus = 0;
    rvswd_result_t rres = RVSWD_FAIL;
    bool halted = false;

    // Attempt 1: 100-clock line reset + double CFGR OUTEN unlock + DMCONTROL halt (exact CH32V203 sequence)
    rvswd_reset(handle);
    dmi_write(handle, CH32_DM_SHDWCFGR, CH32_CFGR_KEY | CH32_CFGR_OUTEN);
    dmi_write(handle, CH32_DM_CFGR,     CH32_CFGR_KEY | CH32_CFGR_OUTEN);
    dmi_write(handle, CH32_DM_SHDWCFGR, CH32_CFGR_KEY | CH32_CFGR_OUTEN);
    dmi_write(handle, CH32_DM_CFGR,     CH32_CFGR_KEY | CH32_CFGR_OUTEN);
    halted = try_halt_and_check_dm(handle, &dmstatus, &rres);
    ESP_LOGD(TAG, "Attach try1 (rst52): halted=%d res=%d wst=%u rst=%u DMSTATUS=0x%08" PRIx32,
             halted, (int)rres, handle->last_write_status, handle->last_read_status, dmstatus);

    // Attempt 2: Drop to LOW speed (~333 kHz) + 100-clock line reset + CFGR unlock + halt
    if (!halted) {
        rvswd_set_speed(handle, RVSWD_SPEED_LOW);
        rvswd_reset(handle);
        dmi_write(handle, CH32_DM_SHDWCFGR, CH32_CFGR_KEY | CH32_CFGR_OUTEN);
        dmi_write(handle, CH32_DM_CFGR,     CH32_CFGR_KEY | CH32_CFGR_OUTEN);
        halted = try_halt_and_check_dm(handle, &dmstatus, &rres);
        ESP_LOGD(TAG, "Attach try2 (low+rst): halted=%d res=%d wst=%u rst=%u DMSTATUS=0x%08" PRIx32,
                 halted, (int)rres, handle->last_write_status, handle->last_read_status, dmstatus);
    }

    // Attempt 3: ndmreset / NRST connect-under-reset
    if (!halted) {
        if (handle->nrst != GPIO_NUM_NC) {
            rvswd_set_nrst(handle, RVSWD_NRST_LOW);
            vTaskDelay(pdMS_TO_TICKS(5));
            rvswd_reset(handle);
            dmi_write(handle, CH32_DM_DMCONTROL, 0x80000001UL);
            rvswd_set_nrst(handle, RVSWD_NRST_FLOATING);
            vTaskDelay(pdMS_TO_TICKS(5));
        } else {
            rvswd_reset(handle);
            dmi_write(handle, CH32_DM_DMCONTROL, 0x80000003UL);
            vTaskDelay(pdMS_TO_TICKS(10));
            dmi_write(handle, CH32_DM_DMCONTROL, 0x80000001UL);
        }
        halted = try_halt_and_check_dm(handle, &dmstatus, &rres);
        ESP_LOGD(TAG, "Attach try3 (reset+halt): halted=%d res=%d DMSTATUS=0x%08" PRIx32, halted, (int)rres, dmstatus);
    }

    if (!halted) {
        rvswd_set_speed(handle, saved_speed);
        ESP_LOGW(TAG, "No RVSWD target detected (res=%d DMSTATUS=0x%08" PRIx32 ")", (int)rres, dmstatus);
        return RVSWD_FAIL;
    }

    // Clear abstract command errors & disable auto-exec
    dmi_write(handle, CH32_DM_ABSTRACTAUTO, 0);
    dmi_write(handle, CH32_DM_ABSTRACTCS, 0x00000700UL);

    // Read DMCHIPID (0x7F), fallback to memory-mapped DBGMCU_CHIPID (0x1FFFF704)
    uint32_t chip_id_dm = 0, chip_id_mem = 0;
    rvswd_result_t id_res = dmi_read(handle, CH32_DM_CHIPID, &chip_id_dm);
    bool mem_ok = ch32v20x_read_memory_word(handle, CH32V20X_ADDR_DBGMCU_CHIPID, &chip_id_mem);
    ESP_LOGD(TAG, "ChipID probe: DM(0x7F)=0x%08" PRIx32 " (res=%d), MEM(0x1FFFF704)=0x%08" PRIx32 " (ok=%d)",
             chip_id_dm, (int)id_res, chip_id_mem, mem_ok);

    uint32_t chip_id = 0;
    if (id_res == RVSWD_OK && chip_id_dm != 0 && chip_id_dm != 0xFFFFFFFFUL) {
        chip_id = chip_id_dm;
    } else if (mem_ok && chip_id_mem != 0 && chip_id_mem != 0xFFFFFFFFUL) {
        chip_id = chip_id_mem;
    }
    if (chip_id == 0 || chip_id == 0xFFFFFFFFUL) {
        ESP_LOGE(TAG, "Invalid chip ID: dm=0x%08" PRIx32 " mem=0x%08" PRIx32, chip_id_dm, chip_id_mem);
        return RVSWD_FAIL;
    }

    // Stop IWDG/WWDG while core is halted (QingKe CSR 0x7C0 = 0x300)
    ch32v20x_write_cpu_reg(handle, CH32_REGS_CSR + 0x7C0, 0x00000300UL);

    // Cache ESIG (Flash size + 96-bit UID)
    uint32_t flash_sz_word = 0;
    uint32_t uid[3] = { 0, 0, 0 };
    ch32v20x_read_memory_word(handle, CH32V20X_ADDR_ESIG_FLASHSZ, &flash_sz_word);
    ch32v20x_read_memory_word(handle, CH32V20X_ADDR_ESIG_UID0, &uid[0]);
    ch32v20x_read_memory_word(handle, CH32V20X_ADDR_ESIG_UID1, &uid[1]);
    ch32v20x_read_memory_word(handle, CH32V20X_ADDR_ESIG_UID2, &uid[2]);

    uint16_t flash_kb = (uint16_t)(flash_sz_word & 0xFFFFUL);
    if (flash_kb == 0 || flash_kb == 0xFFFF || flash_kb == 0xE339) {
        flash_kb = 64; // Default for CH32V203F8U6 (64 KiB)
    }

    info_out->chip_id       = chip_id;
    info_out->family        = detect_family_from_chip_id(chip_id);
    info_out->flash_size_kb = flash_kb;
    info_out->uid[0]        = uid[0];
    info_out->uid[1]        = uid[1];
    info_out->uid[2]        = uid[2];
    info_out->attached      = true;

    ESP_LOGI(TAG, "Attached target: family=0x%02x chip_id=0x%08" PRIx32 " flash=%uKB",
             info_out->family, info_out->chip_id, info_out->flash_size_kb);
    return RVSWD_OK;
}

rvswd_result_t ch32v20x_detach(rvswd_handle_t *handle) {
    if (!handle) {
        return RVSWD_INVALID_ARGS;
    }
    if (handle->bus_active) {
        dmi_write(handle, CH32_DM_ABSTRACTAUTO, 0);
        // Matches real WCH-LinkE detach sequence: resumereq -> read dmstatus -> dmactive=0
        dmi_write(handle, CH32_DM_DMCONTROL, 0x40000001UL);
        uint32_t dummy = 0;
        dmi_read(handle, CH32_DM_DMSTATUS, &dummy);
        dmi_write(handle, CH32_DM_DMCONTROL, 0x40000000UL);
        rvswd_release(handle);
    }
    return RVSWD_OK;
}

bool ch32v20x_write_cpu_reg(rvswd_handle_t *handle, uint16_t regno, uint32_t value) {
    uint32_t cmd = (uint32_t)regno | (1UL << 16) | (1UL << 17) | (2UL << 20);
    dmi_write(handle, CH32_DM_DATA0, value);
    dmi_write(handle, CH32_DM_COMMAND, cmd);
    return wait_abstract_idle(handle);
}

bool ch32v20x_read_cpu_reg(rvswd_handle_t *handle, uint16_t regno, uint32_t *value_out) {
    uint32_t cmd = (uint32_t)regno | (0UL << 16) | (1UL << 17) | (2UL << 20);
    dmi_write(handle, CH32_DM_COMMAND, cmd);
    if (!wait_abstract_idle(handle)) {
        return false;
    }
    return dmi_read(handle, CH32_DM_DATA0, value_out) == RVSWD_OK;
}

bool ch32v20x_read_memory_word(rvswd_handle_t *handle, uint32_t address, uint32_t *value_out) {
    return ch32v20x_read_memory_block(handle, address, value_out, 1);
}

bool ch32v20x_write_memory_word(rvswd_handle_t *handle, uint32_t address, uint32_t value) {
    return ch32v20x_write_memory_block(handle, address, &value, 1);
}

bool ch32v20x_write_memory_halfword(rvswd_handle_t *handle, uint32_t address, uint16_t value) {
    dmi_write(handle, CH32_DM_ABSTRACTAUTO, 0);
    dmi_write(handle, CH32_DM_ABSTRACTCS, 0x00000700UL);
    dmi_write(handle, CH32_DM_PROGBUF0, PB_WRITE16[0]);
    dmi_write(handle, CH32_DM_PROGBUF1, PB_WRITE16[1]);

    // a1 (x11) = address
    dmi_write(handle, CH32_DM_DATA0, address);
    dmi_write(handle, CH32_DM_COMMAND, 0x0023100BUL);
    if (!wait_abstract_idle(handle)) {
        return false;
    }

    // a0 (x10) = value, then postexec sh a0, 0(a1)
    dmi_write(handle, CH32_DM_DATA0, (uint32_t)value);
    dmi_write(handle, CH32_DM_COMMAND, 0x0027100AUL);
    return wait_abstract_idle(handle);
}

bool ch32v20x_read_memory_block(rvswd_handle_t *handle, uint32_t address, uint32_t *out, size_t word_count) {
    if (!handle || !out || word_count == 0) {
        return false;
    }

    dmi_write(handle, CH32_DM_ABSTRACTAUTO, 0);
    dmi_write(handle, CH32_DM_ABSTRACTCS, 0x00000700UL);
    dmi_write(handle, CH32_DM_PROGBUF0, PB_READ32_INC[0]);
    dmi_write(handle, CH32_DM_PROGBUF1, PB_READ32_INC[1]);

    // a1 = address
    dmi_write(handle, CH32_DM_DATA0, address);
    dmi_write(handle, CH32_DM_COMMAND, 0x0023100BUL);

    if (word_count == 1) {
        // postexec: lw a0, 0(a1); addi a1, 4; ebreak
        dmi_write(handle, CH32_DM_COMMAND, 0x00240000UL);
        // transfer a0 -> DATA0
        dmi_write(handle, CH32_DM_COMMAND, 0x0022100AUL);
        if (!wait_abstract_idle(handle)) {
            return false;
        }
        return dmi_read(handle, CH32_DM_DATA0, &out[0]) == RVSWD_OK;
    }

    // Multi-word fast path using DMABSTRACTAUTO (1 DMI op per word, zero over-read)
    // 1. Load word[0] into a0, advance a1 -> addr+4
    dmi_write(handle, CH32_DM_COMMAND, 0x00240000UL);
    // 2. Transfer a0 (word[0]) -> DATA0, THEN postexec loads word[1] into a0
    dmi_write(handle, CH32_DM_COMMAND, 0x0026100AUL);

    if (word_count > 2) {
        dmi_write(handle, CH32_DM_ABSTRACTAUTO, 0x00000001UL);
        for (size_t i = 0; i < word_count - 2; i++) {
            if (dmi_read(handle, CH32_DM_DATA0, &out[i]) != RVSWD_OK) {
                dmi_write(handle, CH32_DM_ABSTRACTAUTO, 0);
                return false;
            }
        }
        dmi_write(handle, CH32_DM_ABSTRACTAUTO, 0);
    }

    // Read word[N-2] currently sitting in DATA0 (no auto-trigger)
    if (dmi_read(handle, CH32_DM_DATA0, &out[word_count - 2]) != RVSWD_OK) {
        return false;
    }
    // Transfer word[N-1] from a0 -> DATA0 WITHOUT postexec (no out-of-bounds read)
    dmi_write(handle, CH32_DM_COMMAND, 0x0022100AUL);
    if (!wait_abstract_idle(handle)) {
        return false;
    }
    return dmi_read(handle, CH32_DM_DATA0, &out[word_count - 1]) == RVSWD_OK;
}

bool ch32v20x_write_memory_block(rvswd_handle_t *handle, uint32_t address, const uint32_t *in, size_t word_count) {
    if (!handle || !in || word_count == 0) {
        return false;
    }

    dmi_write(handle, CH32_DM_ABSTRACTAUTO, 0);
    dmi_write(handle, CH32_DM_ABSTRACTCS, 0x00000700UL);
    dmi_write(handle, CH32_DM_PROGBUF0, PB_WRITE32_INC[0]);
    dmi_write(handle, CH32_DM_PROGBUF1, PB_WRITE32_INC[1]);

    // a1 = address
    dmi_write(handle, CH32_DM_DATA0, address);
    dmi_write(handle, CH32_DM_COMMAND, 0x0023100BUL);

    // Write word[0]: transfer DATA0 -> a0, then postexec sw a0, 0(a1); addi a1, 4
    dmi_write(handle, CH32_DM_DATA0, in[0]);
    dmi_write(handle, CH32_DM_COMMAND, 0x0027100AUL);

    if (word_count > 1) {
        dmi_write(handle, CH32_DM_ABSTRACTAUTO, 0x00000001UL);
        for (size_t i = 1; i < word_count; i++) {
            dmi_write(handle, CH32_DM_DATA0, in[i]);
        }
        dmi_write(handle, CH32_DM_ABSTRACTAUTO, 0);
    }

    return wait_abstract_idle(handle);
}

static bool ch32v20x_wait_flash_bsy(rvswd_handle_t *handle, uint32_t timeout_ms) {
    uint32_t value = 0;
    uint32_t elapsed = 0;
    while (elapsed <= timeout_ms) {
        if (!ch32v20x_read_memory_word(handle, CH32V20X_FLASH_STATR, &value)) {
            return false;
        }
        if ((value & CH32V20X_FLASH_STATR_BSY) == 0) {
            if (value & CH32V20X_FLASH_STATR_WRPRTERR) {
                ESP_LOGE(TAG, "FLASH WRPRTERR set (STATR=0x%08" PRIx32 ")", value);
                ch32v20x_write_memory_word(handle, CH32V20X_FLASH_STATR, CH32V20X_FLASH_STATR_WRPRTERR);
                return false;
            }
            if (value & CH32V20X_FLASH_STATR_EOP) {
                ch32v20x_write_memory_word(handle, CH32V20X_FLASH_STATR, CH32V20X_FLASH_STATR_EOP);
            }
            return true;
        }
        esp_rom_delay_us(200);
        if ((elapsed & 0x3F) == 0) {
            vTaskDelay(1);
            elapsed += 10;
        } else {
            elapsed += 1;
        }
    }
    ESP_LOGE(TAG, "Flash BSY timeout (STATR=0x%08" PRIx32 ")", value);
    return false;
}

bool ch32v20x_clear_running_operations(rvswd_handle_t *handle) {
    uint32_t statr = 0;
    if (!ch32v20x_read_memory_word(handle, CH32V20X_FLASH_STATR, &statr)) {
        return false;
    }
    if (statr & (CH32V20X_FLASH_STATR_EOP | CH32V20X_FLASH_STATR_WRPRTERR)) {
        ch32v20x_write_memory_word(handle, CH32V20X_FLASH_STATR,
                                   CH32V20X_FLASH_STATR_EOP | CH32V20X_FLASH_STATR_WRPRTERR);
    }
    return ch32v20x_wait_flash_bsy(handle, 500);
}

bool ch32v20x_unlock_flash(rvswd_handle_t *handle) {
    // Unlock standard Flash, Option Bytes, and Fast Programming mode
    ch32v20x_write_memory_word(handle, CH32V20X_FLASH_KEYR,     CH32V20X_FLASH_KEY1);
    ch32v20x_write_memory_word(handle, CH32V20X_FLASH_KEYR,     CH32V20X_FLASH_KEY2);
    ch32v20x_write_memory_word(handle, CH32V20X_FLASH_OBKEYR,   CH32V20X_FLASH_KEY1);
    ch32v20x_write_memory_word(handle, CH32V20X_FLASH_OBKEYR,   CH32V20X_FLASH_KEY2);
    ch32v20x_write_memory_word(handle, CH32V20X_FLASH_MODEKEYR, CH32V20X_FLASH_KEY1);
    ch32v20x_write_memory_word(handle, CH32V20X_FLASH_MODEKEYR, CH32V20X_FLASH_KEY2);

    uint32_t ctlr = 0;
    if (!ch32v20x_read_memory_word(handle, CH32V20X_FLASH_CTLR, &ctlr)) {
        return false;
    }
    if (ctlr & (CH32V20X_FLASH_CTLR_LOCK | CH32V20X_FLASH_CTLR_FLOCK)) {
        ESP_LOGE(TAG, "Failed to unlock flash (CTLR=0x%08" PRIx32 ")", ctlr);
        return false;
    }

    // Clear stale FTER/FTPG/PGSTRT mode bits while preserving OBWRE
    ch32v20x_write_memory_word(handle, CH32V20X_FLASH_CTLR, ctlr & CH32V20X_FLASH_CTLR_OBWRE);
    return ch32v20x_clear_running_operations(handle);
}

bool ch32v20x_lock_flash(rvswd_handle_t *handle) {
    uint32_t ctlr = 0;
    if (!ch32v20x_read_memory_word(handle, CH32V20X_FLASH_CTLR, &ctlr)) {
        return false;
    }
    ch32v20x_write_memory_word(handle, CH32V20X_FLASH_CTLR,
                               CH32V20X_FLASH_CTLR_LOCK | CH32V20X_FLASH_CTLR_FLOCK);
    return true;
}

bool ch32v20x_mass_erase(rvswd_handle_t *handle) {
    if (!ch32v20x_unlock_flash(handle)) {
        return false;
    }
    ch32v20x_write_memory_word(handle, CH32V20X_FLASH_CTLR, CH32V20X_FLASH_CTLR_MER);
    ch32v20x_write_memory_word(handle, CH32V20X_FLASH_CTLR, CH32V20X_FLASH_CTLR_MER | CH32V20X_FLASH_CTLR_STRT);
    bool ok = ch32v20x_wait_flash_bsy(handle, 2000);
    ch32v20x_write_memory_word(handle, CH32V20X_FLASH_CTLR, 0);
    ch32v20x_lock_flash(handle);

    // CH32V203 Flash/Info-block charge pump needs ~15-25 ms after MER BSY clears
    // before reads from 0x1FFFF704/0x1FFFF800 stop returning 0xE339E339.
    if (ok) {
        for (int i = 0; i < 20; i++) {
            uint32_t id = 0xE339E339UL;
            if (ch32v20x_read_memory_word(handle, CH32V20X_ADDR_DBGMCU_CHIPID, &id) &&
                id != 0xE339E339UL && id != 0 && id != 0xFFFFFFFFUL) {
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(5));
        }
    }
    return ok;
}

bool ch32v20x_erase_flash_block(rvswd_handle_t *handle, uint32_t addr) {
    if ((addr & 0xFFUL) != 0) {
        return false;
    }
    if (!ch32v20x_wait_flash_bsy(handle, 500)) {
        return false;
    }
    ch32v20x_write_memory_word(handle, CH32V20X_FLASH_CTLR, CH32V20X_FLASH_CTLR_FTER);
    ch32v20x_write_memory_word(handle, CH32V20X_FLASH_ADDR, addr);
    ch32v20x_write_memory_word(handle, CH32V20X_FLASH_CTLR, CH32V20X_FLASH_CTLR_FTER | CH32V20X_FLASH_CTLR_STRT);
    bool ok = ch32v20x_wait_flash_bsy(handle, 500);
    ch32v20x_write_memory_word(handle, CH32V20X_FLASH_CTLR, 0);
    return ok;
}

bool ch32v20x_write_flash_block(rvswd_handle_t *handle, uint32_t addr, void const *data256, bool verify) {
    if (!handle || !data256 || (addr & 0xFFUL) != 0) {
        return false;
    }
    if (!ch32v20x_wait_flash_bsy(handle, 500)) {
        return false;
    }

    uint32_t wdata[64];
    memcpy(wdata, data256, sizeof(wdata));

    // Enter fast 256-byte page programming mode
    ch32v20x_write_memory_word(handle, CH32V20X_FLASH_CTLR, CH32V20X_FLASH_CTLR_FTPG);
    ch32v20x_write_memory_word(handle, CH32V20X_FLASH_ADDR, addr);

    // Load 64 words into Flash page buffer via PROGBUF + DMABSTRACTAUTO (waits WRBUSY in target CPU)
    dmi_write(handle, CH32_DM_ABSTRACTAUTO, 0);
    dmi_write(handle, CH32_DM_ABSTRACTCS, 0x00000700UL);
    dmi_write(handle, CH32_DM_PROGBUF0, PB_FLASH_WORD_WAIT[0]);
    dmi_write(handle, CH32_DM_PROGBUF1, PB_FLASH_WORD_WAIT[1]);
    dmi_write(handle, CH32_DM_PROGBUF2, PB_FLASH_WORD_WAIT[2]);

    // a1 (x11) = addr, a2 (x12) = FLASH_STATR
    dmi_write(handle, CH32_DM_DATA0, addr);
    dmi_write(handle, CH32_DM_COMMAND, 0x0023100BUL);
    dmi_write(handle, CH32_DM_DATA0, CH32V20X_FLASH_STATR);
    dmi_write(handle, CH32_DM_COMMAND, 0x0023100CUL);

    // Write word 0 + trigger postexec, then auto-exec remaining 63 words
    dmi_write(handle, CH32_DM_DATA0, wdata[0]);
    dmi_write(handle, CH32_DM_COMMAND, 0x0027100AUL);
    dmi_write(handle, CH32_DM_ABSTRACTAUTO, 0x00000001UL);
    for (size_t i = 1; i < 64; i++) {
        dmi_write(handle, CH32_DM_DATA0, wdata[i]);
    }
    dmi_write(handle, CH32_DM_ABSTRACTAUTO, 0);

    if (!wait_abstract_idle(handle)) {
        ESP_LOGE(TAG, "Abstract error during flash page load at 0x%08" PRIx32, addr);
        ch32v20x_write_memory_word(handle, CH32V20X_FLASH_CTLR, 0);
        return false;
    }

    // Commit 256-byte page program
    ch32v20x_write_memory_word(handle, CH32V20X_FLASH_CTLR,
                               CH32V20X_FLASH_CTLR_FTPG | CH32V20X_FLASH_CTLR_PGSTRT);
    bool ok = ch32v20x_wait_flash_bsy(handle, 500);
    ch32v20x_write_memory_word(handle, CH32V20X_FLASH_CTLR, 0);
    if (!ok) {
        return false;
    }

    if (verify) {
        uint32_t rdata[64];
        if (!ch32v20x_read_memory_block(handle, addr, rdata, 64)) {
            ESP_LOGE(TAG, "Verify read failed at 0x%08" PRIx32, addr);
            return false;
        }
        if (memcmp(wdata, rdata, sizeof(wdata)) != 0) {
            ESP_LOGE(TAG, "Verify mismatch at 0x%08" PRIx32 " (w0=0x%08" PRIx32 " r0=0x%08" PRIx32 ")",
                     addr, wdata[0], rdata[0]);
            return false;
        }
    }

    return true;
}

bool ch32v20x_write_flash(rvswd_handle_t *handle, uint32_t addr, void const *_data, size_t data_len,
                          bool verify, ch32v20x_status_callback status_callback) {
    if (!handle || !_data || (addr & 0xFFUL) != 0) {
        return false;
    }
    if (data_len == 0) {
        return true;
    }

    uint8_t const *data = (uint8_t const *)_data;
    uint8_t page_buf[256];

    for (size_t i = 0; i < data_len; i += 256) {
        uint32_t page_addr = addr + (uint32_t)i;
        size_t chunk = (data_len - i >= 256) ? 256 : (data_len - i);
        if (chunk < 256) {
            memset(page_buf, 0xFF, sizeof(page_buf));
            memcpy(page_buf, data + i, chunk);
        }

        if (status_callback) {
            char msg[32];
            snprintf(msg, sizeof(msg), "0x%08" PRIx32, page_addr);
            status_callback(msg, (uint8_t)((i * 100UL) / data_len));
        }

        if (!ch32v20x_erase_flash_block(handle, page_addr)) {
            ESP_LOGE(TAG, "Erase failed at 0x%08" PRIx32, page_addr);
            return false;
        }
        if (!ch32v20x_write_flash_block(handle, page_addr, (chunk == 256) ? (data + i) : page_buf, verify)) {
            ESP_LOGE(TAG, "Write failed at 0x%08" PRIx32, page_addr);
            return false;
        }
        if ((i & 0xFFF) == 0) {
            vTaskDelay(1); // Feed watchdog on long flashes
        }
    }
    return true;
}

bool ch32v20x_write_flash_partial(rvswd_handle_t *handle, uint32_t addr, void const *data, size_t len) {
    if (!handle || !data || len == 0) {
        return false;
    }
    const uint8_t *src = (const uint8_t *)data;
    size_t written = 0;

    if (!ch32v20x_unlock_flash(handle)) {
        return false;
    }

    bool ok = true;
    while (written < len) {
        uint32_t cur_addr  = addr + (uint32_t)written;
        uint32_t page_addr = cur_addr & ~0xFFUL;
        uint32_t page_off  = cur_addr & 0xFFUL;
        size_t   chunk     = 256 - page_off;
        if (chunk > len - written) {
            chunk = len - written;
        }

        uint32_t page_words[64];
        if (!ch32v20x_read_memory_block(handle, page_addr, page_words, 64)) {
            ok = false;
            break;
        }
        uint8_t *page_bytes = (uint8_t *)page_words;
        memcpy(page_bytes + page_off, src + written, chunk);

        if (!ch32v20x_erase_flash_block(handle, page_addr) ||
            !ch32v20x_write_flash_block(handle, page_addr, page_bytes, true)) {
            ok = false;
            break;
        }
        written += chunk;
    }

    ch32v20x_lock_flash(handle);
    return ok;
}

bool ch32v20x_read_option_bytes_raw(rvswd_handle_t *handle, uint32_t ob_out[4]) {
    return ch32v20x_read_memory_block(handle, CH32V20X_ADDR_OPTION_BYTES, ob_out, 4);
}

bool ch32v20x_is_read_protected(rvswd_handle_t *handle, bool *protected_out) {
    if (!protected_out) {
        return false;
    }
    // Read latched FLASH_OBR (0x4002201C) bit 1 (RDPRT): immune to post-MER Flash array recovery
    uint32_t obr = 0;
    if (!ch32v20x_read_memory_word(handle, CH32V20X_FLASH_OBR, &obr)) {
        return false;
    }
    *protected_out = ((obr & (1UL << 1)) != 0);
    return true;
}

bool ch32v20x_is_write_protected(rvswd_handle_t *handle, bool *protected_out) {
    if (!protected_out) {
        return false;
    }
    // Read latched FLASH_WPR (0x40022020): 0xFFFFFFFF = all sectors unprotected
    uint32_t wpr = 0xFFFFFFFFUL;
    if (!ch32v20x_read_memory_word(handle, CH32V20X_FLASH_WPR, &wpr)) {
        return false;
    }
    *protected_out = (wpr != 0xFFFFFFFFUL);
    return true;
}

bool ch32v20x_get_ram_rom_mode(rvswd_handle_t *handle, uint8_t *mode_out) {
    if (!mode_out) {
        return false;
    }
    uint32_t ob0 = 0;
    if (!ch32v20x_read_memory_word(handle, CH32V20X_ADDR_OPTION_BYTES, &ob0)) {
        return false;
    }
    uint8_t user = (uint8_t)((ob0 >> 16) & 0xFFUL);
    *mode_out = (user >> 6) & 0x03U;
    return true;
}

bool ch32v20x_write_option_bytes(rvswd_handle_t *handle, uint8_t rdpr, uint8_t user,
                                 uint8_t data0, uint8_t data1,
                                 uint8_t wrpr0, uint8_t wrpr1, uint8_t wrpr2, uint8_t wrpr3) {
    if (!ch32v20x_unlock_flash(handle)) {
        return false;
    }

    uint32_t ctlr = 0;
    if (!ch32v20x_read_memory_word(handle, CH32V20X_FLASH_CTLR, &ctlr) ||
        (ctlr & CH32V20X_FLASH_CTLR_OBWRE) == 0) {
        ESP_LOGE(TAG, "OBWRE not enabled (CTLR=0x%08" PRIx32 ")", ctlr);
        ch32v20x_lock_flash(handle);
        return false;
    }

    // Step 1: Erase option bytes page
    ch32v20x_write_memory_word(handle, CH32V20X_FLASH_CTLR,
                               CH32V20X_FLASH_CTLR_OBER | CH32V20X_FLASH_CTLR_OBWRE);
    ch32v20x_write_memory_word(handle, CH32V20X_FLASH_CTLR,
                               CH32V20X_FLASH_CTLR_OBER | CH32V20X_FLASH_CTLR_OBWRE | CH32V20X_FLASH_CTLR_STRT);
    if (!ch32v20x_wait_flash_bsy(handle, 1000)) {
        ch32v20x_write_memory_word(handle, CH32V20X_FLASH_CTLR, 0);
        ch32v20x_lock_flash(handle);
        return false;
    }

    // Step 2: Program 8 halfwords (value + ~value complement)
    const uint8_t vals[8] = { rdpr, user, data0, data1, wrpr0, wrpr1, wrpr2, wrpr3 };
    bool ok = true;
    for (int i = 0; i < 8; i++) {
        uint16_t hw = (uint16_t)vals[i] | ((uint16_t)((uint8_t)~vals[i]) << 8);
        ch32v20x_write_memory_word(handle, CH32V20X_FLASH_CTLR,
                                   CH32V20X_FLASH_CTLR_OBPG | CH32V20X_FLASH_CTLR_OBWRE);
        ch32v20x_write_memory_word(handle, CH32V20X_FLASH_CTLR,
                                   CH32V20X_FLASH_CTLR_OBPG | CH32V20X_FLASH_CTLR_OBWRE | CH32V20X_FLASH_CTLR_STRT);
        if (!ch32v20x_write_memory_halfword(handle, CH32V20X_ADDR_OPTION_BYTES + (uint32_t)(i * 2), hw)) {
            ok = false;
            break;
        }
        if (!ch32v20x_wait_flash_bsy(handle, 500)) {
            ok = false;
            break;
        }
    }

    ch32v20x_write_memory_word(handle, CH32V20X_FLASH_CTLR, 0);
    ch32v20x_lock_flash(handle);
    return ok;
}
