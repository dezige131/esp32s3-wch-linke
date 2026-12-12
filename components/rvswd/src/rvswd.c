/*
 * SPDX-License-Identifier: MIT
 *
 * 2-wire RVSWD physical layer driver for ESP32-S3.
 *
 * Derived from Nicolai Electronics esp32-component-rvswd:
 *   https://github.com/Nicolai-Electronics/esp32-component-rvswd
 * Rewritten for exact 52-bit short-frame geometry (see ch32-tapioca-probe).
 */

#include "rvswd.h"

#include "esp_cpu.h"
#include "esp_private/esp_clk.h"
#include "esp_rom_sys.h"
#include "hal/gpio_ll.h"
#include "soc/gpio_struct.h"

#define RVSWD_GUARD_US       8
#define RVSWD_BUSY_RETRIES   12

static inline void rvswd_delay_cycles(uint32_t cycles) {
    uint32_t start = esp_cpu_get_cycle_count();
    while ((uint32_t)(esp_cpu_get_cycle_count() - start) < cycles) {
        __asm__ volatile("nop");
    }
}

void rvswd_set_speed(rvswd_handle_t *handle, rvswd_speed_t speed) {
    if (!handle) {
        return;
    }
    uint32_t cpu_mhz = (uint32_t)(esp_clk_cpu_freq() / 1000000UL);
    if (cpu_mhz == 0) {
        cpu_mhz = 240;
    }

    handle->speed = speed;
    switch (speed) {
        case RVSWD_SPEED_HIGH:
            // ~650 ns half-period (~770 kHz): fast and rock-solid over Dupont wires
            handle->half_cycles = (cpu_mhz * 650UL) / 1000UL;
            break;
        case RVSWD_SPEED_MEDIUM:
            // ~950 ns half-period (~525 kHz)
            handle->half_cycles = (cpu_mhz * 950UL) / 1000UL;
            break;
        case RVSWD_SPEED_LOW:
        default:
            // ~1500 ns half-period (~333 kHz)
            handle->half_cycles = (cpu_mhz * 1500UL) / 1000UL;
            break;
    }
    if (handle->half_cycles < 40) {
        handle->half_cycles = 40;
    }
}

rvswd_result_t rvswd_init(rvswd_handle_t *handle) {
    if (!handle || handle->swdio < 0 || handle->swclk < 0) {
        return RVSWD_INVALID_ARGS;
    }

    gpio_config_t swio_cfg = {
        .pin_bit_mask = BIT64(handle->swdio),
        .mode         = GPIO_MODE_INPUT_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    if (gpio_config(&swio_cfg) != ESP_OK) {
        return RVSWD_FAIL;
    }

    gpio_config_t swck_cfg = {
        .pin_bit_mask = BIT64(handle->swclk),
        .mode         = GPIO_MODE_INPUT_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    if (gpio_config(&swck_cfg) != ESP_OK) {
        return RVSWD_FAIL;
    }

    gpio_set_drive_capability(handle->swdio, GPIO_DRIVE_CAP_3);
    gpio_set_drive_capability(handle->swclk, GPIO_DRIVE_CAP_3);

    if (handle->nrst != GPIO_NUM_NC) {
        gpio_config_t nrst_cfg = {
            .pin_bit_mask = BIT64(handle->nrst),
            .mode         = GPIO_MODE_INPUT_OUTPUT,
            .pull_up_en   = GPIO_PULLUP_ENABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type    = GPIO_INTR_DISABLE,
        };
        if (gpio_config(&nrst_cfg) != ESP_OK) {
            return RVSWD_FAIL;
        }
        gpio_ll_output_disable(&GPIO, handle->nrst); // Keep floating input by default
    }

    rvswd_set_speed(handle, handle->speed ? handle->speed : RVSWD_SPEED_MEDIUM);
    handle->initialized = true;
    rvswd_release(handle);
    return RVSWD_OK;
}

void rvswd_sample_pins(rvswd_handle_t *handle, int *swdio_lvl, int *swclk_lvl) {
    if (!handle || !handle->initialized) {
        return;
    }
    bool was_active = handle->bus_active;
    if (was_active) {
        rvswd_release(handle);
        esp_rom_delay_us(5);
    }
    if (swdio_lvl) *swdio_lvl = gpio_ll_get_level(&GPIO, handle->swdio);
    if (swclk_lvl) *swclk_lvl = gpio_ll_get_level(&GPIO, handle->swclk);
    if (was_active) {
        rvswd_acquire(handle);
    }
}

void rvswd_acquire(rvswd_handle_t *handle) {
    if (!handle || !handle->initialized) {
        return;
    }
    // Latch HIGH before enabling outputs to prevent spurious START glitches
    gpio_ll_set_level(&GPIO, handle->swdio, 1);
    gpio_ll_set_level(&GPIO, handle->swclk, 1);
    gpio_ll_output_enable(&GPIO, handle->swdio);
    gpio_ll_output_enable(&GPIO, handle->swclk);
    handle->bus_active = true;
}

void rvswd_release(rvswd_handle_t *handle) {
    if (!handle || !handle->initialized) {
        return;
    }
    gpio_ll_output_disable(&GPIO, handle->swdio);
    gpio_ll_output_disable(&GPIO, handle->swclk);
    handle->bus_active = false;
}

void rvswd_set_nrst(rvswd_handle_t *handle, rvswd_nrst_mode_t mode) {
    if (!handle || !handle->initialized || handle->nrst == GPIO_NUM_NC) {
        return;
    }
    switch (mode) {
        case RVSWD_NRST_LOW:
            gpio_ll_set_level(&GPIO, handle->nrst, 0);
            gpio_ll_output_enable(&GPIO, handle->nrst);
            break;
        case RVSWD_NRST_HIGH:
            gpio_ll_set_level(&GPIO, handle->nrst, 1);
            gpio_ll_output_enable(&GPIO, handle->nrst);
            break;
        case RVSWD_NRST_FLOATING:
        default:
            gpio_ll_output_disable(&GPIO, handle->nrst);
            break;
    }
}

// START: SWDIO falls 1->0 while SWCLK is HIGH; leaves SWCLK HIGH ready for fall-first DBIT
static inline void rvswd_start(rvswd_handle_t *handle) {
    if (!handle->bus_active) {
        rvswd_acquire(handle);
    }
    gpio_ll_set_level(&GPIO, handle->swclk, 1);
    gpio_ll_set_level(&GPIO, handle->swdio, 1);
    gpio_ll_output_enable(&GPIO, handle->swdio);
    rvswd_delay_cycles(handle->half_cycles);

    gpio_ll_set_level(&GPIO, handle->swdio, 0); // START
    rvswd_delay_cycles(handle->half_cycles);
}

// STOP (52nd clock = bit 51 = 0, then SWDIO 0->1 while SWCLK HIGH):
// Zero spurious START condition, zero bus contention on release->acquire!
static inline void rvswd_stop(rvswd_handle_t *handle) {
    // Drop SWCLK first so target releases SWDIO before we re-enable output
    gpio_ll_set_level(&GPIO, handle->swclk, 0);
    rvswd_delay_cycles(handle->half_cycles / 2);
    gpio_ll_set_level(&GPIO, handle->swdio, 0);
    gpio_ll_output_enable(&GPIO, handle->swdio);
    rvswd_delay_cycles(handle->half_cycles);

    // Rising edge of SWCLK = 52nd clock (bit 51 = 0)
    gpio_ll_set_level(&GPIO, handle->swclk, 1);
    rvswd_delay_cycles(handle->half_cycles);

    // STOP: SWDIO 0->1 while SWCLK HIGH
    gpio_ll_set_level(&GPIO, handle->swdio, 1);
    rvswd_delay_cycles(handle->half_cycles);
    esp_rom_delay_us(RVSWD_GUARD_US);
}

static inline void rvswd_write_bit(rvswd_handle_t *handle, bool value) {
    gpio_ll_set_level(&GPIO, handle->swclk, 0);
    gpio_ll_set_level(&GPIO, handle->swdio, value ? 1 : 0);
    rvswd_delay_cycles(handle->half_cycles);
    gpio_ll_set_level(&GPIO, handle->swclk, 1);
    rvswd_delay_cycles(handle->half_cycles);
}

static inline bool rvswd_read_bit(rvswd_handle_t *handle) {
    gpio_ll_set_level(&GPIO, handle->swclk, 0);
    rvswd_delay_cycles(handle->half_cycles);
    gpio_ll_set_level(&GPIO, handle->swclk, 1);
    rvswd_delay_cycles(handle->half_cycles);
    return gpio_ll_get_level(&GPIO, handle->swdio) != 0;
}

rvswd_result_t rvswd_reset(rvswd_handle_t *handle) {
    if (!handle || !handle->initialized) {
        return RVSWD_INVALID_ARGS;
    }
    rvswd_acquire(handle);
    gpio_ll_set_level(&GPIO, handle->swdio, 1);
    esp_rom_delay_us(2);
    for (uint8_t i = 0; i < 100; i++) {
        gpio_ll_set_level(&GPIO, handle->swclk, 0);
        esp_rom_delay_us(1);
        gpio_ll_set_level(&GPIO, handle->swclk, 1);
        esp_rom_delay_us(1);
    }
    rvswd_stop(handle);
    return RVSWD_OK;
}

// Single 52-bit WRITE frame: host drives bits [0..47], releases at bit 48,
// samples target bits [48..50] (status[1:0], pad), then STOP drives bit 51 = 0 + STOP.
static uint8_t rvswd_write_once(rvswd_handle_t *handle, uint8_t reg, uint32_t value) {
    rvswd_start(handle);

    // [0..6] 7-bit address (MSB first)
    bool parity = false;
    for (int pos = 6; pos >= 0; pos--) {
        bool bit = ((reg >> pos) & 1U) != 0;
        rvswd_write_bit(handle, bit);
        if (bit) parity = !parity;
    }

    // [7] op = 1 (Write)
    rvswd_write_bit(handle, true);
    parity = !parity;

    // [8] parity_host (even parity over addr + op)
    rvswd_write_bit(handle, parity);

    // [9] park=1, [10..13] padding=0b0101
    rvswd_write_bit(handle, true);
    rvswd_write_bit(handle, false);
    rvswd_write_bit(handle, true);
    rvswd_write_bit(handle, false);
    rvswd_write_bit(handle, true);

    // [14..45] 32-bit data (MSB first)
    parity = false;
    for (int pos = 31; pos >= 0; pos--) {
        bool bit = ((value >> pos) & 1UL) != 0;
        rvswd_write_bit(handle, bit);
        if (bit) parity = !parity;
    }

    // [46] parity_data (even parity over data), [47] park=1
    rvswd_write_bit(handle, parity);
    rvswd_write_bit(handle, true);

    // Turnaround @ bit 48: release SWDIO so target drives status[1:0] + pad
    gpio_ll_output_disable(&GPIO, handle->swdio);
    bool s1 = rvswd_read_bit(handle); // [48] status MSB
    bool s0 = rvswd_read_bit(handle); // [49] status LSB
    (void)rvswd_read_bit(handle);     // [50] pad

    // [51] STOP clock (= 0) + STOP condition
    rvswd_stop(handle);

    uint8_t status = (uint8_t)((s1 ? 2U : 0U) | (s0 ? 1U : 0U));
    handle->last_write_status = status;
    return status;
}

rvswd_result_t rvswd_write(rvswd_handle_t *handle, uint8_t reg, uint32_t value) {
    if (!handle || !handle->initialized) {
        return RVSWD_INVALID_ARGS;
    }
    for (int attempt = 0; attempt < RVSWD_BUSY_RETRIES; attempt++) {
        uint8_t st = rvswd_write_once(handle, reg, value);
        if (st == 1U || st == 0U) {
            return RVSWD_OK;
        }
        if (st == 2U) {
            return RVSWD_FAIL;
        }
        // st == 3 (BUSY or floating line): brief pause before retry
        esp_rom_delay_us(50);
    }
    return RVSWD_BUSY;
}

// Single 52-bit READ frame: host drives bits [0..13], releases at bit 14,
// samples target bits [14..50] (data32 + parity + park + status[1:0] + pad), then STOP drives bit 51 = 0 + STOP.
static rvswd_result_t rvswd_read_once(rvswd_handle_t *handle, uint8_t reg, uint32_t *value, uint8_t *status_out) {
    rvswd_start(handle);

    // [0..6] 7-bit address (MSB first)
    bool parity = false;
    for (int pos = 6; pos >= 0; pos--) {
        bool bit = ((reg >> pos) & 1U) != 0;
        rvswd_write_bit(handle, bit);
        if (bit) parity = !parity;
    }

    // [7] op = 0 (Read)
    rvswd_write_bit(handle, false);

    // [8] parity_host (even parity over addr + op)
    rvswd_write_bit(handle, parity);

    // [9] park=1, [10..13] padding=0b0101
    rvswd_write_bit(handle, true);
    rvswd_write_bit(handle, false);
    rvswd_write_bit(handle, true);
    rvswd_write_bit(handle, false);
    rvswd_write_bit(handle, true);

    // Turnaround @ bit 14: release SWDIO to High-Z input
    gpio_ll_output_disable(&GPIO, handle->swdio);

    // [14..45] 32-bit data (MSB first)
    uint32_t data = 0;
    parity = false;
    for (int pos = 31; pos >= 0; pos--) {
        bool bit = rvswd_read_bit(handle);
        if (bit) {
            data |= (1UL << pos);
            parity = !parity;
        }
    }

    bool parity_read = rvswd_read_bit(handle); // [46] parity_data
    bool park_read   = rvswd_read_bit(handle); // [47] park
    bool s1          = rvswd_read_bit(handle); // [48] status MSB
    bool s0          = rvswd_read_bit(handle); // [49] status LSB
    bool pad0        = rvswd_read_bit(handle); // [50] pad

    // [51] STOP clock (= 0) + STOP condition
    rvswd_stop(handle);

    uint8_t status = (uint8_t)((s1 ? 2U : 0U) | (s0 ? 1U : 0U));
    handle->last_read_status = status;
    handle->last_read_tail   = (uint8_t)((parity_read ? 0x10U : 0U) |
                                         (park_read   ? 0x08U : 0U) |
                                         (status << 1) |
                                         (pad0        ? 0x01U : 0U));
    *value = data;
    if (status_out) {
        *status_out = status;
    }

    if (status == 3U) {
        return RVSWD_BUSY;
    }
    if (status == 2U) {
        return RVSWD_FAIL;
    }
    return (parity == parity_read) ? RVSWD_OK : RVSWD_PARITY_ERROR;
}

rvswd_result_t rvswd_read(rvswd_handle_t *handle, uint8_t reg, uint32_t *value) {
    if (!handle || !handle->initialized || !value) {
        return RVSWD_INVALID_ARGS;
    }
    rvswd_result_t res = RVSWD_FAIL;
    for (int attempt = 0; attempt < RVSWD_BUSY_RETRIES; attempt++) {
        uint8_t st = 3U;
        res = rvswd_read_once(handle, reg, value, &st);
        if (res != RVSWD_BUSY) {
            return res;
        }
        esp_rom_delay_us(50);
    }
    return res;
}
