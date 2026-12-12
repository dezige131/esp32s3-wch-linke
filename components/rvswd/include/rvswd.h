/*
 * SPDX-License-Identifier: MIT
 *
 * 2-wire RVSWD physical layer driver for ESP32-S3.
 *
 * Derived from Nicolai Electronics esp32-component-rvswd:
 *   https://github.com/Nicolai-Electronics/esp32-component-rvswd
 * Frame timing and turnaround geometry verified against ch32-tapioca-probe:
 *   - Exact 52-bit RVSWD short-frame wire geometry (14/38 READ, 48/4 WRITE)
 *   - Zero bus contention on target status/padding bits + clean bit-51 STOP
 *   - Push-pull host drive + High-Z target read + 8 us inter-frame guard
 *   - Automatic target-status (OK / BUSY / FAIL) decoding and BUSY retry
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum rvswd_speed {
    RVSWD_SPEED_HIGH   = 1, // ~770 kHz (650 ns half-period)
    RVSWD_SPEED_MEDIUM = 2, // ~525 kHz (950 ns half-period)
    RVSWD_SPEED_LOW    = 3, // ~333 kHz (1500 ns half-period)
} rvswd_speed_t;

typedef enum rvswd_nrst_mode {
    RVSWD_NRST_LOW      = 0,
    RVSWD_NRST_HIGH     = 1,
    RVSWD_NRST_FLOATING = 2,
} rvswd_nrst_mode_t;

typedef struct rvswd_handle {
    gpio_num_t swdio;
    gpio_num_t swclk;
    gpio_num_t nrst;       // GPIO_NUM_NC if unused
    uint32_t half_cycles;  // CPU cycles per half SWCLK period
    rvswd_speed_t speed;
    bool initialized;
    bool bus_active;
    uint8_t last_write_status; // 2-bit target status on last write (0/1=OK, 2=FAIL, 3=BUSY)
    uint8_t last_read_status;  // 2-bit target status on last read  (0/1=OK, 2=FAIL, 3=BUSY)
    uint8_t last_read_tail;    // [4]=parity [3]=park [2:1]=status [0]=pad
} rvswd_handle_t;

typedef enum rvswd_result {
    RVSWD_OK           = 0,
    RVSWD_FAIL         = 1,
    RVSWD_INVALID_ARGS = 2,
    RVSWD_PARITY_ERROR = 3,
    RVSWD_BUSY         = 4,
} rvswd_result_t;

rvswd_result_t rvswd_init(rvswd_handle_t *handle);
void           rvswd_set_speed(rvswd_handle_t *handle, rvswd_speed_t speed);
void           rvswd_acquire(rvswd_handle_t *handle);
void           rvswd_release(rvswd_handle_t *handle);
void           rvswd_set_nrst(rvswd_handle_t *handle, rvswd_nrst_mode_t mode);
void           rvswd_sample_pins(rvswd_handle_t *handle, int *swdio_lvl, int *swclk_lvl);

rvswd_result_t rvswd_reset(rvswd_handle_t *handle);
rvswd_result_t rvswd_write(rvswd_handle_t *handle, uint8_t reg, uint32_t value);
rvswd_result_t rvswd_read(rvswd_handle_t *handle, uint8_t reg, uint32_t *value);

#ifdef __cplusplus
}
#endif
