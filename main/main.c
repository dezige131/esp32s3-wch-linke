/*
 * SPDX-License-Identifier: MIT
 *
 * ESP32-S3 WCH-LinkE Emulator (RISC-V 2-wire RVSWD + USB CDC UART/SDI Bridge)
 */

#include <inttypes.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "rvswd.h"
#include "rvswd_ch32v20x.h"
#include "sdkconfig.h"
#include "wch_linke_proto.h"
#include "wch_linke_usb.h"

static const char *TAG = "MAIN";

#define TARGET_UART_NUM UART_NUM_1

#if CONFIG_WCHLINK_DIAG_ENABLE
// Optional 4 KB diagnostic log ring buffer (readable via '?' on COM port or cmd 81 FE)
#define DIAG_RING_SIZE 4096
static char           s_diag_ring[DIAG_RING_SIZE];
static size_t         s_diag_head = 0;
static size_t         s_diag_used = 0;
static vprintf_like_t s_orig_vprintf = NULL;
static portMUX_TYPE   s_diag_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool  s_req_dump_log = false;

static int diag_vprintf_tee(const char *fmt, va_list ap) {
    char line[256];
    va_list ap_copy;
    va_copy(ap_copy, ap);
    int n = vsnprintf(line, sizeof(line), fmt, ap_copy);
    va_end(ap_copy);

    if (n > 0) {
        size_t len = (size_t)n;
        if (len >= sizeof(line)) {
            len = sizeof(line) - 1;
        }
        portENTER_CRITICAL(&s_diag_mux);
        for (size_t i = 0; i < len; i++) {
            s_diag_ring[s_diag_head] = line[i];
            s_diag_head = (s_diag_head + 1) % DIAG_RING_SIZE;
            if (s_diag_used < DIAG_RING_SIZE) {
                s_diag_used++;
            }
        }
        portEXIT_CRITICAL(&s_diag_mux);
    }

    return s_orig_vprintf ? s_orig_vprintf(fmt, ap) : n;
}

size_t wch_diag_read_log_chunk(size_t offset, char *out, size_t max_len) {
    if (!out || max_len == 0) {
        return 0;
    }
    size_t copied = 0;
    portENTER_CRITICAL(&s_diag_mux);
    if (offset < s_diag_used) {
        size_t avail = s_diag_used - offset;
        copied = (avail > max_len) ? max_len : avail;
        size_t start = (s_diag_head + DIAG_RING_SIZE - s_diag_used + offset) % DIAG_RING_SIZE;
        for (size_t i = 0; i < copied; i++) {
            out[i] = s_diag_ring[(start + i) % DIAG_RING_SIZE];
        }
    }
    portEXIT_CRITICAL(&s_diag_mux);
    return copied;
}

static void dump_diag_log_to_cdc(void) {
    static char copy[DIAG_RING_SIZE];
    size_t len = wch_diag_read_log_chunk(0, copy, sizeof(copy));

    const char *hdr = "\r\n--- WCH-LinkE Diag Log ---\r\n";
    wch_linke_usb_cdc_write((const uint8_t *)hdr, strlen(hdr));
    size_t off = 0;
    while (off < len) {
        size_t chunk = (len - off > 64) ? 64 : (len - off);
        wch_linke_usb_cdc_write((const uint8_t *)&copy[off], chunk);
        off += chunk;
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    const char *ftr = "--- End Log ---\r\n";
    wch_linke_usb_cdc_write((const uint8_t *)ftr, strlen(ftr));
}
#endif // CONFIG_WCHLINK_DIAG_ENABLE

static rvswd_handle_t s_rvswd = {
    .swdio = (gpio_num_t)CONFIG_WCHLINK_GPIO_SWDIO,
    .swclk = (gpio_num_t)CONFIG_WCHLINK_GPIO_SWCLK,
    .nrst  = (CONFIG_WCHLINK_GPIO_NRST >= 0) ? (gpio_num_t)CONFIG_WCHLINK_GPIO_NRST : GPIO_NUM_NC,
    .speed = RVSWD_SPEED_MEDIUM,
};

#if CONFIG_WCHLINK_UART_BRIDGE_ENABLE
typedef struct {
    uint32_t baudrate;
    uint8_t  stop_bits;
    uint8_t  parity;
    uint8_t  data_bits;
} pending_lc_t;

static volatile pending_lc_t s_pending_lc = { 115200, 0, 0, 8 };
static volatile bool         s_lc_dirty = false;
static QueueHandle_t         s_cdc_tx_uart_q = NULL;

// Runs inside tud_task: must remain strictly non-blocking
static void cdc_to_uart_cb(const uint8_t *data, size_t len) {
#if CONFIG_WCHLINK_DIAG_ENABLE
    if (len == 1 && data[0] == '?') {
        s_req_dump_log = true;
        return;
    }
#endif
    if (s_cdc_tx_uart_q && !wch_linke_proto_is_sdi_print_active()) {
        wch_usb_pkt_t pkt;
        size_t off = 0;
        while (off < len) {
            size_t chunk = (len - off > sizeof(pkt.data)) ? sizeof(pkt.data) : (len - off);
            pkt.len = (uint16_t)chunk;
            memcpy(pkt.data, data + off, chunk);
            (void)xQueueSend(s_cdc_tx_uart_q, &pkt, 0);
            off += chunk;
        }
    }
}

// Runs inside tud_task: defer UART reconfiguration to uart_to_cdc_task
static void cdc_line_coding_cb(uint32_t baudrate, uint8_t stop_bits, uint8_t parity, uint8_t data_bits) {
    if (baudrate < 300 || baudrate > 3000000) {
        return;
    }
    s_pending_lc.baudrate  = baudrate;
    s_pending_lc.stop_bits = stop_bits;
    s_pending_lc.parity    = parity;
    s_pending_lc.data_bits = data_bits;
    s_lc_dirty = true;
}

static void apply_pending_line_coding(void) {
    uint32_t baudrate  = s_pending_lc.baudrate;
    uint8_t  stop_bits = s_pending_lc.stop_bits;
    uint8_t  parity    = s_pending_lc.parity;
    uint8_t  data_bits = s_pending_lc.data_bits;

    uart_set_baudrate(TARGET_UART_NUM, baudrate);

    uart_word_length_t wl = UART_DATA_8_BITS;
    if (data_bits == 5)      wl = UART_DATA_5_BITS;
    else if (data_bits == 6) wl = UART_DATA_6_BITS;
    else if (data_bits == 7) wl = UART_DATA_7_BITS;
    uart_set_word_length(TARGET_UART_NUM, wl);

    uart_parity_t par = UART_PARITY_DISABLE;
    if (parity == 1)      par = UART_PARITY_ODD;
    else if (parity == 2) par = UART_PARITY_EVEN;
    uart_set_parity(TARGET_UART_NUM, par);

    uart_stop_bits_t sb = UART_STOP_BITS_1;
    if (stop_bits == 1)      sb = UART_STOP_BITS_1_5;
    else if (stop_bits == 2) sb = UART_STOP_BITS_2;
    uart_set_stop_bits(TARGET_UART_NUM, sb);

    ESP_LOGI(TAG, "UART bridge reconfigured: %" PRIu32 " bps", baudrate);
}

static void uart_to_cdc_task(void *arg) {
    (void)arg;
    uint8_t buf[128];
    wch_usb_pkt_t tx_pkt;

    while (1) {
        if (s_lc_dirty) {
            s_lc_dirty = false;
            apply_pending_line_coding();
        }
#if CONFIG_WCHLINK_DIAG_ENABLE
        if (s_req_dump_log) {
            s_req_dump_log = false;
            dump_diag_log_to_cdc();
        }
#endif
        while (s_cdc_tx_uart_q && xQueueReceive(s_cdc_tx_uart_q, &tx_pkt, 0) == pdTRUE) {
            if (!wch_linke_proto_is_sdi_print_active()) {
                uart_write_bytes(TARGET_UART_NUM, (const char *)tx_pkt.data, tx_pkt.len);
            }
        }
        int n = uart_read_bytes(TARGET_UART_NUM, buf, sizeof(buf), pdMS_TO_TICKS(15));
        if (n > 0 && !wch_linke_proto_is_sdi_print_active()) {
            wch_linke_usb_cdc_write(buf, (size_t)n);
        }
    }
}

static void init_uart_bridge(void) {
    s_cdc_tx_uart_q = xQueueCreate(16, sizeof(wch_usb_pkt_t));
    const uart_config_t uart_cfg = {
        .baud_rate  = 115200,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(TARGET_UART_NUM, 1024, 1024, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(TARGET_UART_NUM, &uart_cfg));
    ESP_ERROR_CHECK(uart_set_pin(TARGET_UART_NUM,
                                 CONFIG_WCHLINK_GPIO_UART_TX,
                                 CONFIG_WCHLINK_GPIO_UART_RX,
                                 UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE));
}
#endif // CONFIG_WCHLINK_UART_BRIDGE_ENABLE

void app_main(void) {
#if CONFIG_WCHLINK_DIAG_ENABLE
    s_orig_vprintf = esp_log_set_vprintf(diag_vprintf_tee);
#endif
    ESP_LOGI(TAG, "=== ESP32-S3 WCH-LinkE Emulator ===");
    ESP_LOGI(TAG, "RVSWD pins: SWDIO=GPIO%d, SWCLK=GPIO%d, NRST=GPIO%d",
             CONFIG_WCHLINK_GPIO_SWDIO, CONFIG_WCHLINK_GPIO_SWCLK, CONFIG_WCHLINK_GPIO_NRST);

    if (rvswd_init(&s_rvswd) != RVSWD_OK) {
        ESP_LOGE(TAG, "RVSWD GPIO init failed!");
        return;
    }

#if CONFIG_WCHLINK_GPIO_LED >= 0
    gpio_reset_pin((gpio_num_t)CONFIG_WCHLINK_GPIO_LED);
    gpio_set_direction((gpio_num_t)CONFIG_WCHLINK_GPIO_LED, GPIO_MODE_OUTPUT);
    gpio_set_level((gpio_num_t)CONFIG_WCHLINK_GPIO_LED, 1);
#endif

    wch_linke_proto_init(&s_rvswd);

#if CONFIG_WCHLINK_UART_BRIDGE_ENABLE
    init_uart_bridge();
    ESP_LOGI(TAG, "UART bridge: TX=GPIO%d -> target RX, RX=GPIO%d <- target TX",
             CONFIG_WCHLINK_GPIO_UART_TX, CONFIG_WCHLINK_GPIO_UART_RX);
    ESP_ERROR_CHECK(wch_linke_usb_init(cdc_to_uart_cb, cdc_line_coding_cb));
#else
    ESP_ERROR_CHECK(wch_linke_usb_init(NULL, NULL));
#endif

    // Core 0 runs protocol & UART bridge; Core 1 runs TinyUSB (prio 5)
    xTaskCreatePinnedToCore(wch_linke_proto_task, "wch_proto", 6144, NULL, 4, NULL, 0);

#if CONFIG_WCHLINK_UART_BRIDGE_ENABLE
    xTaskCreatePinnedToCore(uart_to_cdc_task, "uart_cdc", 4096, NULL, 3, NULL, 0);
#endif

    ESP_LOGI(TAG, "Ready. Connect ESP32-S3 native USB (GPIO19/20) to host PC.");
}
