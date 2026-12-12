/*
 * SPDX-License-Identifier: MIT
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include "rvswd.h"
#include "sdkconfig.h"

#ifdef __cplusplus
extern "C" {
#endif

void wch_linke_proto_init(rvswd_handle_t *rvswd);
void wch_linke_proto_task(void *arg);
bool wch_linke_proto_is_sdi_print_active(void);

#if CONFIG_WCHLINK_DIAG_ENABLE
size_t wch_diag_read_log_chunk(size_t offset, char *out, size_t max_len);
#endif

#ifdef __cplusplus
}
#endif
