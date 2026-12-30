#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "driver/ppa.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "bench_config.h"

typedef struct {
    ppa_client_handle_t fill_client;
    ppa_client_handle_t blend_client;
    SemaphoreHandle_t   done_sem;
    volatile uint32_t   isr_done_cyc;
    volatile int64_t    isr_done_us;
} ppa_bench_ctx_t;

typedef struct {
    uint32_t total_cyc;      // End-to-end latency from call entry to DMA EOF ISR (clean steady-state)
    uint32_t busy_cyc;       // Active CPU cycles spent inside ppa_do_* (cache sync + setup + launch)
    uint32_t dma_wait_cyc;   // Remaining hardware DMA wait cycles while CPU is free
    uint32_t blocking_cyc;   // End-to-end latency in PPA_TRANS_MODE_BLOCKING (cross-check)
    uint32_t dirty_tot_cyc;  // End-to-end latency when target block (+ mask) cache lines are CPU-dirtied
    uint32_t dirty_busy_cyc; // Active CPU cycles inside ppa_do_* when target cache lines are CPU-dirtied
    int64_t  total_us;       // esp_timer_get_time() cross-check
} ppa_sample_t;

esp_err_t ppa_bench_init(ppa_bench_ctx_t *ctx);
void ppa_bench_deinit(ppa_bench_ctx_t *ctx);

esp_err_t ppa_bench_run_fill(ppa_bench_ctx_t *ctx,
                             void *dst_buf, uint32_t dst_buf_size,
                             uint32_t pic_w, uint32_t pic_h,
                             uint32_t w, uint32_t h, uint32_t repeat_rows,
                             bench_pixel_fmt_t fmt,
                             ppa_sample_t *out_sample);

esp_err_t ppa_bench_run_blend_a8(ppa_bench_ctx_t *ctx,
                                 void *dst_buf, uint32_t dst_buf_size,
                                 uint8_t *mask_a8,
                                 uint32_t pic_w, uint32_t pic_h,
                                 uint32_t w, uint32_t h, uint32_t repeat_rows,
                                 bench_pixel_fmt_t fmt,
                                 ppa_sample_t *out_sample);

uint32_t ppa_bench_measure_cache_sync(void *dst_buf, uint32_t pic_w, uint32_t h,
                                      bench_pixel_fmt_t fmt, bench_op_t op,
                                      uint8_t *mask_a8, uint32_t w);

void ppa_bench_invalidate_region(void *dst_buf, uint32_t pic_w, uint32_t h,
                                 bench_pixel_fmt_t fmt, bench_op_t op,
                                 uint8_t *mask_a8, uint32_t w);
