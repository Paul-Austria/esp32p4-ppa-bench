#include "ppa_bench.h"
#include <string.h>
#include "esp_attr.h"
#include "esp_cache.h"
#include "esp_cpu.h"
#include "esp_timer.h"
#include "esp_log.h"

static const char *TAG = "ppa_bench";

static bool IRAM_ATTR ppa_done_cb(ppa_client_handle_t ppa_client, ppa_event_data_t *event_data, void *user_data)
{
    (void)ppa_client;
    (void)event_data;
    ppa_bench_ctx_t *ctx = (ppa_bench_ctx_t *)user_data;
    ctx->isr_done_cyc = esp_cpu_get_cycle_count();
    ctx->isr_done_us  = esp_timer_get_time();

    BaseType_t high_task_woken = pdFALSE;
    xSemaphoreGiveFromISR(ctx->done_sem, &high_task_woken);
    return (high_task_woken == pdTRUE);
}

static inline void dirty_block_cache_lines(void *dst_buf, uint32_t pic_w, uint32_t y_off,
                                           uint32_t w, uint32_t h, uint32_t bpp,
                                           uint8_t *mask_a8)
{
    const uint32_t row_bytes = w * bpp;
    const uint32_t stride_bytes = pic_w * bpp;
    uint8_t *base = (uint8_t *)dst_buf + y_off * stride_bytes;
    for (uint32_t y = 0; y < h; y++) {
        uint8_t *row = base + y * stride_bytes;
        for (uint32_t b = 0; b < row_bytes; b += BENCH_CACHE_LINE_BYTES) {
            row[b] ^= 0x5AU;
        }
        if (row_bytes > 0U) {
            row[row_bytes - 1U] ^= 0x5AU;
        }
    }
    if (mask_a8 != NULL) {
        const uint32_t mask_len = w * h;
        for (uint32_t i = 0; i < mask_len; i += BENCH_CACHE_LINE_BYTES) {
            uint8_t v = (uint8_t)(mask_a8[i] ^ 0x01U);
            mask_a8[i] = (v == 0U) ? 128U : v;
        }
    }
}

esp_err_t ppa_bench_init(ppa_bench_ctx_t *ctx)
{
    memset(ctx, 0, sizeof(*ctx));
    ctx->done_sem = xSemaphoreCreateBinary();
    if (!ctx->done_sem) {
        return ESP_ERR_NO_MEM;
    }

    ppa_client_config_t fill_cfg = {
        .oper_type = PPA_OPERATION_FILL,
        .max_pending_trans_num = 1,
        .data_burst_length = PPA_DATA_BURST_LENGTH_128,
    };
    esp_err_t err = ppa_register_client(&fill_cfg, &ctx->fill_client);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ppa_register_client(FILL) failed: %s", esp_err_to_name(err));
        return err;
    }

    ppa_client_config_t blend_cfg = {
        .oper_type = PPA_OPERATION_BLEND,
        .max_pending_trans_num = 1,
        .data_burst_length = PPA_DATA_BURST_LENGTH_128,
    };
    err = ppa_register_client(&blend_cfg, &ctx->blend_client);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ppa_register_client(BLEND) failed: %s", esp_err_to_name(err));
        return err;
    }

    ppa_event_callbacks_t cbs = {
        .on_trans_done = ppa_done_cb,
    };
    ESP_ERROR_CHECK(ppa_client_register_event_callbacks(ctx->fill_client, &cbs));
    ESP_ERROR_CHECK(ppa_client_register_event_callbacks(ctx->blend_client, &cbs));
    return ESP_OK;
}

void ppa_bench_deinit(ppa_bench_ctx_t *ctx)
{
    if (ctx->fill_client) {
        ppa_unregister_client(ctx->fill_client);
    }
    if (ctx->blend_client) {
        ppa_unregister_client(ctx->blend_client);
    }
    if (ctx->done_sem) {
        vSemaphoreDelete(ctx->done_sem);
    }
    memset(ctx, 0, sizeof(*ctx));
}

esp_err_t ppa_bench_run_fill(ppa_bench_ctx_t *ctx,
                             void *dst_buf, uint32_t dst_buf_size,
                             uint32_t pic_w, uint32_t pic_h,
                             uint32_t w, uint32_t h, uint32_t repeat_rows,
                             bench_pixel_fmt_t fmt,
                             ppa_sample_t *out_sample)
{
    const uint32_t bpp = bench_fmt_bpp(fmt);
    ppa_fill_oper_config_t cfg = {
        .out = {
            .buffer = dst_buf,
            .buffer_size = dst_buf_size,
            .pic_w = pic_w,
            .pic_h = pic_h,
            .block_offset_x = 0,
            .block_offset_y = 0,
            .fill_cm = (fmt == BENCH_FMT_RGB565) ? PPA_FILL_COLOR_MODE_RGB565 : PPA_FILL_COLOR_MODE_ARGB8888,
        },
        .fill_block_w = w,
        .fill_block_h = h,
        .fill_argb_color = {
            .a = BENCH_COLOR_A,
            .r = BENCH_COLOR_R,
            .g = BENCH_COLOR_G,
            .b = BENCH_COLOR_B,
        },
        .mode = PPA_TRANS_MODE_NON_BLOCKING,
        .user_data = ctx,
    };

    uint32_t total_cyc = 0;
    uint32_t busy_cyc = 0;
    uint32_t dma_wait_cyc = 0;
    int64_t  total_us = 0;

    // 1. Clean-buffer non-blocking run
    for (uint32_t r = 0; r < repeat_rows; r++) {
        cfg.out.block_offset_y = (repeat_rows > 1U) ? (r % pic_h) : 0U;
        xSemaphoreTake(ctx->done_sem, 0);

        int64_t  us0 = esp_timer_get_time();
        uint32_t t0  = esp_cpu_get_cycle_count();
        esp_err_t err = ppa_do_fill(ctx->fill_client, &cfg);
        uint32_t t1  = esp_cpu_get_cycle_count();
        if (err != ESP_OK) {
            return err;
        }

        xSemaphoreTake(ctx->done_sem, portMAX_DELAY);
        uint32_t t2  = ctx->isr_done_cyc;
        int64_t  us2 = ctx->isr_done_us;

        uint32_t call_total = t2 - t0;
        uint32_t call_busy  = t1 - t0;
        total_cyc    += call_total;
        busy_cyc     += call_busy;
        dma_wait_cyc += (call_total > call_busy) ? (call_total - call_busy) : 0U;
        total_us     += (us2 - us0);
    }

    // 2. Blocking cross-check (clean buffer)
    cfg.mode = PPA_TRANS_MODE_BLOCKING;
    uint32_t blk_t0 = esp_cpu_get_cycle_count();
    for (uint32_t r = 0; r < repeat_rows; r++) {
        cfg.out.block_offset_y = (repeat_rows > 1U) ? (r % pic_h) : 0U;
        esp_err_t err = ppa_do_fill(ctx->fill_client, &cfg);
        if (err != ESP_OK) {
            return err;
        }
    }
    uint32_t blk_t1 = esp_cpu_get_cycle_count();

    // 3. CPU-dirtied buffer non-blocking run (interleaved CPU -> PPA realism)
    cfg.mode = PPA_TRANS_MODE_NON_BLOCKING;
    uint32_t dirty_tot_cyc = 0;
    uint32_t dirty_busy_cyc = 0;
    for (uint32_t r = 0; r < repeat_rows; r++) {
        uint32_t y_off = (repeat_rows > 1U) ? (r % pic_h) : 0U;
        cfg.out.block_offset_y = y_off;
        dirty_block_cache_lines(dst_buf, pic_w, y_off, w, h, bpp, NULL);
        xSemaphoreTake(ctx->done_sem, 0);

        uint32_t t0 = esp_cpu_get_cycle_count();
        esp_err_t err = ppa_do_fill(ctx->fill_client, &cfg);
        uint32_t t1 = esp_cpu_get_cycle_count();
        if (err != ESP_OK) {
            return err;
        }
        xSemaphoreTake(ctx->done_sem, portMAX_DELAY);
        uint32_t t2 = ctx->isr_done_cyc;

        dirty_tot_cyc  += (t2 - t0);
        dirty_busy_cyc += (t1 - t0);
    }

    out_sample->total_cyc      = total_cyc;
    out_sample->busy_cyc       = busy_cyc;
    out_sample->dma_wait_cyc   = dma_wait_cyc;
    out_sample->blocking_cyc   = blk_t1 - blk_t0;
    out_sample->dirty_tot_cyc  = dirty_tot_cyc;
    out_sample->dirty_busy_cyc = dirty_busy_cyc;
    out_sample->total_us       = total_us;
    return ESP_OK;
}

esp_err_t ppa_bench_run_blend_a8(ppa_bench_ctx_t *ctx,
                                 void *dst_buf, uint32_t dst_buf_size,
                                 uint8_t *mask_a8,
                                 uint32_t pic_w, uint32_t pic_h,
                                 uint32_t w, uint32_t h, uint32_t repeat_rows,
                                 bench_pixel_fmt_t fmt,
                                 ppa_sample_t *out_sample)
{
    const uint32_t bpp = bench_fmt_bpp(fmt);
    const ppa_blend_color_mode_t fb_cm =
        (fmt == BENCH_FMT_RGB565) ? PPA_BLEND_COLOR_MODE_RGB565 : PPA_BLEND_COLOR_MODE_ARGB8888;

    ppa_blend_oper_config_t cfg = {
        .in_bg = {
            .buffer = dst_buf,
            .pic_w = pic_w,
            .pic_h = pic_h,
            .block_w = w,
            .block_h = h,
            .block_offset_x = 0,
            .block_offset_y = 0,
            .blend_cm = fb_cm,
        },
        .in_fg = {
            .buffer = mask_a8,
            .pic_w = w,
            .pic_h = h,
            .block_w = w,
            .block_h = h,
            .block_offset_x = 0,
            .block_offset_y = 0,
            .blend_cm = PPA_BLEND_COLOR_MODE_A8,
        },
        .out = {
            .buffer = dst_buf,
            .buffer_size = dst_buf_size,
            .pic_w = pic_w,
            .pic_h = pic_h,
            .block_offset_x = 0,
            .block_offset_y = 0,
            .blend_cm = fb_cm,
        },
        .bg_alpha_update_mode = PPA_ALPHA_FIX_VALUE,
        .bg_alpha_fix_val = 255,
        .fg_alpha_update_mode = PPA_ALPHA_NO_CHANGE,
        .fg_fix_rgb_val = {
            .r = BENCH_COLOR_R,
            .g = BENCH_COLOR_G,
            .b = BENCH_COLOR_B,
        },
        .bg_ck_en = false,
        .fg_ck_en = false,
        .mode = PPA_TRANS_MODE_NON_BLOCKING,
        .user_data = ctx,
    };

    uint32_t total_cyc = 0;
    uint32_t busy_cyc = 0;
    uint32_t dma_wait_cyc = 0;
    int64_t  total_us = 0;

    // 1. Clean-buffer non-blocking run
    for (uint32_t r = 0; r < repeat_rows; r++) {
        uint32_t y_off = (repeat_rows > 1U) ? (r % pic_h) : 0U;
        cfg.in_bg.block_offset_y = y_off;
        cfg.out.block_offset_y   = y_off;
        xSemaphoreTake(ctx->done_sem, 0);

        int64_t  us0 = esp_timer_get_time();
        uint32_t t0  = esp_cpu_get_cycle_count();
        esp_err_t err = ppa_do_blend(ctx->blend_client, &cfg);
        uint32_t t1  = esp_cpu_get_cycle_count();
        if (err != ESP_OK) {
            return err;
        }

        xSemaphoreTake(ctx->done_sem, portMAX_DELAY);
        uint32_t t2  = ctx->isr_done_cyc;
        int64_t  us2 = ctx->isr_done_us;

        uint32_t call_total = t2 - t0;
        uint32_t call_busy  = t1 - t0;
        total_cyc    += call_total;
        busy_cyc     += call_busy;
        dma_wait_cyc += (call_total > call_busy) ? (call_total - call_busy) : 0U;
        total_us     += (us2 - us0);
    }

    // 2. Blocking cross-check (clean buffer)
    cfg.mode = PPA_TRANS_MODE_BLOCKING;
    uint32_t blk_t0 = esp_cpu_get_cycle_count();
    for (uint32_t r = 0; r < repeat_rows; r++) {
        uint32_t y_off = (repeat_rows > 1U) ? (r % pic_h) : 0U;
        cfg.in_bg.block_offset_y = y_off;
        cfg.out.block_offset_y   = y_off;
        esp_err_t err = ppa_do_blend(ctx->blend_client, &cfg);
        if (err != ESP_OK) {
            return err;
        }
    }
    uint32_t blk_t1 = esp_cpu_get_cycle_count();

    // 3. CPU-dirtied buffer + dirtied A8 mask non-blocking run
    cfg.mode = PPA_TRANS_MODE_NON_BLOCKING;
    uint32_t dirty_tot_cyc = 0;
    uint32_t dirty_busy_cyc = 0;
    for (uint32_t r = 0; r < repeat_rows; r++) {
        uint32_t y_off = (repeat_rows > 1U) ? (r % pic_h) : 0U;
        cfg.in_bg.block_offset_y = y_off;
        cfg.out.block_offset_y   = y_off;
        dirty_block_cache_lines(dst_buf, pic_w, y_off, w, h, bpp, mask_a8);
        xSemaphoreTake(ctx->done_sem, 0);

        uint32_t t0 = esp_cpu_get_cycle_count();
        esp_err_t err = ppa_do_blend(ctx->blend_client, &cfg);
        uint32_t t1 = esp_cpu_get_cycle_count();
        if (err != ESP_OK) {
            return err;
        }
        xSemaphoreTake(ctx->done_sem, portMAX_DELAY);
        uint32_t t2 = ctx->isr_done_cyc;

        dirty_tot_cyc  += (t2 - t0);
        dirty_busy_cyc += (t1 - t0);
    }

    out_sample->total_cyc      = total_cyc;
    out_sample->busy_cyc       = busy_cyc;
    out_sample->dma_wait_cyc   = dma_wait_cyc;
    out_sample->blocking_cyc   = blk_t1 - blk_t0;
    out_sample->dirty_tot_cyc  = dirty_tot_cyc;
    out_sample->dirty_busy_cyc = dirty_busy_cyc;
    out_sample->total_us       = total_us;
    return ESP_OK;
}

uint32_t ppa_bench_measure_cache_sync(void *dst_buf, uint32_t pic_w, uint32_t h,
                                      bench_pixel_fmt_t fmt, bench_op_t op,
                                      uint8_t *mask_a8, uint32_t w)
{
    const uint32_t bpp = bench_fmt_bpp(fmt);
    const uint32_t ext_len = bench_align_up(pic_w * h * bpp, BENCH_CACHE_LINE_BYTES);
    const uint32_t mask_len = bench_align_up(w * h, BENCH_CACHE_LINE_BYTES);

    uint8_t *p = (uint8_t *)dst_buf;
    for (uint32_t i = 0; i < ext_len; i += BENCH_CACHE_LINE_BYTES) {
        p[i] ^= 0x55U;
    }
    if (op == BENCH_OP_BLEND_A8 && mask_a8 != NULL) {
        for (uint32_t i = 0; i < mask_len; i += BENCH_CACHE_LINE_BYTES) {
            uint8_t v = (uint8_t)(mask_a8[i] ^ 0x01U);
            mask_a8[i] = (v == 0U) ? 128U : v;
        }
    }

    uint32_t t0 = esp_cpu_get_cycle_count();
    if (op == BENCH_OP_FILL) {
        esp_cache_msync(dst_buf, ext_len, ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_INVALIDATE);
    } else {
        esp_cache_msync(dst_buf, ext_len, ESP_CACHE_MSYNC_FLAG_DIR_C2M);
        if (mask_a8 != NULL) {
            esp_cache_msync(mask_a8, mask_len, ESP_CACHE_MSYNC_FLAG_DIR_C2M);
        }
        esp_cache_msync(dst_buf, ext_len, ESP_CACHE_MSYNC_FLAG_DIR_M2C);
    }
    uint32_t t1 = esp_cpu_get_cycle_count();
    return t1 - t0;
}

void ppa_bench_invalidate_region(void *dst_buf, uint32_t pic_w, uint32_t h,
                                 bench_pixel_fmt_t fmt, bench_op_t op,
                                 uint8_t *mask_a8, uint32_t w)
{
    const uint32_t bpp = bench_fmt_bpp(fmt);
    const uint32_t ext_len = bench_align_up(pic_w * h * bpp, BENCH_CACHE_LINE_BYTES);
    esp_cache_msync(dst_buf, ext_len, ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_INVALIDATE);
    if (op == BENCH_OP_BLEND_A8 && mask_a8 != NULL) {
        const uint32_t mask_len = bench_align_up(w * h, BENCH_CACHE_LINE_BYTES);
        esp_cache_msync(mask_a8, mask_len, ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_INVALIDATE);
    }
}
