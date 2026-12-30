#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_cpu.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_clk_tree.h"
#include "esp_chip_info.h"
#include "esp_log.h"

#include "bench_config.h"
#include "cpu_ops.h"
#include "ppa_bench.h"

static const char *TAG = "main_bench";

// Prevent dead-code elimination on CPU baseline buffers
static volatile uint32_t g_sink = 0;

// 1) Horizontal spans (w x 1; for N > 800, repeat_rows consecutive 800x1 span calls)
static const bench_shape_t k_span_shapes[] = {
    {  16, 1,   1 },  // N =      16
    {  32, 1,   1 },  // N =      32
    {  64, 1,   1 },  // N =      64
    { 128, 1,   1 },  // N =     128
    { 256, 1,   1 },  // N =     256
    { 512, 1,   1 },  // N =     512
    { 800, 1,   1 },  // N =     800
    { 800, 1,   2 },  // N =   1,600 (2 spans)
    { 800, 1,   4 },  // N =   3,200 (4 spans)
    { 800, 1,   8 },  // N =   6,400 (8 spans)
    { 800, 1,  16 },  // N =  12,800 (16 spans)
    { 800, 1,  32 },  // N =  25,600 (32 spans)
    { 800, 1,  64 },  // N =  51,200 (64 spans; max in SRAM 64-row band)
    { 800, 1, 128 },  // N = 102,400 (128 spans; PSRAM post-L2 for both RGB565 & ARGB8888)
};

// 2) Compact 2D blocks (w x h), refined around break-evens and extended up to full 800x480 WVGA
static const bench_shape_t k_block_shapes[] = {
    {   4,   4, 1 },  // N =      16
    {   8,   4, 1 },  // N =      32
    {   8,   8, 1 },  // N =      64
    {  16,   8, 1 },  // N =     128
    {  16,  16, 1 },  // N =     256
    {  24,  16, 1 },  // N =     384 (refined near 512)
    {  32,  16, 1 },  // N =     512
    {  28,  28, 1 },  // N =     784 (refined near 1,024 blend break-even)
    {  32,  32, 1 },  // N =   1,024
    {  48,  32, 1 },  // N =   1,536 (refined near SWAR blend break-even)
    {  64,  32, 1 },  // N =   2,048
    {  64,  64, 1 },  // N =   4,096
    { 128,  64, 1 },  // N =   8,192 (max h=64 for SRAM stride-800 band)
    { 128,  96, 1 },  // N =  12,288 (refined near SRAM fill break-even)
    { 128, 128, 1 },  // N =  16,384
    { 192, 128, 1 },  // N =  24,576 (96 kB ARGB8888: just below 128 kB L2)
    { 256, 128, 1 },  // N =  32,768 (128 kB ARGB8888: L2 capacity boundary)
    { 256, 192, 1 },  // N =  49,152 (192 kB ARGB8888: post-L2 cliff; 96 kB RGB565)
    { 256, 256, 1 },  // N =  65,536 (max SRAM tight tile; 128 kB RGB565 L2 boundary)
    { 384, 256, 1 },  // N =  98,304 (192 kB RGB565: crosses 128 kB L2 cliff for RGB565!)
    { 512, 256, 1 },  // N = 131,072 (256 kB RGB565 / 512 kB ARGB8888)
    { 640, 384, 1 },  // N = 245,760 (480 kB RGB565 / 960 kB ARGB8888)
    { 800, 480, 1 },  // N = 384,000 (full 800x480 WVGA framebuffer: 750 kB / 1.50 MB)
};

typedef struct {
    uint32_t median;
    uint32_t q1;
    uint32_t q3;
    uint32_t iqr;
    uint32_t min;
    uint32_t max;
} stats_u32_t;

static int cmp_u32(const void *a, const void *b)
{
    uint32_t va = *(const uint32_t *)a;
    uint32_t vb = *(const uint32_t *)b;
    return (va > vb) - (va < vb);
}

static stats_u32_t compute_stats(uint32_t *arr, uint32_t n)
{
    qsort(arr, n, sizeof(uint32_t), cmp_u32);
    stats_u32_t s;
    s.min    = arr[0];
    s.max    = arr[n - 1U];
    s.q1     = arr[n / 4U];
    s.median = arr[n / 2U];
    s.q3     = arr[(3U * n) / 4U];
    s.iqr    = s.q3 - s.q1;
    return s;
}

static void init_a8_mask(uint8_t *mask, uint32_t size)
{
    for (uint32_t i = 0; i < size; i++) {
        uint32_t m = i & 0xFFU;
        mask[i] = (uint8_t)((m == 0U) ? 128U : m);
    }
}

static void init_fb_pattern(void *buf, uint32_t bytes)
{
    uint8_t *p = (uint8_t *)buf;
    for (uint32_t i = 0; i < bytes; i++) {
        p[i] = (uint8_t)((i * 37U + 13U) & 0xFFU);
    }
}

static void run_baseline_sanity_check(uint32_t cpu_freq_mhz)
{
    const uint32_t n_iters = 30U;
    static uint32_t cyc_a[30], cyc_b[30], cyc_c[30];

    // 1. Compare Scalar vs. SWAR A8 Blending on 64x64 (4,096 px) in internal SRAM
    const uint32_t w = 64U, h = 64U, px = w * h;
    uint32_t *sram_fb = (uint32_t *)heap_caps_aligned_calloc(64, 1, px * 4U, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    uint8_t  *sram_m  = (uint8_t  *)heap_caps_aligned_calloc(64, 1, px,      MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (sram_fb && sram_m) {
        init_fb_pattern(sram_fb, px * 4U);
        init_a8_mask(sram_m, px);

        for (uint32_t i = 0; i < 5U + n_iters; i++) {
            uint32_t t0 = esp_cpu_get_cycle_count();
            cpu_blend_a8_rgb565_scalar((uint16_t *)sram_fb, w, sram_m, w, h, BENCH_COLOR_R, BENCH_COLOR_G, BENCH_COLOR_B);
            uint32_t t1 = esp_cpu_get_cycle_count();
            g_sink ^= sram_fb[0];
            if (i >= 5U) cyc_a[i - 5U] = t1 - t0;
        }
        for (uint32_t i = 0; i < 5U + n_iters; i++) {
            uint32_t t0 = esp_cpu_get_cycle_count();
            cpu_blend_a8_rgb565((uint16_t *)sram_fb, w, sram_m, w, h, BENCH_COLOR_R, BENCH_COLOR_G, BENCH_COLOR_B);
            uint32_t t1 = esp_cpu_get_cycle_count();
            g_sink ^= sram_fb[0];
            if (i >= 5U) cyc_b[i - 5U] = t1 - t0;
        }
        stats_u32_t sa565 = compute_stats(cyc_a, n_iters);
        stats_u32_t sb565 = compute_stats(cyc_b, n_iters);
        printf("# BASELINE_CHECK,SRAM_64x64_BLEND_RGB565,scalar_cyc_per_px=%.2f,swar_cyc_per_px=%.2f,swar_speedup=%.2fx\n",
               (double)sa565.median / px, (double)sb565.median / px, (double)sa565.median / (double)sb565.median);

        for (uint32_t i = 0; i < 5U + n_iters; i++) {
            uint32_t t0 = esp_cpu_get_cycle_count();
            cpu_blend_a8_argb8888_scalar(sram_fb, w, sram_m, w, h, BENCH_COLOR_R, BENCH_COLOR_G, BENCH_COLOR_B);
            uint32_t t1 = esp_cpu_get_cycle_count();
            g_sink ^= sram_fb[0];
            if (i >= 5U) cyc_a[i - 5U] = t1 - t0;
        }
        for (uint32_t i = 0; i < 5U + n_iters; i++) {
            uint32_t t0 = esp_cpu_get_cycle_count();
            cpu_blend_a8_argb8888(sram_fb, w, sram_m, w, h, BENCH_COLOR_R, BENCH_COLOR_G, BENCH_COLOR_B);
            uint32_t t1 = esp_cpu_get_cycle_count();
            g_sink ^= sram_fb[0];
            if (i >= 5U) cyc_b[i - 5U] = t1 - t0;
        }
        stats_u32_t sa8888 = compute_stats(cyc_a, n_iters);
        stats_u32_t sb8888 = compute_stats(cyc_b, n_iters);
        printf("# BASELINE_CHECK,SRAM_64x64_BLEND_ARGB8888,scalar_cyc_per_px=%.2f,swar_cyc_per_px=%.2f,swar_speedup=%.2fx\n",
               (double)sa8888.median / px, (double)sb8888.median / px, (double)sa8888.median / (double)sb8888.median);
    }
    if (sram_fb) heap_caps_free(sram_fb);
    if (sram_m)  heap_caps_free(sram_m);

    // 2. Compare Scalar 32-bit vs. Unrolled 64-bit vs. Newlib memset() on 256x256 ARGB8888 (256 KB > 128 KB L2) in PSRAM
    const uint32_t p_bytes = 256U * 256U * 4U;
    uint32_t *psram_fb = (uint32_t *)heap_caps_aligned_calloc(64, 1, p_bytes, MALLOC_CAP_DMA | MALLOC_CAP_SPIRAM);
    if (psram_fb) {
        init_fb_pattern(psram_fb, p_bytes);
        for (uint32_t i = 0; i < 5U + n_iters; i++) {
            uint32_t t0 = esp_cpu_get_cycle_count();
            cpu_fill_argb8888_scalar(psram_fb, 256U, 256U, 256U, BENCH_COLOR_ARGB8888);
            uint32_t t1 = esp_cpu_get_cycle_count();
            g_sink ^= psram_fb[0];
            if (i >= 5U) cyc_a[i - 5U] = t1 - t0;
        }
        for (uint32_t i = 0; i < 5U + n_iters; i++) {
            uint32_t t0 = esp_cpu_get_cycle_count();
            cpu_fill_argb8888(psram_fb, 256U, 256U, 256U, BENCH_COLOR_ARGB8888);
            uint32_t t1 = esp_cpu_get_cycle_count();
            g_sink ^= psram_fb[0];
            if (i >= 5U) cyc_b[i - 5U] = t1 - t0;
        }
        for (uint32_t i = 0; i < 5U + n_iters; i++) {
            uint32_t t0 = esp_cpu_get_cycle_count();
            memset(psram_fb, 0x7FU, p_bytes);
            uint32_t t1 = esp_cpu_get_cycle_count();
            g_sink ^= psram_fb[0];
            if (i >= 5U) cyc_c[i - 5U] = t1 - t0;
        }
        stats_u32_t fa = compute_stats(cyc_a, n_iters);
        stats_u32_t fb = compute_stats(cyc_b, n_iters);
        stats_u32_t fc = compute_stats(cyc_c, n_iters);
        double us_a = (double)fa.median / cpu_freq_mhz;
        double us_b = (double)fb.median / cpu_freq_mhz;
        double us_c = (double)fc.median / cpu_freq_mhz;
        printf("# BASELINE_CHECK,PSRAM_256x256_FILL_ARGB8888,scalar_us=%.2f (%.1f MB/s),u64_unrolled_us=%.2f (%.1f MB/s),memset_us=%.2f (%.1f MB/s)\n",
               us_a, (double)p_bytes / us_a, us_b, (double)p_bytes / us_b, us_c, (double)p_bytes / us_c);
        heap_caps_free(psram_fb);
    }
    fflush(stdout);
}

static void execute_cpu_op(void *fb, uint8_t *mask_a8, uint32_t pic_w, uint32_t pic_h,
                           uint32_t w, uint32_t h, uint32_t rep,
                           bench_pixel_fmt_t fmt, bench_op_t op)
{
    for (uint32_t r = 0; r < rep; r++) {
        uint32_t y_off = (rep > 1U) ? (r % pic_h) : 0U;
        if (fmt == BENCH_FMT_RGB565) {
            uint16_t *dst = ((uint16_t *)fb) + y_off * pic_w;
            if (op == BENCH_OP_FILL) {
                cpu_fill_rgb565(dst, pic_w, w, h, BENCH_COLOR_RGB565);
            } else {
                cpu_blend_a8_rgb565(dst, pic_w, mask_a8, w, h, BENCH_COLOR_R, BENCH_COLOR_G, BENCH_COLOR_B);
            }
        } else {
            uint32_t *dst = ((uint32_t *)fb) + y_off * pic_w;
            if (op == BENCH_OP_FILL) {
                cpu_fill_argb8888(dst, pic_w, w, h, BENCH_COLOR_ARGB8888);
            } else {
                cpu_blend_a8_argb8888(dst, pic_w, mask_a8, w, h, BENCH_COLOR_R, BENCH_COLOR_G, BENCH_COLOR_B);
            }
        }
    }
}

static void run_single_case(ppa_bench_ctx_t *ppa_ctx,
                            void *fb, uint32_t fb_size,
                            uint8_t *mask_a8, uint32_t mask_capacity_bytes,
                            uint32_t pic_w, uint32_t pic_h,
                            bench_mem_tier_t mem,
                            bench_pixel_fmt_t fmt,
                            bench_op_t op,
                            bench_geom_t geom,
                            const bench_shape_t *shape,
                            uint32_t cpu_freq_mhz)
{
    static uint32_t cpu_cyc[BENCH_MEASURED_ITERS];
    static uint32_t cpu_cold_cyc[BENCH_MEASURED_ITERS];
    static uint32_t ppa_tot_cyc[BENCH_MEASURED_ITERS];
    static uint32_t ppa_busy_cyc[BENCH_MEASURED_ITERS];
    static uint32_t ppa_dma_cyc[BENCH_MEASURED_ITERS];
    static uint32_t ppa_blk_cyc[BENCH_MEASURED_ITERS];
    static uint32_t ppa_dirty_cyc[BENCH_MEASURED_ITERS];
    static uint32_t ppa_dirty_busy_cyc[BENCH_MEASURED_ITERS];
    static uint32_t cache_cyc[BENCH_MEASURED_ITERS];

    const uint32_t w = shape->w;
    const uint32_t h = shape->h;
    const uint32_t rep = shape->repeat_rows;
    const uint32_t total_pixels = w * h * rep;

    if (w > pic_w || h > pic_h || (rep > 1U && rep > pic_h)) {
        return; // Shape does not fit in this buffer tier without wrapping
    }
    if (op == BENCH_OP_BLEND_A8 && (mask_a8 == NULL || (w * h) > mask_capacity_bytes)) {
        return; // Mask exceeds contiguous internal SRAM capacity
    }

    const uint32_t n_meas = (total_pixels > BENCH_LARGE_PIXEL_THRESH)
                          ? BENCH_MEASURED_ITERS_LARGE
                          : BENCH_MEASURED_ITERS;
    const uint32_t n_warm = (total_pixels > BENCH_LARGE_PIXEL_THRESH) ? 4U : BENCH_WARMUP_ITERS;

    // --- 1a. Warm-Cache CPU Baseline (SWAR / 64-bit unrolled) ---
    for (uint32_t iter = 0; iter < n_warm + n_meas; iter++) {
        uint32_t t0 = esp_cpu_get_cycle_count();
        execute_cpu_op(fb, mask_a8, pic_w, pic_h, w, h, rep, fmt, op);
        uint32_t t1 = esp_cpu_get_cycle_count();
        g_sink ^= ((const uint32_t *)fb)[0];
        if (iter >= n_warm) {
            cpu_cyc[iter - n_warm] = t1 - t0;
        }
    }

    // --- 1b. Cold-Cache CPU Baseline (invalidate target buffer lines before each timed run) ---
    const uint32_t inv_h = (rep > 1U) ? rep : h;
    for (uint32_t iter = 0; iter < 2U + n_meas; iter++) {
        ppa_bench_invalidate_region(fb, pic_w, inv_h, fmt, op, mask_a8, w);
        uint32_t t0 = esp_cpu_get_cycle_count();
        execute_cpu_op(fb, mask_a8, pic_w, pic_h, w, h, rep, fmt, op);
        uint32_t t1 = esp_cpu_get_cycle_count();
        g_sink ^= ((const uint32_t *)fb)[0];
        if (iter >= 2U) {
            cpu_cold_cyc[iter - 2U] = t1 - t0;
        }
    }

    // --- 2. PPA Hardware Offloading (Clean + Blocking + CPU-Dirtied) ---
    for (uint32_t iter = 0; iter < n_warm + n_meas; iter++) {
        ppa_sample_t sample;
        esp_err_t err;
        if (op == BENCH_OP_FILL) {
            err = ppa_bench_run_fill(ppa_ctx, fb, fb_size, pic_w, pic_h, w, h, rep, fmt, &sample);
        } else {
            err = ppa_bench_run_blend_a8(ppa_ctx, fb, fb_size, mask_a8, pic_w, pic_h, w, h, rep, fmt, &sample);
        }
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "PPA error (%s) on %s %s %s %" PRIu32 "x%" PRIu32,
                     esp_err_to_name(err), bench_mem_str(mem), bench_fmt_str(fmt), bench_op_str(op), w, h);
            return;
        }
        if (iter >= n_warm) {
            uint32_t idx = iter - n_warm;
            ppa_tot_cyc[idx]        = sample.total_cyc;
            ppa_busy_cyc[idx]       = sample.busy_cyc;
            ppa_dma_cyc[idx]        = sample.dma_wait_cyc;
            ppa_blk_cyc[idx]        = sample.blocking_cyc;
            ppa_dirty_cyc[idx]      = sample.dirty_tot_cyc;
            ppa_dirty_busy_cyc[idx] = sample.dirty_busy_cyc;
        }
    }

    // --- 3. Isolated Worst-Case Row-Band Cache-Sync Cost ---
    for (uint32_t iter = 0; iter < 2U + n_meas; iter++) {
        uint32_t c_sum = 0;
        for (uint32_t r = 0; r < rep; r++) {
            uint32_t y_off = (rep > 1U) ? (r % pic_h) : 0U;
            uint8_t *row_ptr = (uint8_t *)fb + y_off * pic_w * bench_fmt_bpp(fmt);
            c_sum += ppa_bench_measure_cache_sync(row_ptr, pic_w, h, fmt, op, mask_a8, w);
        }
        if (iter >= 2U) {
            cache_cyc[iter - 2U] = c_sum;
        }
    }

    stats_u32_t st_cpu        = compute_stats(cpu_cyc, n_meas);
    stats_u32_t st_cpu_cold   = compute_stats(cpu_cold_cyc, n_meas);
    stats_u32_t st_tot        = compute_stats(ppa_tot_cyc, n_meas);
    stats_u32_t st_busy       = compute_stats(ppa_busy_cyc, n_meas);
    stats_u32_t st_dma        = compute_stats(ppa_dma_cyc, n_meas);
    stats_u32_t st_blk        = compute_stats(ppa_blk_cyc, n_meas);
    stats_u32_t st_dirty      = compute_stats(ppa_dirty_cyc, n_meas);
    stats_u32_t st_dirty_busy = compute_stats(ppa_dirty_busy_cyc, n_meas);
    stats_u32_t st_cache      = compute_stats(cache_cyc, n_meas);

    double cpu_us        = (double)st_cpu.median        / (double)cpu_freq_mhz;
    double cpu_cold_us   = (double)st_cpu_cold.median   / (double)cpu_freq_mhz;
    double ppa_us        = (double)st_tot.median        / (double)cpu_freq_mhz;
    double busy_us       = (double)st_busy.median       / (double)cpu_freq_mhz;
    double dma_us        = (double)st_dma.median        / (double)cpu_freq_mhz;
    double blk_us        = (double)st_blk.median        / (double)cpu_freq_mhz;
    double dirty_us      = (double)st_dirty.median      / (double)cpu_freq_mhz;
    double dirty_busy_us = (double)st_dirty_busy.median / (double)cpu_freq_mhz;
    double cache_us      = (double)st_cache.median      / (double)cpu_freq_mhz;

    double speedup_lat       = (ppa_us   > 0.0) ? (cpu_us      / ppa_us)   : 0.0;
    double speedup_busy      = (busy_us  > 0.0) ? (cpu_us      / busy_us)  : 0.0;
    double speedup_lat_dirty = (dirty_us > 0.0) ? (cpu_us      / dirty_us) : 0.0;
    double speedup_lat_cold  = (dirty_us > 0.0) ? (cpu_cold_us / dirty_us) : 0.0;

    printf("CSV,%s,%s,%s,%s,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ","
           "%" PRIu32 ",%" PRIu32 ",%.2f,"
           "%" PRIu32 ",%" PRIu32 ",%.2f,"
           "%" PRIu32 ",%.2f,%" PRIu32 ",%.2f,"
           "%" PRIu32 ",%.2f,%" PRIu32 ",%.2f,"
           "%.3f,%.3f,"
           "%" PRIu32 ",%.2f,%" PRIu32 ",%.2f,%" PRIu32 ",%.2f,%.3f,%.3f\n",
           bench_mem_str(mem), bench_fmt_str(fmt), bench_op_str(op), bench_geom_str(geom),
           pic_w, w, h, rep, total_pixels,
           st_cpu.median, st_cpu.iqr, cpu_us,
           st_tot.median, st_tot.iqr, ppa_us,
           st_busy.median, busy_us, st_dma.median, dma_us,
           st_blk.median, blk_us, st_cache.median, cache_us,
           speedup_lat, speedup_busy,
           st_cpu_cold.median, cpu_cold_us,
           st_dirty.median, dirty_us,
           st_dirty_busy.median, dirty_busy_us,
           speedup_lat_dirty, speedup_lat_cold);

    fflush(stdout);
    vTaskDelay(1); // Prevent USB-Serial/JTAG TX buffer concatenation across lines
}

static uint8_t *alloc_sram_mask(uint32_t desired_pixels, uint32_t *out_bytes)
{
    const uint32_t candidates[] = {
        desired_pixels,
        640U * 384U,
        512U * 256U,
        384U * 256U,
        256U * 256U,
    };
    for (size_t i = 0; i < sizeof(candidates) / sizeof(candidates[0]); i++) {
        if (candidates[i] > desired_pixels) {
            continue;
        }
        uint32_t bytes = bench_align_up(candidates[i], BENCH_CACHE_LINE_BYTES);
        uint8_t *buf = (uint8_t *)heap_caps_aligned_calloc(
            BENCH_CACHE_LINE_BYTES, 1, bytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
        if (buf != NULL) {
            init_a8_mask(buf, bytes);
            *out_bytes = bytes;
            return buf;
        }
    }
    *out_bytes = 0U;
    return NULL;
}

static void benchmark_task(void *arg)
{
    (void)arg;

    uint32_t cpu_freq_hz = 0;
    esp_clk_tree_src_get_freq_hz(SOC_MOD_CLK_CPU, ESP_CLK_TREE_SRC_FREQ_PRECISION_EXACT, &cpu_freq_hz);
    uint32_t cpu_freq_mhz = (cpu_freq_hz > 0U) ? (cpu_freq_hz / 1000000U) : 360U;

    esp_chip_info_t chip_info;
    esp_chip_info(&chip_info);

    printf("\n# =========================================================================\n");
    printf("# ESP32-P4 PPA Break-Even Microbenchmark Suite v2 (Option B Extended)\n");
    printf("# Chip rev: %d.%d | Cores: %d | CPU: %" PRIu32 " MHz | Pinned Core: %d\n",
           chip_info.revision / 100, chip_info.revision % 100,
           chip_info.cores, cpu_freq_mhz, xPortGetCoreID());
    printf("# Free Internal DMA RAM: %u B (largest block: %u B) | Free PSRAM: %u B\n",
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL),
           (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL),
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_DMA | MALLOC_CAP_SPIRAM));
    printf("# Warmup: %u | Measured: %u (<=32k px) / %u (>32k px) | Cache line: %u B\n",
           BENCH_WARMUP_ITERS, BENCH_MEASURED_ITERS, BENCH_MEASURED_ITERS_LARGE, BENCH_CACHE_LINE_BYTES);
    printf("# =========================================================================\n");

    run_baseline_sanity_check(cpu_freq_mhz);

    ppa_bench_ctx_t ppa_ctx;
    ESP_ERROR_CHECK(ppa_bench_init(&ppa_ctx));

    printf("CSV_HEADER,mem,fmt,op,geom,stride_px,w,h,repeat,pixels,"
           "cpu_med_cyc,cpu_iqr_cyc,cpu_med_us,"
           "ppa_tot_med_cyc,ppa_tot_iqr_cyc,ppa_tot_med_us,"
           "ppa_busy_med_cyc,ppa_busy_med_us,ppa_dma_med_cyc,ppa_dma_med_us,"
           "ppa_blk_med_cyc,ppa_blk_med_us,cache_sync_med_cyc,cache_sync_med_us,"
           "speedup_latency,speedup_cpu_busy,"
           "cpu_cold_med_cyc,cpu_cold_med_us,"
           "ppa_dirty_med_cyc,ppa_dirty_med_us,ppa_dirty_busy_med_cyc,ppa_dirty_busy_med_us,"
           "speedup_lat_dirty,speedup_lat_cold\n");
    fflush(stdout);

    const bench_mem_tier_t  mems[] = { BENCH_MEM_SRAM, BENCH_MEM_PSRAM };
    const bench_pixel_fmt_t fmts[] = { BENCH_FMT_RGB565, BENCH_FMT_ARGB8888 };
    const bench_op_t        ops[]  = { BENCH_OP_FILL, BENCH_OP_BLEND_A8 };

    for (size_t mi = 0; mi < 2; mi++) {
        bench_mem_tier_t mem = mems[mi];
        uint32_t caps = MALLOC_CAP_DMA | ((mem == BENCH_MEM_SRAM) ? MALLOC_CAP_INTERNAL : MALLOC_CAP_SPIRAM);
        uint32_t fb_h = (mem == BENCH_MEM_SRAM) ? BENCH_SRAM_BAND_H_PX : BENCH_PSRAM_FB_H_PX;
        uint32_t max_tile_w = (mem == BENCH_MEM_SRAM) ? BENCH_MAX_TILE_DIM_PX : BENCH_PSRAM_MAX_W_PX;
        uint32_t max_tile_h = (mem == BENCH_MEM_SRAM) ? BENCH_MAX_TILE_DIM_PX : BENCH_PSRAM_MAX_H_PX;

        // Allocate A8 mask in fast internal SRAM (64 KB during SRAM phase; up to 384 KB during PSRAM phase)
        uint32_t desired_mask = (mem == BENCH_MEM_SRAM)
                              ? (BENCH_MAX_TILE_DIM_PX * BENCH_MAX_TILE_DIM_PX)
                              : (BENCH_PSRAM_MAX_W_PX * BENCH_PSRAM_MAX_H_PX);
        uint32_t mask_bytes = 0U;
        uint8_t *mask_a8 = alloc_sram_mask(desired_mask, &mask_bytes);
        printf("# MASK_INFO,tier=%s,sram_mask_bytes=%" PRIu32 "\n", bench_mem_str(mem), mask_bytes);
        fflush(stdout);

        for (size_t fi = 0; fi < 2; fi++) {
            bench_pixel_fmt_t fmt = fmts[fi];
            uint32_t bpp = bench_fmt_bpp(fmt);

            // A) Stride-800 Framebuffer (Full 800x480 in PSRAM, 800x64 band in SRAM)
            uint32_t fb_bytes = bench_align_up(BENCH_FB_STRIDE_PX * fb_h * bpp, BENCH_CACHE_LINE_BYTES);
            void *fb = heap_caps_aligned_calloc(BENCH_CACHE_LINE_BYTES, 1, fb_bytes, caps);
            if (!fb) {
                ESP_LOGE(TAG, "Failed to allocate %s %s FB (%" PRIu32 " B)",
                         bench_mem_str(mem), bench_fmt_str(fmt), fb_bytes);
                continue;
            }
            init_fb_pattern(fb, fb_bytes);

            for (size_t oi = 0; oi < 2; oi++) {
                bench_op_t op = ops[oi];

                for (size_t si = 0; si < sizeof(k_span_shapes) / sizeof(k_span_shapes[0]); si++) {
                    run_single_case(&ppa_ctx, fb, fb_bytes, mask_a8, mask_bytes,
                                    BENCH_FB_STRIDE_PX, fb_h, mem, fmt, op,
                                    BENCH_GEOM_SPAN, &k_span_shapes[si], cpu_freq_mhz);
                }

                for (size_t bi = 0; bi < sizeof(k_block_shapes) / sizeof(k_block_shapes[0]); bi++) {
                    run_single_case(&ppa_ctx, fb, fb_bytes, mask_a8, mask_bytes,
                                    BENCH_FB_STRIDE_PX, fb_h, mem, fmt, op,
                                    BENCH_GEOM_BLOCK_2D, &k_block_shapes[bi], cpu_freq_mhz);
                }
            }
            heap_caps_free(fb);

            // B) Tight Tile Buffer (stride == w): up to 256x256 in SRAM, up to 800x480 in PSRAM
            uint32_t tile_bytes = bench_align_up(max_tile_w * max_tile_h * bpp, BENCH_CACHE_LINE_BYTES);
            void *tile_fb = heap_caps_aligned_calloc(BENCH_CACHE_LINE_BYTES, 1, tile_bytes, caps);
            if (tile_fb) {
                init_fb_pattern(tile_fb, tile_bytes);
                for (size_t oi = 0; oi < 2; oi++) {
                    bench_op_t op = ops[oi];
                    for (size_t bi = 0; bi < sizeof(k_block_shapes) / sizeof(k_block_shapes[0]); bi++) {
                        const bench_shape_t *sh = &k_block_shapes[bi];
                        if (sh->w > max_tile_w || sh->h > max_tile_h) {
                            continue;
                        }
                        run_single_case(&ppa_ctx, tile_fb, tile_bytes, mask_a8, mask_bytes,
                                        sh->w, sh->h, mem, fmt, op,
                                        BENCH_GEOM_TIGHT_TILE, sh, cpu_freq_mhz);
                    }
                }
                heap_caps_free(tile_fb);
            } else {
                ESP_LOGW(TAG, "Skipping tight tile in %s %s (insufficient RAM)",
                         bench_mem_str(mem), bench_fmt_str(fmt));
            }
        }

        if (mask_a8) {
            heap_caps_free(mask_a8);
        }
    }

    printf("# BENCHMARK_COMPLETE (sink=0x%08" PRIx32 ")\n", (uint32_t)g_sink);
    fflush(stdout);

    ppa_bench_deinit(&ppa_ctx);
    vTaskDelete(NULL);
}

void app_main(void)
{
    xTaskCreatePinnedToCore(benchmark_task, "ppa_bench", 8192, NULL, configMAX_PRIORITIES - 2, NULL, 0);
}
