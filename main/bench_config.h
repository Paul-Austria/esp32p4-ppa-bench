#pragma once

#include <stdint.h>
#include <stdbool.h>

// Cache-line alignment required by ESP32-P4 L1/L2 caches and PPA 2D-DMA
#define BENCH_CACHE_LINE_BYTES  64U

// Framebuffer dimensions
// PSRAM uses a full 800x480 framebuffer (matches Section III Table I: stride S = 800 px).
// Internal SRAM (768 KB HP L2MEM) cannot hold a full 800x480x4 (1.54 MB) framebuffer,
// so SRAM tests use an 800x64 band (200 KB ARGB8888) for spans and blocks up to h=64,
// plus an optional tight 256x256 tile buffer (stride = w) for large square blocks.
#define BENCH_FB_STRIDE_PX      800U
#define BENCH_PSRAM_FB_H_PX     480U
#define BENCH_SRAM_BAND_H_PX    64U
#define BENCH_MAX_TILE_DIM_PX   256U
#define BENCH_PSRAM_MAX_W_PX    800U
#define BENCH_PSRAM_MAX_H_PX    480U

// Measurement protocol (Hoefler & Belli 2015: warm-up + repeated runs)
// Uses 100 measured runs for N <= 32,768 and 30 measured runs for large >32k buffers (IQR < 0.3%)
#define BENCH_WARMUP_ITERS          10U
#define BENCH_MEASURED_ITERS        100U
#define BENCH_MEASURED_ITERS_LARGE  30U
#define BENCH_LARGE_PIXEL_THRESH    32768U

// Fixed test foreground/fill color (ARGB8888: A=0xFF, R=0x3A, G=0x7F, B=0xD5)
#define BENCH_COLOR_A           0xFFU
#define BENCH_COLOR_R           0x3AU
#define BENCH_COLOR_G           0x7FU
#define BENCH_COLOR_B           0xD5U
#define BENCH_COLOR_ARGB8888    ((BENCH_COLOR_A << 24) | (BENCH_COLOR_R << 16) | (BENCH_COLOR_G << 8) | BENCH_COLOR_B)
#define BENCH_COLOR_RGB565      ((uint16_t)(((BENCH_COLOR_R & 0xF8U) << 8) | ((BENCH_COLOR_G & 0xFCU) << 3) | (BENCH_COLOR_B >> 3)))

typedef enum {
    BENCH_FMT_RGB565 = 0,
    BENCH_FMT_ARGB8888 = 1,
} bench_pixel_fmt_t;

typedef enum {
    BENCH_MEM_SRAM = 0,
    BENCH_MEM_PSRAM = 1,
} bench_mem_tier_t;

typedef enum {
    BENCH_OP_FILL = 0,
    BENCH_OP_BLEND_A8 = 1,
} bench_op_t;

typedef enum {
    BENCH_GEOM_SPAN = 0,       // Horizontal w x 1 spans (multi-span loop if N > 800)
    BENCH_GEOM_BLOCK_2D = 1,   // Compact 2D w x h blocks inside stride S = 800
    BENCH_GEOM_TIGHT_TILE = 2, // Compact 2D w x h blocks with tight stride S = w (tile buffer)
} bench_geom_t;

typedef struct {
    uint32_t w;
    uint32_t h;
    uint32_t repeat_rows; // >1 only for multi-span batches when N > 800 (each call is w x 1)
} bench_shape_t;

static inline uint32_t bench_fmt_bpp(bench_pixel_fmt_t fmt)
{
    return (fmt == BENCH_FMT_RGB565) ? 2U : 4U;
}

static inline const char *bench_fmt_str(bench_pixel_fmt_t fmt)
{
    return (fmt == BENCH_FMT_RGB565) ? "RGB565" : "ARGB8888";
}

static inline const char *bench_mem_str(bench_mem_tier_t mem)
{
    return (mem == BENCH_MEM_SRAM) ? "SRAM" : "PSRAM";
}

static inline const char *bench_op_str(bench_op_t op)
{
    return (op == BENCH_OP_FILL) ? "fill" : "blend_a8";
}

static inline const char *bench_geom_str(bench_geom_t geom)
{
    switch (geom) {
    case BENCH_GEOM_SPAN:       return "span_wx1";
    case BENCH_GEOM_BLOCK_2D:   return "block_2d";
    case BENCH_GEOM_TIGHT_TILE: return "tile_tight";
    default:                    return "unknown";
    }
}

static inline uint32_t bench_align_up(uint32_t val, uint32_t align)
{
    return (val + (align - 1U)) & ~(align - 1U);
}
