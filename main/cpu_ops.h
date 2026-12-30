#pragma once

#include <stdint.h>
#include "bench_config.h"

/**
 * @brief 64-bit 4x-unrolled CPU solid color fill (32 B/iter) for a w x h block inside stride_px.
 */
void cpu_fill_rgb565(uint16_t *dst, uint32_t stride_px, uint32_t w, uint32_t h, uint16_t color);
void cpu_fill_argb8888(uint32_t *dst, uint32_t stride_px, uint32_t w, uint32_t h, uint32_t color);

/**
 * @brief 32-bit SWAR (SIMD-Within-A-Register) Porter-Duff Source-Over A8 alpha blending
 *        matching production MCU software vector engines (LVGL / ThorVG SW).
 */
void cpu_blend_a8_rgb565(uint16_t *dst, uint32_t stride_px, const uint8_t *mask_a8,
                         uint32_t w, uint32_t h, uint8_t fg_r, uint8_t fg_g, uint8_t fg_b);

void cpu_blend_a8_argb8888(uint32_t *dst, uint32_t stride_px, const uint8_t *mask_a8,
                           uint32_t w, uint32_t h, uint8_t fg_r, uint8_t fg_g, uint8_t fg_b);

/**
 * @brief Reference scalar implementations retained for startup baseline-comparison diagnostics.
 */
void cpu_fill_argb8888_scalar(uint32_t *dst, uint32_t stride_px, uint32_t w, uint32_t h, uint32_t color);
void cpu_blend_a8_rgb565_scalar(uint16_t *dst, uint32_t stride_px, const uint8_t *mask_a8,
                                uint32_t w, uint32_t h, uint8_t fg_r, uint8_t fg_g, uint8_t fg_b);
void cpu_blend_a8_argb8888_scalar(uint32_t *dst, uint32_t stride_px, const uint8_t *mask_a8,
                                  uint32_t w, uint32_t h, uint8_t fg_r, uint8_t fg_g, uint8_t fg_b);
