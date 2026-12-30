#include "cpu_ops.h"
#include <stddef.h>

static inline uint32_t div255(uint32_t x)
{
    x += 128U;
    return (x + (x >> 8)) >> 8;
}

static inline void fill_bytes_u64_unrolled(uint64_t *dst64, uint32_t count64, uint64_t pat64)
{
    uint32_t i = 0;
    uint32_t limit4 = count64 & ~3U;
    for (; i < limit4; i += 4U) {
        dst64[i]      = pat64;
        dst64[i + 1U] = pat64;
        dst64[i + 2U] = pat64;
        dst64[i + 3U] = pat64;
    }
    for (; i < count64; i++) {
        dst64[i] = pat64;
    }
}

void cpu_fill_rgb565(uint16_t *dst, uint32_t stride_px, uint32_t w, uint32_t h, uint16_t color)
{
    const uint32_t pat32 = ((uint32_t)color << 16) | (uint32_t)color;
    const uint64_t pat64 = ((uint64_t)pat32 << 32) | (uint64_t)pat32;

    if (stride_px == w) {
        // Contiguous fast path across all w * h pixels
        uint32_t rem = w * h;
        uint16_t *p = dst;
        if ((((uintptr_t)p & 2U) != 0U) && rem > 0U) {
            *p++ = color;
            rem--;
        }
        if ((((uintptr_t)p & 4U) != 0U) && rem >= 2U) {
            *(uint32_t *)p = pat32;
            p += 2;
            rem -= 2U;
        }
        uint32_t n64 = rem >> 2;
        fill_bytes_u64_unrolled((uint64_t *)p, n64, pat64);
        p += (n64 << 2);
        rem &= 3U;
        if (rem >= 2U) {
            *(uint32_t *)p = pat32;
            p += 2;
            rem -= 2U;
        }
        if (rem > 0U) {
            *p = color;
        }
        return;
    }

    for (uint32_t y = 0; y < h; y++) {
        uint16_t *p = dst + y * stride_px;
        uint32_t rem = w;

        if ((((uintptr_t)p & 2U) != 0U) && rem > 0U) {
            *p++ = color;
            rem--;
        }
        if ((((uintptr_t)p & 4U) != 0U) && rem >= 2U) {
            *(uint32_t *)p = pat32;
            p += 2;
            rem -= 2U;
        }
        uint32_t n64 = rem >> 2;
        fill_bytes_u64_unrolled((uint64_t *)p, n64, pat64);
        p += (n64 << 2);
        rem &= 3U;
        if (rem >= 2U) {
            *(uint32_t *)p = pat32;
            p += 2;
            rem -= 2U;
        }
        if (rem > 0U) {
            *p = color;
        }
    }
}

void cpu_fill_argb8888(uint32_t *dst, uint32_t stride_px, uint32_t w, uint32_t h, uint32_t color)
{
    const uint64_t pat64 = ((uint64_t)color << 32) | (uint64_t)color;

    if (stride_px == w) {
        uint32_t rem = w * h;
        uint32_t *p = dst;
        if ((((uintptr_t)p & 4U) != 0U) && rem > 0U) {
            *p++ = color;
            rem--;
        }
        uint32_t n64 = rem >> 1;
        fill_bytes_u64_unrolled((uint64_t *)p, n64, pat64);
        p += (n64 << 1);
        if ((rem & 1U) != 0U) {
            *p = color;
        }
        return;
    }

    for (uint32_t y = 0; y < h; y++) {
        uint32_t *p = dst + y * stride_px;
        uint32_t rem = w;
        if ((((uintptr_t)p & 4U) != 0U) && rem > 0U) {
            *p++ = color;
            rem--;
        }
        uint32_t n64 = rem >> 1;
        fill_bytes_u64_unrolled((uint64_t *)p, n64, pat64);
        p += (n64 << 1);
        if ((rem & 1U) != 0U) {
            *p = color;
        }
    }
}

void cpu_blend_a8_rgb565(uint16_t *dst, uint32_t stride_px, const uint8_t *mask_a8,
                         uint32_t w, uint32_t h, uint8_t fg_r, uint8_t fg_g, uint8_t fg_b)
{
    // 32-bit SWAR 3-channel parallel RGB565 blend (0x07E0F81F green-spaced layout, as in LVGL)
    const uint16_t fg565 = (uint16_t)(((fg_r & 0xF8U) << 8) | ((fg_g & 0xFCU) << 3) | (fg_b >> 3));
    const uint32_t fg_exp = ((uint32_t)fg565 | ((uint32_t)fg565 << 16)) & 0x07E0F81FU;

    for (uint32_t y = 0; y < h; y++) {
        uint16_t *row = dst + y * stride_px;
        const uint8_t *mrow = mask_a8 + y * w;
        for (uint32_t x = 0; x < w; x++) {
            uint32_t a5 = ((uint32_t)mrow[x] + 4U) >> 3; // 0..32
            if (a5 == 0U) {
                continue;
            }
            if (a5 >= 32U) {
                row[x] = fg565;
                continue;
            }
            uint32_t bg = row[x];
            uint32_t bg_exp = (bg | (bg << 16)) & 0x07E0F81FU;
            uint32_t res = ((fg_exp * a5 + bg_exp * (32U - a5)) >> 5) & 0x07E0F81FU;
            row[x] = (uint16_t)(res | (res >> 16));
        }
    }
}

void cpu_blend_a8_argb8888(uint32_t *dst, uint32_t stride_px, const uint8_t *mask_a8,
                           uint32_t w, uint32_t h, uint8_t fg_r, uint8_t fg_g, uint8_t fg_b)
{
    // 32-bit SWAR dual-channel RB + G parallel ARGB8888 blend (as in ThorVG / LVGL SW)
    const uint32_t fg32  = (0xFFU << 24) | ((uint32_t)fg_r << 16) | ((uint32_t)fg_g << 8) | (uint32_t)fg_b;
    const uint32_t fg_rb = ((uint32_t)fg_r << 16) | (uint32_t)fg_b;
    const uint32_t fg_g32 = (uint32_t)fg_g;

    for (uint32_t y = 0; y < h; y++) {
        uint32_t *row = dst + y * stride_px;
        const uint8_t *mrow = mask_a8 + y * w;
        for (uint32_t x = 0; x < w; x++) {
            uint32_t a = mrow[x];
            if (a == 0U) {
                continue;
            }
            if (a == 255U) {
                row[x] = fg32;
                continue;
            }
            uint32_t a9  = a + (a >> 7); // 1..255 (exact 0..256 scale)
            uint32_t inv = 256U - a9;
            uint32_t bg  = row[x];

            uint32_t bg_rb = bg & 0x00FF00FFU;
            uint32_t bg_g  = (bg >> 8) & 0xFFU;

            uint32_t rb = ((fg_rb * a9 + bg_rb * inv) >> 8) & 0x00FF00FFU;
            uint32_t g  = (fg_g32 * a9 + bg_g * inv) & 0x0000FF00U;
            row[x] = 0xFF000000U | rb | g;
        }
    }
}

// --- Reference scalar loops for startup diagnostic comparison ---

void cpu_fill_argb8888_scalar(uint32_t *dst, uint32_t stride_px, uint32_t w, uint32_t h, uint32_t color)
{
    for (uint32_t y = 0; y < h; y++) {
        uint32_t *row = dst + y * stride_px;
        for (uint32_t x = 0; x < w; x++) {
            row[x] = color;
        }
    }
}

void cpu_blend_a8_rgb565_scalar(uint16_t *dst, uint32_t stride_px, const uint8_t *mask_a8,
                                uint32_t w, uint32_t h, uint8_t fg_r, uint8_t fg_g, uint8_t fg_b)
{
    const uint32_t fr5 = fg_r >> 3;
    const uint32_t fg6 = fg_g >> 2;
    const uint32_t fb5 = fg_b >> 3;
    const uint16_t fg565 = (uint16_t)((fr5 << 11) | (fg6 << 5) | fb5);

    for (uint32_t y = 0; y < h; y++) {
        uint16_t *row = dst + y * stride_px;
        const uint8_t *mrow = mask_a8 + y * w;
        for (uint32_t x = 0; x < w; x++) {
            uint32_t a = mrow[x];
            if (a == 0U) continue;
            if (a == 255U) { row[x] = fg565; continue; }
            uint32_t bg = row[x];
            uint32_t inv_a = 255U - a;
            uint32_t r = div255(fr5 * a + ((bg >> 11) & 0x1FU) * inv_a);
            uint32_t g = div255(fg6 * a + ((bg >> 5) & 0x3FU) * inv_a);
            uint32_t b = div255(fb5 * a + (bg & 0x1FU) * inv_a);
            row[x] = (uint16_t)((r << 11) | (g << 5) | b);
        }
    }
}

void cpu_blend_a8_argb8888_scalar(uint32_t *dst, uint32_t stride_px, const uint8_t *mask_a8,
                                  uint32_t w, uint32_t h, uint8_t fg_r, uint8_t fg_g, uint8_t fg_b)
{
    const uint32_t fg32 = (0xFFU << 24) | ((uint32_t)fg_r << 16) | ((uint32_t)fg_g << 8) | (uint32_t)fg_b;
    for (uint32_t y = 0; y < h; y++) {
        uint32_t *row = dst + y * stride_px;
        const uint8_t *mrow = mask_a8 + y * w;
        for (uint32_t x = 0; x < w; x++) {
            uint32_t a = mrow[x];
            if (a == 0U) continue;
            if (a == 255U) { row[x] = fg32; continue; }
            uint32_t bg = row[x];
            uint32_t inv_a = 255U - a;
            uint32_t r = div255((uint32_t)fg_r * a + ((bg >> 16) & 0xFFU) * inv_a);
            uint32_t g = div255((uint32_t)fg_g * a + ((bg >> 8) & 0xFFU) * inv_a);
            uint32_t b = div255((uint32_t)fg_b * a + (bg & 0xFFU) * inv_a);
            row[x] = (0xFFU << 24) | (r << 16) | (g << 8) | b;
        }
    }
}
