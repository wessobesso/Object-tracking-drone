#ifndef TONE_LUT_H
#define TONE_LUT_H

// Preview-only shadow-lifting V tone curve. Never apply to detection buffers.
// Scales R/G/B by lut[V]/V so channel ratios are preserved.

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

// Knee below which shadows are lifted (0..255). At/above knee: identity.
#ifndef PREVIEW_TONE_KNEE
#define PREVIEW_TONE_KNEE 140
#endif
// Lift strength 0..128 (0 = off/identity, 64 ≈ moderate shadow lift).
#ifndef PREVIEW_TONE_STRENGTH
#define PREVIEW_TONE_STRENGTH 72
#endif
#ifndef PREVIEW_TONE_ENABLE
#define PREVIEW_TONE_ENABLE 0
#endif

static inline void tone_lut_build(uint8_t lut[256], uint8_t knee, uint8_t strength)
{
    if (knee == 0) knee = 1;
    if (strength > 128) strength = 128;
    for (int v = 0; v < 256; ++v) {
        if (strength == 0 || v >= (int)knee) {
            lut[v] = (uint8_t)v;
            continue;
        }
        // lift = strength * (knee-v)^2 / (knee * 128)
        const int dv = (int)knee - v;
        const int lift = ((int)strength * dv * dv) / ((int)knee * 128);
        int out = v + lift;
        if (out > 255) out = 255;
        lut[v] = (uint8_t)out;
    }
}

// Apply lut in-place to an RGB565 buffer (preview copy only).
static inline void tone_lut_apply_rgb565(uint16_t *pixels, size_t count,
                                         const uint8_t lut[256])
{
    if (!pixels || !lut || count == 0) return;
    for (size_t i = 0; i < count; ++i) {
        const uint16_t p = pixels[i];
        const uint8_t r5 = (uint8_t)((p >> 11) & 31u);
        const uint8_t g6 = (uint8_t)((p >> 5) & 63u);
        const uint8_t b5 = (uint8_t)(p & 31u);
        uint8_t r = (uint8_t)((r5 * 255u + 15u) / 31u);
        uint8_t g = (uint8_t)((g6 * 255u + 31u) / 63u);
        uint8_t b = (uint8_t)((b5 * 255u + 15u) / 31u);
        uint8_t vmax = r > g ? r : g;
        if (b > vmax) vmax = b;
        if (vmax == 0) continue;
        const uint8_t nv = lut[vmax];
        if (nv == vmax) continue;
        // Preserve ratios: channel' = channel * nv / vmax
        uint16_t nr = (uint16_t)(((uint16_t)r * nv + (vmax / 2u)) / vmax);
        uint16_t ng = (uint16_t)(((uint16_t)g * nv + (vmax / 2u)) / vmax);
        uint16_t nb = (uint16_t)(((uint16_t)b * nv + (vmax / 2u)) / vmax);
        if (nr > 255) nr = 255;
        if (ng > 255) ng = 255;
        if (nb > 255) nb = 255;
        const uint16_t r5n = (uint16_t)((nr * 31u + 127u) / 255u);
        const uint16_t g6n = (uint16_t)((ng * 63u + 127u) / 255u);
        const uint16_t b5n = (uint16_t)((nb * 31u + 127u) / 255u);
        pixels[i] = (uint16_t)((r5n << 11) | (g6n << 5) | b5n);
    }
}

#ifdef __cplusplus
}
#endif

#endif
