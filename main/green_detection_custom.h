#ifndef GREEN_DETECTION_CUSTOM_H
#define GREEN_DETECTION_CUSTOM_H

// Header-only RGB565 detector for ESP32 camera framebuffers.
// No OpenCV, heap allocation, display, or camera-driver dependency.
// Compile as C++ (Arduino/ESP-IDF C++ component).

#include <stdint.h>
#include <stddef.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>
#ifdef GREEN_DETECT_HOST_TEST
static inline int64_t esp_timer_get_time(void) { return 0; }
#else
#include "esp_timer.h"
#endif

namespace custom_cv {

struct Point { int16_t x, y; };
struct Rect { int16_t x, y, width, height; };
// Laser merge / clamp flags (Detection::reject_flags, Result::laser_reject_flags).
enum {
    LASER_REJECT_NONE = 0,
    LASER_REJECT_MERGED_AREA = 1u << 0,
    LASER_REJECT_MERGED_BOX = 1u << 1,
    LASER_REJECT_MERGED_DENSITY = 1u << 2,
    LASER_REJECT_DUAL_PEAK = 1u << 3,   // merge skipped: two hot cores
    LASER_REJECT_OVERSIZE = 1u << 4,    // dropped after merge validation
    LASER_FLAG_BOX_CLAMPED = 1u << 5    // bbox shrunk to peak core
};

// Why a connected laser region was dropped before becoming a candidate.
enum {
    LASER_FAIL_NONE = 0,
    LASER_FAIL_AREA_MIN = 1,
    LASER_FAIL_AREA_MAX = 2,   // oversized and no salvageable hot peak
    LASER_FAIL_ASPECT = 3,
    LASER_FAIL_DENSITY = 4,
    LASER_FAIL_MEAN = 5,
    LASER_FAIL_PEAK = 6,
    LASER_FAIL_CHROMA = 7,
    LASER_FAIL_MERGE_MIN = 8
};

// One filtered-out laser blob for on-device diagnosis (sample coords).
struct LaserRejectInfo {
    int16_t cx, cy;
    uint16_t area;
    uint8_t peak_v;
    uint8_t density_pct;
    uint8_t chroma;
    uint8_t reason;   // LASER_FAIL_*
};
#define CUSTOM_MAX_LASER_REJECTS 6

// Why the published laser candidate was chosen (Result::laser_select_reason).
enum {
    LASER_SEL_NONE = 0,
    LASER_SEL_BEST_APPEARANCE = 1,
    LASER_SEL_TRACK_NEAR = 2,
    LASER_SEL_TRACK_HOLD = 3,
    LASER_SEL_CONFIRMING = 4,
    LASER_SEL_REACQUIRE = 5
};

struct Detection {
    bool found;
    Rect box;
    Point center;
    uint32_t area;
    uint8_t mean_value;       // laser: peak V (compat); green: mean V
    uint8_t mean_brightness;  // true mean V (laser debug)
    uint16_t chroma_support;  // chromatic-support pixel count
    uint8_t density_pct;      // area*100/(bw*bh)
    uint8_t reject_flags;     // LASER_REJECT_* / LASER_FLAG_*
};
#define CUSTOM_MAX_GREEN_COMPONENTS 8
#define CUSTOM_MAX_LASER_COMPONENTS 8
struct Result {
    Detection green;
    Detection greens[CUSTOM_MAX_GREEN_COMPONENTS];
    uint8_t green_count;
    Detection laser;
    Detection lasers[CUSTOM_MAX_LASER_COMPONENTS];
    uint8_t laser_count;
    int16_t error_x; // green center minus image center; zero if not found
    int16_t error_y;
    float height_cm; // NAN when laser geometry is invalid/not found
    uint8_t laser_select_reason;  // LASER_SEL_*
    uint8_t laser_reject_flags;   // OR of merge/reject flags this frame
    LaserRejectInfo laser_rejects[CUSTOM_MAX_LASER_REJECTS];
    uint8_t laser_reject_count;   // how many filter rejects were recorded
};

static inline void laserRejectPush(Result *r, int cx, int cy, uint32_t area,
                                   uint8_t peak, uint8_t dens, uint8_t chroma,
                                   uint8_t reason) {
    if (!r || r->laser_reject_count >= CUSTOM_MAX_LASER_REJECTS) return;
    LaserRejectInfo &e = r->laser_rejects[r->laser_reject_count++];
    e.cx = (int16_t)cx;
    e.cy = (int16_t)cy;
    e.area = area > 65535u ? (uint16_t)65535u : (uint16_t)area;
    e.peak_v = peak;
    e.density_pct = dens;
    e.chroma = chroma;
    e.reason = reason;
}
struct Config {
    uint32_t min_green_area;
    uint16_t min_green_side;
    uint8_t green_h_min, green_h_max; // OpenCV-style hue scale: 0..179
    uint8_t green_s_min, green_v_min;
    uint8_t laser_s_max, laser_v_min;
    uint32_t max_laser_area;
    // Post-merge floor in sample pixels. Reflections / isolated specs sit
    // around area 5; compact chroma-backed cores start ~13; typical laser
    // disks are >=29 (salvaged blooms report up to max_laser_area).
    uint32_t min_laser_area;
    float baseline_mm;
    float laser_angle_deg;
    float focal_length_mm;
    float pixel_size_mm;
    // Laser blob quality (component filters). Softcap limits how much a single
    // clipped pixel can yank the intensity-weighted centroid.
    uint8_t laser_centroid_softcap;   // weight = min(V, softcap); 0 disables
    uint8_t laser_min_density_pct;    // area*100/(bw*bh) must be >= this
    uint8_t laser_tiny_core_min_area; // min area for chroma-bypass exception
    uint8_t laser_tiny_core_min_peak; // peak V required for that exception
    uint8_t laser_tiny_core_min_mean; // mean V required for that exception
    uint8_t laser_tiny_core_min_density_pct;
    // Reflection / merge safeguards (sample-pixel units).
    uint8_t laser_merge_link_px;      // max gap for fringe merge (was hard-coded 12)
    uint8_t laser_max_box_side;       // max bbox width or height
    uint32_t laser_max_merged_area;   // 0 => 2 * max_laser_area at init
    uint8_t laser_dual_peak_sep_px;   // skip merge if hot centers farther than this
    uint8_t laser_dual_peak_min_v;    // both peaks must be >= this to block merge
};

static inline Config defaultConfig() {
    // Green component limits are scaled for the detector's sampled image size.
    // Include small yellow-green/olive objects under imperfect white balance.
    // Dim green keeps a saturation floor of 70 so gray background stays out.
    // Bright green may be paler: a laser highlight on the object drops
    // saturation without leaving the green hue. That case is handled below.
    // baseline_mm / laser_angle_deg: LEGACY Config values for
    // LASER_HEIGHT_ORIGINAL only (effective B=100.4 ≈ 90*300/269, phi=5.14°).
    // Active height uses LASER_HEIGHT_CORRECTED: mechanical B=90 mm and
    // phi_eff≈10.763° (see laserDistanceMmCorrected). Keep these fields for
    // the restorable original equation; do not treat them as current geometry.
    // A centered dot under the legacy pair is B / tan(5.14 deg) ≈ 1116 mm.
    // In the live image that inward axis runs vertically: closer moves the
    // dot down. The horizontal coordinate barely moves.
    // focal_length_mm: 1.40 mm. The KLT-VM01-GC0308 V1.2 sheet prints both
    // EFL 1.75 mm and HFOV 75.6 deg on a 640x480 sensor. Those two do not
    // agree: 1.75 mm on 3.4 um pixels is a 63.7 deg horizontal field, and
    // that field sweeps the dot most of the way across this frame between
    // 1 m and close to the ground. The printed field angle is the image
    // scale, so f = (320 * 0.0034) / tan(75.6/2) = 1.40 mm.
    // pixel_size_mm: 0.0034 mm, from the GalaxyCore GC0308 datasheet.
    // Laser: keep S max high enough that a pink halo (S>=45) can still sit
    // inside the white component for chromatic support. V min is strict so
    // wood speculars drop out once gain is modest.
    // max_laser_area is for a 320x240 reference frame; init scales it down.
    Config c = {};
    c.min_green_area = 800;
    c.min_green_side = 20;
    c.green_h_min = 28;
    c.green_h_max = 90;
    c.green_s_min = 70;
    c.green_v_min = 35;
    c.laser_s_max = 80;
    c.laser_v_min = 235;
    c.max_laser_area = 150;
    // Sample-pixel floor (not 320-ref scaled). See area survey in comments on
    // min_laser_area: rejects ~5px reflections without cutting real cores.
    c.min_laser_area = 10;
    c.baseline_mm = 100.4f;
    c.laser_angle_deg = 5.14f;
    c.focal_length_mm = 1.40f;
    c.pixel_size_mm = 0.0034f;
    c.laser_centroid_softcap = 245;
    c.laser_min_density_pct = 28;
    // Align chroma-bypass with the post-merge area floor so pinprick
    // reflections (area 3–9) cannot enter the candidate list via tiny-hot.
    c.laser_tiny_core_min_area = 10;
    c.laser_tiny_core_min_peak = 245;
    c.laser_tiny_core_min_mean = 230;
    c.laser_tiny_core_min_density_pct = 40;
    c.laser_merge_link_px = 8;
    c.laser_max_box_side = 24;
    c.laser_max_merged_area = 0; // filled in at detector init
    c.laser_dual_peak_sep_px = 6;
    c.laser_dual_peak_min_v = 230;
    return c;
}

// Rank laser blobs for selection. Does NOT reward tininess (prior formula
// divided by area and let pinprick reflections beat real spots).
static inline float laserAppearanceScore(const Detection &d) {
    if (!d.found || d.area == 0) return -1.0f;
    const float peak = (float)d.mean_value;
    const float area = (float)d.area;
    const float dens = (float)d.density_pct / 100.0f;
    const float chroma_frac = (float)d.chroma_support / area;
    const int bw = d.box.width;
    const int bh = d.box.height;
    const int long_s = bw > bh ? bw : bh;
    const int short_s = bw < bh ? bw : bh;
    const float aspect_ex =
        short_s > 0 ? ((float)long_s / (float)short_s) - 1.0f : 0.0f;
    return peak * sqrtf(area) * (0.40f + 0.60f * dens) *
           (1.0f + 2.0f * chroma_frac) / (1.0f + 0.35f * aspect_ex);
}

// Workspace requirement: visited_bytes >= ceil(width*height/8),
// queue_entries >= width*height (uint16 linear indices; max 65535 pixels),
// optional outside_bytes >= visited_bytes for Phase-A reuse by mask fill.
// Optional class_green (COLOR_GREEN only, Approach 1) prefers internal SRAM.
// Queue lives in PSRAM; visited/outside/class_green prefer internal RAM.
struct Workspace {
    uint8_t *visited;
    size_t visited_bytes;
    uint16_t *queue;
    size_t queue_entries;
    uint8_t *outside;       // snapshot of green Phase-A outside region (may be null)
    size_t outside_bytes;
    bool outside_valid;     // set after green Phase A; cleared by caller as needed
    uint8_t *class_green;   // COLOR_GREEN bits for current frame (may be null)
    size_t class_bytes;
    bool class_green_valid; // set by sample pass before detectFast
};

struct HSV { uint8_t h, s, v; };
static inline HSV rgb565ToHSV(uint16_t p) {
    const float r = ((p >> 11) & 31) * (255.0f / 31.0f);
    const float g = ((p >> 5) & 63) * (255.0f / 63.0f);
    const float b = (p & 31) * (255.0f / 31.0f);
    const float mx = fmaxf(r, fmaxf(g, b));
    const float mn = fminf(r, fminf(g, b));
    const float d = mx - mn;
    float h = 0.0f;
    if (d > 0.0f) {
        if (mx == r) h = 60.0f * fmodf((g - b) / d, 6.0f);
        else if (mx == g) h = 60.0f * (((b - r) / d) + 2.0f);
        else h = 60.0f * (((r - g) / d) + 4.0f);
    }
    if (h < 0.0f) h += 360.0f;
    HSV out;
    out.h = (uint8_t)(h * 0.5f + 0.5f);
    out.s = mx <= 0.0f ? 0 : (uint8_t)(d * 255.0f / mx + 0.5f);
    out.v = (uint8_t)(mx + 0.5f);
    return out;
}

// A green laser on the green object drives the lit pixels toward white.
// Hue stays green while saturation falls. 30/255 is still a visible tint
// (at full scale the channels differ by 30 counts). Dim pixels keep the
// normal floor of 70. A fully clipped core has saturation 0 and hue 0, so
// no saturation change can classify it; that core is filled only when the
// green object surrounds it.
static constexpr uint8_t kLitGreenSMin = 30;
static constexpr uint8_t kLitGreenVMin = 170;
static constexpr uint8_t kEnclosedHighlightV = 150;

static inline bool greenFromHSV(const HSV &x, const Config &c) {
    if (x.h < c.green_h_min || x.h > c.green_h_max || x.v < c.green_v_min) return false;
    if (x.s >= c.green_s_min) return true;
    return x.s >= kLitGreenSMin && x.v >= kLitGreenVMin;
}
static inline bool greenPixel(uint16_t p, const Config &c) {
    return greenFromHSV(rgb565ToHSV(p), c);
}
static inline bool laserRedCore(const HSV &x) {
    // Saturated red/magenta body of the pointer. At low exposure this stays
    // red instead of washing to white — must be in the mask or the box locks
    // onto pale fringe noise beside the real spot.
    return (x.h <= 10 || x.h >= 150) && x.s >= 50 && x.v >= 190;
}

static inline bool laserPixel(uint16_t p, const Config &c) {
    const HSV x = rgb565ToHSV(p);
    if (x.v >= c.laser_v_min && x.s <= c.laser_s_max) return true;
    return laserRedCore(x);
}

static inline bool laserChromaticSupport(uint16_t p) {
    const HSV x = rgb565ToHSV(p);
    return laserRedCore(x) ||
           ((x.h <= 10 || x.h >= 150) && x.s >= 45 && x.v >= 170);
}

enum : uint8_t {
    COLOR_GREEN = 1u,
    COLOR_LASER = 2u,
    COLOR_LASER_CHROMA = 4u
};

// Build once at startup so the frame loop classifies each RGB565 value with
// one byte lookup instead of repeatedly converting it to HSV with floats.
static inline void buildColorLut(uint8_t *lut, const Config &c) {
    if (!lut) return;
    for (uint32_t p = 0; p <= UINT16_MAX; ++p) {
        const HSV x = rgb565ToHSV((uint16_t)p);
        uint8_t flags = 0;
        if (greenFromHSV(x, c)) flags |= COLOR_GREEN;
        if (laserPixel((uint16_t)p, c)) flags |= COLOR_LASER;
        if (laserChromaticSupport((uint16_t)p)) flags |= COLOR_LASER_CHROMA;
        lut[p] = flags;
    }
}

static inline uint8_t rgb565Value(uint16_t p) {
    const uint8_t r = (uint8_t)((((p >> 11) & 31u) * 255u + 15u) / 31u);
    const uint8_t g = (uint8_t)((((p >> 5) & 63u) * 255u + 31u) / 63u);
    const uint8_t b = (uint8_t)(((p & 31u) * 255u + 15u) / 31u);
    const uint8_t rg = r > g ? r : g;
    return rg > b ? rg : b;
}
static inline bool bitGet(const uint8_t *p, uint32_t i) {
    return (p[i >> 3] & (uint8_t)(1u << (i & 7))) != 0;
}
static inline void bitSet(uint8_t *p, uint32_t i) {
    p[i >> 3] |= (uint8_t)(1u << (i & 7));
}
// One division instead of div+mod when decoding a linear index (Option B).
static inline void splitIndex(uint32_t idx, int width, int &x, int &y) {
    y = (int)(idx / (uint32_t)width);
    x = (int)idx - y * width;
}
// Live brightness test for enclosed-highlight growth/fill (no cached V plane).
static inline bool isHighlightPixel(uint16_t p) {
    return rgb565Value(p) >= kEnclosedHighlightV;
}

// Same enclosed-highlight rule as the green component flood, applied to the
// mask the browser draws. Bright pixels the color test cannot call green
// (white core, magenta clip) are painted back only when green surrounds them.
// When ws.outside_valid, reuses green Phase-A outside bits (Option A).
static inline void fillEnclosedHighlights(uint8_t *green_bits, const uint16_t *pixels,
                                          int width, int height, Workspace &ws) {
    const uint32_t n = (uint32_t)width * (uint32_t)height;
    const size_t needed = ((size_t)n + 7u) / 8u;
    if (!green_bits || !pixels || width <= 0 || height <= 0 || n > 0xffffu) return;

    const uint8_t *outside = nullptr;
    if (ws.outside_valid && ws.outside && ws.outside_bytes >= needed) {
        outside = ws.outside;
    } else {
        if (!ws.visited || !ws.queue || ws.visited_bytes < needed ||
            ws.queue_entries < n) return;
        memset(ws.visited, 0, needed);
        uint32_t head = 0, tail = 0;
        auto mark_outside = [&](int x, int y) {
            const uint32_t i = (uint32_t)y * (uint32_t)width + (uint32_t)x;
            if (bitGet(ws.visited, i) || bitGet(green_bits, i)) return;
            bitSet(ws.visited, i);
            if (tail < ws.queue_entries) ws.queue[tail++] = (uint16_t)i;
        };
        for (int x = 0; x < width; ++x) {
            mark_outside(x, 0);
            if (height > 1) mark_outside(x, height - 1);
        }
        for (int y = 1; y < height - 1; ++y) {
            mark_outside(0, y);
            if (width > 1) mark_outside(width - 1, y);
        }
        while (head < tail) {
            const uint32_t idx = ws.queue[head++];
            int x, y;
            splitIndex(idx, width, x, y);
            for (int dy = -1; dy <= 1; ++dy) {
                const int ny = y + dy; if (ny < 0 || ny >= height) continue;
                for (int dx = -1; dx <= 1; ++dx) {
                    if (dx == 0 && dy == 0) continue;
                    const int nx = x + dx; if (nx < 0 || nx >= width) continue;
                    mark_outside(nx, ny);
                }
            }
        }
        outside = ws.visited;
    }

    for (uint32_t i = 0; i < n; ++i) {
        if (bitGet(green_bits, i) || bitGet(outside, i)) continue;
        if (isHighlightPixel(pixels[i])) bitSet(green_bits, i);
    }
}

// Optional per-call green sub-stage times (µs). Laser calls leave these unused.
struct ComponentProfile {
    int64_t phase_a_us;
    int64_t seed_us;
    int64_t growth_us;
};

// Approach 2: 8-connected scanline flood of border-connected non-green pixels.
// Equivalent to the former pixel BFS Phase A; uses ws.queue as a span-seed stack.
//
// Mark-on-discover: each span is fully marked visited when its seed is pushed, so
// every push claims ≥1 previously unmarked pixel. With queue_entries >= width*height
// (enforced by bestComponent), the stack cannot overflow and no seed is dropped.
// Adjacent-row scan over [x1-1, x2+1] preserves diagonal (8) connectivity.
// IsGreen(i) must return true for COLOR_GREEN barriers (Approach 1 bitset or LUT).
template <typename IsGreen>
static inline void phaseAOutsideScanline(int width, int height, Workspace &ws,
                                         IsGreen is_green) {
    uint32_t top = 0;
    auto fillable = [&](uint32_t i) -> bool {
        return !bitGet(ws.visited, i) && !is_green(i);
    };
    // Outside span already marked: recover [x1,x2] via visited && !green.
    // Maximal outside spans on a row are separated by green, so this is exact.
    auto span_bounds = [&](int y, int x_seed, int &x1, int &x2) {
        const uint32_t row = (uint32_t)y * (uint32_t)width;
        x1 = x_seed;
        while (x1 > 0) {
            const uint32_t i = row + (uint32_t)(x1 - 1);
            if (!bitGet(ws.visited, i) || is_green(i)) break;
            --x1;
        }
        x2 = x_seed;
        while (x2 < width - 1) {
            const uint32_t i = row + (uint32_t)(x2 + 1);
            if (!bitGet(ws.visited, i) || is_green(i)) break;
            ++x2;
        }
    };
    // Expand hint to a maximal fillable run, mark it, push leftmost seed.
    // Returns false if hint was already claimed (duplicate discovery).
    auto mark_and_push_span = [&](int y, int x_hint) -> bool {
        const uint32_t row = (uint32_t)y * (uint32_t)width;
        const uint32_t hint = row + (uint32_t)x_hint;
        if (!fillable(hint)) return false;
        int x1 = x_hint;
        while (x1 > 0 && fillable(row + (uint32_t)(x1 - 1))) --x1;
        int x2 = x_hint;
        while (x2 < width - 1 && fillable(row + (uint32_t)(x2 + 1))) ++x2;
        for (int xi = x1; xi <= x2; ++xi) bitSet(ws.visited, row + (uint32_t)xi);
        // Precondition: queue_entries >= width*height; each push marks ≥1 new pixel.
        ws.queue[top++] = (uint16_t)(row + (uint32_t)x1);
        return true;
    };

    // One seed per contiguous fillable border span (corners via top/bottom only).
    auto seed_row_spans = [&](int y) {
        int x = 0;
        const uint32_t row = (uint32_t)y * (uint32_t)width;
        while (x < width) {
            if (fillable(row + (uint32_t)x)) {
                mark_and_push_span(y, x);
                while (x < width && bitGet(ws.visited, row + (uint32_t)x) &&
                       !is_green(row + (uint32_t)x)) ++x;
            } else {
                ++x;
            }
        }
    };
    auto seed_col_spans = [&](int x) {
        int y = 1;
        while (y < height - 1) {
            const uint32_t i = (uint32_t)y * (uint32_t)width + (uint32_t)x;
            if (fillable(i)) {
                mark_and_push_span(y, x);
                while (y < height - 1) {
                    const uint32_t j = (uint32_t)y * (uint32_t)width + (uint32_t)x;
                    if (!bitGet(ws.visited, j) || is_green(j)) break;
                    ++y;
                }
            } else {
                ++y;
            }
        }
    };

    seed_row_spans(0);
    if (height > 1) seed_row_spans(height - 1);
    if (height > 2) {
        seed_col_spans(0);
        if (width > 1) seed_col_spans(width - 1);
    }

    while (top > 0) {
        const uint32_t idx = ws.queue[--top];
        int x, y;
        splitIndex(idx, width, x, y);
        // Seed pixel must already be marked outside (mark-on-discover).
        if (!bitGet(ws.visited, idx) || is_green(idx)) continue;
        int x1 = 0, x2 = 0;
        span_bounds(y, x, x1, x2);

        const int nys[2] = {y - 1, y + 1};
        for (int k = 0; k < 2; ++k) {
            const int ny = nys[k];
            if (ny < 0 || ny >= height) continue;
            const uint32_t nrow = (uint32_t)ny * (uint32_t)width;
            int sx = x1 > 0 ? x1 - 1 : 0;
            const int ex = x2 < width - 1 ? x2 + 1 : width - 1;
            while (sx <= ex) {
                if (fillable(nrow + (uint32_t)sx)) {
                    mark_and_push_span(ny, sx);
                    // Span may extend past ex; skip claimed pixels in the window.
                    while (sx <= ex && !fillable(nrow + (uint32_t)sx)) ++sx;
                } else {
                    ++sx;
                }
            }
        }
    }
}

// Finds the best connected component for a predicate using 8-neighbour connectivity.
// Green Phase A (Approach 2): scanline outside flood; snapshots into ws.outside (A).
// Queue stores uint16 linear indices (Option C); coords via splitIndex (Option B).
// Component growth remains pixel BFS. Highlight growth uses live rgb565Value().
// When ws.class_green_valid, green tests use the internal COLOR_GREEN bitset
// (Approach 1) instead of PSRAM LUT lookups.
template <typename Predicate>
static inline Detection bestComponent(const uint16_t *pixels, int width, int height,
                                      const Config &cfg, Workspace &ws,
                                      Predicate predicate, bool laser_mode,
                                      const uint8_t *support_lut = nullptr,
                                      Detection *components = nullptr,
                                      uint8_t *component_count = nullptr,
                                      uint8_t component_capacity = 0,
                                      ComponentProfile *prof = nullptr,
                                      Result *reject_log = nullptr) {
    Detection best = {};
    if (prof) *prof = {};
    if (laser_mode && reject_log) reject_log->laser_reject_count = 0;
    const uint32_t n = (uint32_t)width * (uint32_t)height;
    const size_t needed_bits = ((size_t)n + 7u) / 8u;
    if (!pixels || width <= 0 || height <= 0 || n > 0xffffu || !ws.visited || !ws.queue ||
        ws.visited_bytes < needed_bits || ws.queue_entries < n) return best;
    memset(ws.visited, 0, needed_bits);
    if (!laser_mode) ws.outside_valid = false;

    const bool use_green_bits = !laser_mode && ws.class_green_valid &&
        ws.class_green && ws.class_bytes >= needed_bits;
    const uint8_t *green_bits = use_green_bits ? ws.class_green : nullptr;
    auto is_green = [&](uint32_t i) -> bool {
        if (use_green_bits) return bitGet(green_bits, i);
        return predicate(pixels[i], cfg);
    };

    // Background is everything non-green that touches the image border.
    // A clipped laser core inside the object does not, so growth can take it
    // back without also taking the laser spot on the floor.
    if (!laser_mode) {
        const int64_t t_a0 = esp_timer_get_time();
        phaseAOutsideScanline(width, height, ws, is_green);
        // Snapshot outside before component floods reuse visited (Option A).
        if (ws.outside && ws.outside_bytes >= needed_bits) {
            memcpy(ws.outside, ws.visited, needed_bits);
            ws.outside_valid = true;
        }
        if (prof) prof->phase_a_us = esp_timer_get_time() - t_a0;
    }

    float best_score = -1.0f;
    const int64_t t_loop0 = esp_timer_get_time();
    int64_t growth_sum_us = 0;
    for (uint32_t seed = 0; seed < n; ++seed) {
        if (bitGet(ws.visited, seed) || !is_green(seed)) continue;
        const int64_t t_g0 = esp_timer_get_time();
        uint32_t head = 0, tail = 0;
        ws.queue[tail++] = (uint16_t)seed; bitSet(ws.visited, seed);
        int minx = width, miny = height, maxx = -1, maxy = -1;
        uint64_t sum_v = 0;
        uint64_t sum_w = 0, sum_wx = 0, sum_wy = 0;
        uint32_t laser_support = 0;
        uint8_t peak_v = 0;
        int peak_x = 0, peak_y = 0;
        // Plateau-stable peak: average of all max-V pixels so BFS order cannot
        // pin the "peak" to an arbitrary edge of a flat saturated core.
        uint64_t peak_sum_x = 0, peak_sum_y = 0;
        uint32_t peak_n = 0;
        while (head < tail) {
            const uint32_t idx = ws.queue[head++];
            int x, y;
            splitIndex(idx, width, x, y);
            const uint8_t vv = rgb565Value(pixels[idx]);
            sum_v += vv;
            if (laser_mode) {
                uint32_t w = vv;
                if (cfg.laser_centroid_softcap != 0 && w > cfg.laser_centroid_softcap)
                    w = cfg.laser_centroid_softcap;
                sum_w += w;
                sum_wx += w * (uint32_t)x;
                sum_wy += w * (uint32_t)y;
                if (vv > peak_v) {
                    peak_v = vv;
                    peak_sum_x = (uint64_t)x;
                    peak_sum_y = (uint64_t)y;
                    peak_n = 1u;
                } else if (vv == peak_v && peak_n > 0u) {
                    peak_sum_x += (uint64_t)x;
                    peak_sum_y += (uint64_t)y;
                    ++peak_n;
                }
                if (support_lut &&
                    (support_lut[pixels[idx]] & COLOR_LASER_CHROMA) != 0) ++laser_support;
            }
            if (x < minx) minx = x;
            if (x > maxx) maxx = x;
            if (y < miny) miny = y;
            if (y > maxy) maxy = y;
            for (int dy = -1; dy <= 1; ++dy) {
                const int ny = y + dy; if (ny < 0 || ny >= height) continue;
                for (int dx = -1; dx <= 1; ++dx) {
                    if (dx == 0 && dy == 0) continue;
                    const int nx = x + dx; if (nx < 0 || nx >= width) continue;
                    const uint32_t ni = (uint32_t)ny * (uint32_t)width + (uint32_t)nx;
                    if (bitGet(ws.visited, ni)) continue;
                    const bool take =
                        is_green(ni) ||
                        (!laser_mode && isHighlightPixel(pixels[ni]));
                    if (!take) continue;
                    bitSet(ws.visited, ni);
                    if (tail < ws.queue_entries) ws.queue[tail++] = (uint16_t)ni;
                }
            }
        }
        growth_sum_us += esp_timer_get_time() - t_g0;
        const uint32_t area = tail;
        const int bw = maxx - minx + 1, bh = maxy - miny + 1;
        if (!area || bw <= 0 || bh <= 0) continue;
        if (laser_mode && peak_n > 0u) {
            peak_x = (int)((peak_sum_x + peak_n / 2u) / peak_n);
            peak_y = (int)((peak_sum_y + peak_n / 2u) / peak_n);
        }
        if (!laser_mode) {
            if (area < cfg.min_green_area || bw < cfg.min_green_side || bh < cfg.min_green_side) continue;
        } else {
            const float aspect = (float)(bw > bh ? bw : bh) / (float)(bw < bh ? bw : bh);
            const uint32_t mean_u = (uint32_t)(sum_v / area);
            const uint32_t box_area = (uint32_t)bw * (uint32_t)bh;
            const uint32_t density_pct =
                box_area ? (area * 100u) / box_area : 0u;
            const int seed_cx = sum_w > 0
                ? (int)((sum_wx + sum_w / 2u) / sum_w) : peak_x;
            const int seed_cy = sum_w > 0
                ? (int)((sum_wy + sum_w / 2u) / sum_w) : peak_y;
            auto fail = [&](uint8_t reason) {
                laserRejectPush(reject_log, seed_cx, seed_cy, area, peak_v,
                                (uint8_t)density_pct,
                                (uint8_t)(laser_support > 255u ? 255u : laser_support),
                                reason);
            };
            // Real laser blooms often exceed max_laser_area on the sample grid
            // while tiny reflections stay under it. Salvage oversized blobs by
            // clamping to a representative core (below) instead of dropping
            // them — that was letting reflections win with cands=1.
            // Keep the growth floor permissive (2) so split laser fringe can
            // enter the list and combine in mergeLaserFragments; the strict
            // min_laser_area floor is applied only after merging.
            const bool hot_peak = peak_v >= cfg.laser_tiny_core_min_peak;
            if (area < 2u) { fail(LASER_FAIL_AREA_MIN); continue; }
            if (aspect > 3.5f) { fail(LASER_FAIL_ASPECT); continue; }
            if (density_pct < cfg.laser_min_density_pct) {
                fail(LASER_FAIL_DENSITY); continue;
            }
            const uint32_t min_mean = area <= 8u ? 185u : 200u;
            if (mean_u < min_mean) { fail(LASER_FAIL_MEAN); continue; }
            if (peak_v < 210u) { fail(LASER_FAIL_PEAK); continue; }
            // Oversized salvage (either path still clamps to max_laser_area):
            //  1) hot-peak: nearly white core (peak >= tiny_core_min_peak).
            //  2) chroma-dense: compact, dense, strongly chromatic red bloom
            //     even when peak is only ~210–244 (screenshot: area~113,
            //     dens~66%, peak~214, chroma≈area). Diffuse / weakly supported
            //     washes still hit AREA_MAX.
            constexpr uint32_t kSalvageMinDensityPct = 50u;
            constexpr uint32_t kSalvageMinChromaPct = 50u; // chroma*100/area
            const bool chroma_dense_salvage =
                density_pct >= kSalvageMinDensityPct &&
                laser_support * 100u >= area * kSalvageMinChromaPct &&
                mean_u >= 200u &&
                peak_v >= 210u;
            bool force_core_clamp = false;
            if (area > cfg.max_laser_area) {
                if (hot_peak || chroma_dense_salvage) {
                    force_core_clamp = true;
                } else {
                    fail(LASER_FAIL_AREA_MAX); continue;
                }
            }
            if (support_lut) {
                // Clipped white cores may lack chroma. Tiny-hot covers pinprick
                // reflections; bright_core covers larger saturated laser blooms
                // that still have a red/magenta halo (absolute chroma floor).
                // Chroma-bypass for compact white cores. With
                // laser_tiny_core_min_area aligned to min_laser_area (10) and
                // the historical <=8 upper bound, this path stays inactive —
                // pinprick reflections must not skip chroma or the area floor.
                const bool tiny_hot_core =
                    cfg.laser_tiny_core_min_area <= 8u &&
                    area >= cfg.laser_tiny_core_min_area &&
                    area <= 8u &&
                    mean_u >= cfg.laser_tiny_core_min_mean &&
                    peak_v >= cfg.laser_tiny_core_min_peak &&
                    density_pct >= cfg.laser_tiny_core_min_density_pct;
                const bool bright_core =
                    !tiny_hot_core &&
                    peak_v >= cfg.laser_tiny_core_min_peak &&
                    mean_u >= 210u &&
                    density_pct >= cfg.laser_min_density_pct;
                if (tiny_hot_core) {
                    // accepted
                } else if (bright_core) {
                    // Prefer a chromatic halo. Fully clipped salvaged blooms
                    // (peak ~255) may have no chroma bits left after wash-out.
                    if (laser_support < 1u &&
                        !(force_core_clamp && peak_v >= 250u)) {
                        fail(LASER_FAIL_CHROMA); continue;
                    }
                } else {
                    const uint32_t min_chroma = area <= 6u ? 1u : 2u;
                    if (laser_support < min_chroma ||
                        laser_support * 100u < area * 2u) {
                        fail(LASER_FAIL_CHROMA); continue;
                    }
                }
            }
        }
        const float mean_v = (float)sum_v / (float)area;
        // Laser center: intensity-weighted centroid (soft-capped). Fall back
        // to peak pixel if weights somehow vanish.
        int16_t cx, cy;
        if (laser_mode && sum_w > 0) {
            cx = (int16_t)((sum_wx + sum_w / 2u) / sum_w);
            cy = (int16_t)((sum_wy + sum_w / 2u) / sum_w);
        } else if (laser_mode) {
            cx = (int16_t)peak_x;
            cy = (int16_t)peak_y;
        } else {
            cx = (int16_t)(minx + (bw - 1) / 2);
            cy = (int16_t)(miny + (bh - 1) / 2);
        }
        uint8_t reject_flags = 0;
        int out_bw = bw, out_bh = bh, out_minx = minx, out_miny = miny;
        uint32_t out_area = area;
        uint32_t out_density = 0;
        if (laser_mode) {
            const uint8_t max_side = cfg.laser_max_box_side ? cfg.laser_max_box_side : 24;
            const bool oversized = area > cfg.max_laser_area;
            // Connected laser+reflection washes / large blooms: clamp the
            // reported box to a core so tracking stays on the real spot (mask
            // still shows the full wash). Hot-peak salvage anchors on the
            // plateau-stable peak; chroma-dense salvage anchors on the
            // intensity centroid so a tiny saturated corner cannot yank the box.
            // Published center always remains the intensity centroid (clamped).
            if (oversized || bw > (int)max_side || bh > (int)max_side) {
                const bool anchor_centroid =
                    oversized && peak_v < cfg.laser_tiny_core_min_peak;
                const int ax = anchor_centroid ? (int)cx : peak_x;
                const int ay = anchor_centroid ? (int)cy : peak_y;
                const int half = (int)max_side / 2;
                int cminx = ax - half;
                int cminy = ay - half;
                int cmaxx = cminx + (int)max_side - 1;
                int cmaxy = cminy + (int)max_side - 1;
                if (cminx < minx) { cmaxx += (minx - cminx); cminx = minx; }
                if (cminy < miny) { cmaxy += (miny - cminy); cminy = miny; }
                if (cmaxx > maxx) { cminx -= (cmaxx - maxx); cmaxx = maxx; }
                if (cmaxy > maxy) { cminy -= (cmaxy - maxy); cmaxy = maxy; }
                if (cminx < minx) cminx = minx;
                if (cminy < miny) cminy = miny;
                out_minx = cminx;
                out_miny = cminy;
                out_bw = cmaxx - cminx + 1;
                out_bh = cmaxy - cminy + 1;
                const uint32_t cap = (uint32_t)out_bw * (uint32_t)out_bh;
                if (out_area > cap) out_area = cap;
                if (out_area > cfg.max_laser_area) out_area = cfg.max_laser_area;
                if (cx < (int16_t)cminx) cx = (int16_t)cminx;
                if (cy < (int16_t)cminy) cy = (int16_t)cminy;
                if (cx > (int16_t)cmaxx) cx = (int16_t)cmaxx;
                if (cy > (int16_t)cmaxy) cy = (int16_t)cmaxy;
                reject_flags |= LASER_FLAG_BOX_CLAMPED;
            }
            const uint32_t box_area = (uint32_t)out_bw * (uint32_t)out_bh;
            out_density = box_area ? (out_area * 100u) / box_area : 0u;
            // Oversized salvage caps reported area into max_laser_area while the
            // clamp box can still be large; that artificially tanks density and
            // then fails merge validation. Keep the pre-clamp component density.
            if (oversized && (reject_flags & LASER_FLAG_BOX_CLAMPED)) {
                const uint32_t pre_box = (uint32_t)bw * (uint32_t)bh;
                const uint32_t pre_dens =
                    pre_box ? (area * 100u) / pre_box : 0u;
                if (out_density < pre_dens) out_density = pre_dens;
            }
        }
        Detection candidate = {};
        candidate.found = true;
        candidate.box = {(int16_t)out_minx, (int16_t)out_miny,
                         (int16_t)out_bw, (int16_t)out_bh};
        candidate.center = {cx, cy};
        candidate.area = out_area;
        candidate.mean_value = (uint8_t)(laser_mode ? peak_v : (mean_v + 0.5f));
        candidate.mean_brightness = (uint8_t)(mean_v + 0.5f);
        candidate.chroma_support = (uint16_t)(laser_mode ? laser_support : 0u);
        candidate.density_pct = (uint8_t)(laser_mode ? out_density : 0u);
        candidate.reject_flags = reject_flags;
        const float score = laser_mode ? laserAppearanceScore(candidate)
                                       : (float)area;
        if (components && component_count && component_capacity) {
            uint8_t pos = 0;
            while (pos < *component_count && components[pos].area >= out_area) ++pos;
            if (pos < component_capacity) {
                uint8_t end = *component_count < component_capacity ? *component_count :
                              (uint8_t)(component_capacity - 1);
                while (end > pos) { components[end] = components[end - 1]; --end; }
                components[pos] = candidate;
                if (*component_count < component_capacity) ++*component_count;
            }
        }
        if (score > best_score) {
            best_score = score;
            best = candidate;
        }
    }
    if (prof) {
        const int64_t loop_us = esp_timer_get_time() - t_loop0;
        prof->growth_us = growth_sum_us;
        prof->seed_us = loop_us > growth_sum_us ? (loop_us - growth_sum_us) : 0;
    }
    return best;
}

// A highlight or a shadow can split one green object into two or three
// components for a frame. Pieces that sit close together are one object.
static inline bool greenFragmentsTouch(const Detection &a, const Detection &b) {
    const int ax2 = a.box.x + a.box.width;
    const int ay2 = a.box.y + a.box.height;
    const int bx2 = b.box.x + b.box.width;
    const int by2 = b.box.y + b.box.height;
    const int gap_x = ax2 <= b.box.x ? b.box.x - ax2 : (bx2 <= a.box.x ? a.box.x - bx2 : 0);
    const int gap_y = ay2 <= b.box.y ? b.box.y - ay2 : (by2 <= a.box.y ? a.box.y - by2 : 0);
    const int aw = a.box.width > a.box.height ? a.box.width : a.box.height;
    const int bw = b.box.width > b.box.height ? b.box.width : b.box.height;
    int link = (aw > bw ? aw : bw) / 3;
    if (link < 8) link = 8;
    return gap_x <= link && gap_y <= link;
}

static inline Detection uniteGreen(const Detection &a, const Detection &b) {
    const int x1 = a.box.x < b.box.x ? a.box.x : b.box.x;
    const int y1 = a.box.y < b.box.y ? a.box.y : b.box.y;
    const int x2 = (a.box.x + a.box.width) > (b.box.x + b.box.width)
                       ? a.box.x + a.box.width : b.box.x + b.box.width;
    const int y2 = (a.box.y + a.box.height) > (b.box.y + b.box.height)
                       ? a.box.y + a.box.height : b.box.y + b.box.height;
    const int bw = x2 - x1;
    const int bh = y2 - y1;
    const uint32_t area = a.area + b.area;
    const float mean = area ? ((float)a.mean_value * (float)a.area +
                               (float)b.mean_value * (float)b.area) / (float)area
                            : 0.0f;
    Detection u = {};
    u.found = true;
    u.box = {(int16_t)x1, (int16_t)y1, (int16_t)bw, (int16_t)bh};
    u.center = {(int16_t)(x1 + (bw - 1) / 2), (int16_t)(y1 + (bh - 1) / 2)};
    u.area = area;
    u.mean_value = (uint8_t)(mean + 0.5f);
    u.mean_brightness = u.mean_value;
    return u;
}

// Nearby fringe / red-core pieces of one laser become one box so the tracker
// does not jump between them frame to frame.
static inline bool laserFragmentsTouch(const Detection &a, const Detection &b,
                                       int link_px) {
    const int ax2 = a.box.x + a.box.width;
    const int ay2 = a.box.y + a.box.height;
    const int bx2 = b.box.x + b.box.width;
    const int by2 = b.box.y + b.box.height;
    const int gap_x = ax2 <= b.box.x ? b.box.x - ax2 : (bx2 <= a.box.x ? a.box.x - bx2 : 0);
    const int gap_y = ay2 <= b.box.y ? b.box.y - ay2 : (by2 <= a.box.y ? a.box.y - by2 : 0);
    if (link_px < 1) link_px = 1;
    return gap_x <= link_px && gap_y <= link_px;
}

static inline Detection uniteLaser(const Detection &a, const Detection &b) {
    const int x1 = a.box.x < b.box.x ? a.box.x : b.box.x;
    const int y1 = a.box.y < b.box.y ? a.box.y : b.box.y;
    const int x2 = (a.box.x + a.box.width) > (b.box.x + b.box.width)
                       ? a.box.x + a.box.width : b.box.x + b.box.width;
    const int y2 = (a.box.y + a.box.height) > (b.box.y + b.box.height)
                       ? a.box.y + a.box.height : b.box.y + b.box.height;
    const int bw = x2 - x1;
    const int bh = y2 - y1;
    const uint32_t area = a.area + b.area;
    const Detection &hot = a.mean_value >= b.mean_value ? a : b;
    const uint32_t mean_sum =
        (uint32_t)a.mean_brightness * a.area + (uint32_t)b.mean_brightness * b.area;
    Detection u = {};
    u.found = true;
    u.box = {(int16_t)x1, (int16_t)y1, (int16_t)bw, (int16_t)bh};
    u.center = hot.center;
    u.area = area;
    u.mean_value = hot.mean_value;
    u.mean_brightness = area ? (uint8_t)(mean_sum / area) : 0;
    u.chroma_support = (uint16_t)(a.chroma_support + b.chroma_support);
    const uint32_t box_area = (uint32_t)bw * (uint32_t)bh;
    u.density_pct = box_area ? (uint8_t)((area * 100u) / box_area) : 0;
    u.reject_flags = (uint8_t)(a.reject_flags | b.reject_flags);
    return u;
}

static inline bool laserMergedLooksValid(const Detection &u, const Config &cfg,
                                         uint8_t *reject_out) {
    uint8_t rej = 0;
    const uint32_t max_area = cfg.laser_max_merged_area
                                  ? cfg.laser_max_merged_area
                                  : (cfg.max_laser_area * 2u);
    const uint8_t max_side = cfg.laser_max_box_side ? cfg.laser_max_box_side : 24;
    if (u.area > max_area) rej |= LASER_REJECT_MERGED_AREA;
    if (u.box.width > (int)max_side || u.box.height > (int)max_side)
        rej |= LASER_REJECT_MERGED_BOX;
    if (u.density_pct < cfg.laser_min_density_pct) rej |= LASER_REJECT_MERGED_DENSITY;
    if (reject_out) *reject_out = rej;
    return rej == 0;
}

static inline void mergeLaserFragments(Result &r, const Config &cfg = defaultConfig()) {
    r.laser_reject_flags = 0;
    r.laser_select_reason = LASER_SEL_NONE;
    const int link = cfg.laser_merge_link_px ? (int)cfg.laser_merge_link_px : 8;
    const int dual_sep = cfg.laser_dual_peak_sep_px ? (int)cfg.laser_dual_peak_sep_px : 6;
    const uint8_t dual_v = cfg.laser_dual_peak_min_v ? cfg.laser_dual_peak_min_v : 230;

    bool merged = true;
    while (merged) {
        merged = false;
        for (uint8_t i = 0; i < r.laser_count && !merged; ++i) {
            for (uint8_t j = i + 1; j < r.laser_count; ++j) {
                if (!laserFragmentsTouch(r.lasers[i], r.lasers[j], link)) continue;

                // Two distinct hot cores (laser + reflection): keep separate.
                const int dx = (int)r.lasers[i].center.x - (int)r.lasers[j].center.x;
                const int dy = (int)r.lasers[i].center.y - (int)r.lasers[j].center.y;
                const int dist2 = dx * dx + dy * dy;
                if (dist2 >= dual_sep * dual_sep &&
                    r.lasers[i].mean_value >= dual_v &&
                    r.lasers[j].mean_value >= dual_v) {
                    r.laser_reject_flags |= LASER_REJECT_DUAL_PEAK;
                    continue;
                }

                Detection u = uniteLaser(r.lasers[i], r.lasers[j]);
                uint8_t rej = 0;
                if (!laserMergedLooksValid(u, cfg, &rej)) {
                    r.laser_reject_flags |= rej;
                    continue;
                }
                r.lasers[i] = u;
                for (uint8_t k = j + 1; k < r.laser_count; ++k) r.lasers[k - 1] = r.lasers[k];
                --r.laser_count;
                merged = true;
                break;
            }
        }
    }

    // Drop leftovers below the sample-pixel area floor and any post-merge
    // monsters that slipped through. Strict min runs here (after fragment
    // unite) so split laser fringe can combine first; tracker association
    // never sees sub-minimum components.
    const uint32_t min_area =
        cfg.min_laser_area ? cfg.min_laser_area : 10u;
    uint8_t w = 0;
    for (uint8_t i = 0; i < r.laser_count; ++i) {
        if (r.lasers[i].area < min_area) {
            laserRejectPush(&r, r.lasers[i].center.x, r.lasers[i].center.y,
                            r.lasers[i].area, r.lasers[i].mean_value,
                            r.lasers[i].density_pct,
                            (uint8_t)(r.lasers[i].chroma_support > 255u
                                          ? 255u
                                          : r.lasers[i].chroma_support),
                            LASER_FAIL_MERGE_MIN);
            continue;
        }
        uint8_t rej = 0;
        if (!laserMergedLooksValid(r.lasers[i], cfg, &rej)) {
            r.laser_reject_flags |= (uint8_t)(rej | LASER_REJECT_OVERSIZE);
            laserRejectPush(&r, r.lasers[i].center.x, r.lasers[i].center.y,
                            r.lasers[i].area, r.lasers[i].mean_value,
                            r.lasers[i].density_pct,
                            (uint8_t)(r.lasers[i].chroma_support > 255u
                                          ? 255u
                                          : r.lasers[i].chroma_support),
                            LASER_FAIL_AREA_MAX);
            continue;
        }
        r.lasers[w++] = r.lasers[i];
    }
    r.laser_count = w;
    if (!r.laser_count) {
        r.laser = {};
        return;
    }
    // Prefer compact luminous cores with chroma — not the hottest pinprick.
    uint8_t best = 0;
    float best_score = laserAppearanceScore(r.lasers[0]);
    for (uint8_t i = 1; i < r.laser_count; ++i) {
        const float s = laserAppearanceScore(r.lasers[i]);
        if (s > best_score) {
            best_score = s;
            best = i;
        }
    }
    r.laser = r.lasers[best];
    r.laser_select_reason = LASER_SEL_BEST_APPEARANCE;
}

static inline void mergeGreenFragments(Result &r) {
    bool merged = true;
    while (merged) {
        merged = false;
        for (uint8_t i = 0; i < r.green_count && !merged; ++i) {
            for (uint8_t j = i + 1; j < r.green_count; ++j) {
                if (!greenFragmentsTouch(r.greens[i], r.greens[j])) continue;
                r.greens[i] = uniteGreen(r.greens[i], r.greens[j]);
                for (uint8_t k = j + 1; k < r.green_count; ++k) r.greens[k - 1] = r.greens[k];
                --r.green_count;
                merged = true;
                break;
            }
        }
    }
    if (!r.green_count) {
        r.green = {};
        return;
    }
    uint8_t best = 0;
    for (uint8_t i = 1; i < r.green_count; ++i) {
        if (r.greens[i].area > r.greens[best].area) best = i;
    }
    r.green = r.greens[best];
}

// ---------------------------------------------------------------------------
// Laser height geometry
// ---------------------------------------------------------------------------
// Physical layout (nadir camera, laser offset along image +Y / "down"):
//
//   • Laser mount is a lateral baseline B from the lens optical axis.
//   • Laser is aimed inward (toward the optical axis) by angle phi from nadir.
//   • Spot ground offset from the optical axis: x = B - Z * tan(phi).
//   • Camera ray angle theta from nadir: tan(theta) = x / Z = B/Z - tan(phi).
//   • Pinhole (project lens model, no undistort in this firmware):
//       tan(theta) = y_down * k * p / f
//     with y_down = spot_y - (height-1)/2  (principal point ≈ image centre;
//     no separate cx/cy calibration exists in-tree).
//   • Rearrange:
//       Z = B / (tan(phi) + y_down * k * p / f)
//
// Sign: closer range increases image Y ("down"), so +y_down adds to tan(phi).
// Distortion: none applied — no cameraMatrix / distCoeffs in this project.
//
// Lens model (from defaultConfig / KLT-VM01-GC0308 notes; do not invent):
//   f = 1.40 mm  (HFOV 75.6° on 640×480, p=3.4 µm → f=(320*p)/tan(37.8°))
//   p = 0.0034 mm (GC0308 datasheet)
//   k = 3        (CIF≈2/3 sensor then detect SAMPLE_STEP 2)
// Sheet also prints EFL 1.75 mm; active image-scale cal in source is 1.40 mm.
//
// Compile-time model select:
#ifndef LASER_HEIGHT_ORIGINAL
#define LASER_HEIGHT_ORIGINAL    0  // legacy B=100.4, phi=5.14 via Config
#endif
#ifndef LASER_HEIGHT_CORRECTED
#define LASER_HEIGHT_CORRECTED   1  // B=90 mm, phi from multi-height fit
#endif
#ifndef LASER_HEIGHT_LEGACY_SCALE
#define LASER_HEIGHT_LEGACY_SCALE 2 // archived single-point scale (pre-geometry fix)
#endif
#ifndef LASER_HEIGHT_ACTIVE
#define LASER_HEIGHT_ACTIVE LASER_HEIGHT_CORRECTED
#endif
// Back-compat aliases for older LASER_MOUNT_* toggles.
#ifndef LASER_MOUNT_ORIGINAL
#define LASER_MOUNT_ORIGINAL   LASER_HEIGHT_ORIGINAL
#endif
#ifndef LASER_MOUNT_REDESIGNED
#define LASER_MOUNT_REDESIGNED LASER_HEIGHT_LEGACY_SCALE
#endif
#ifndef LASER_MOUNT_ACTIVE
#define LASER_MOUNT_ACTIVE     LASER_HEIGHT_ACTIVE
#endif

// ---- ORIGINAL (preserved; do not delete) ----------------------------------
// Legacy effective baseline 100.4 mm (= 90 * 300/269) and phi=5.14° from Config.
// Restore with: #define LASER_HEIGHT_ACTIVE LASER_HEIGHT_ORIGINAL
/*
static inline float laserDistanceMm_ORIGINAL_MOUNT(float spot_y, int height,
                                                   const Config &cfg) {
    if (height <= 0 || cfg.focal_length_mm <= 0.0f) return NAN;
    constexpr float kSensorPixelsPerSample = 3.0f;
    const float pi = 3.14159265358979323846f;
    const float y_down = spot_y - ((float)height - 1.0f) * 0.5f;
    const float tan_phi =
        y_down * kSensorPixelsPerSample * cfg.pixel_size_mm / cfg.focal_length_mm;
    const float denominator =
        tanf(cfg.laser_angle_deg * pi / 180.0f) + tan_phi;
    if (denominator <= 1e-6f) return NAN;
    const float mm = cfg.baseline_mm / denominator;
    if (!isfinite(mm) || mm <= 0.0f || mm >= 10000.0f) return NAN;
    return mm;
}
*/
static inline float laserDistanceMmOriginal(float spot_y, int height,
                                            const Config &cfg) {
    // Live copy of the original mount equation (same math as the commented
    // block above). Kept callable so tests / restore paths stay exact.
    if (height <= 0 || cfg.focal_length_mm <= 0.0f) return NAN;
    constexpr float kSensorPixelsPerSample = 3.0f;
    const float pi = 3.14159265358979323846f;
    const float y_down = spot_y - ((float)height - 1.0f) * 0.5f;
    const float tan_theta =
        y_down * kSensorPixelsPerSample * cfg.pixel_size_mm / cfg.focal_length_mm;
    const float denominator =
        tanf(cfg.laser_angle_deg * pi / 180.0f) + tan_theta;
    if (denominator <= 1e-6f) return NAN;
    const float mm = cfg.baseline_mm / denominator;
    if (!isfinite(mm) || mm <= 0.0f || mm >= 10000.0f) return NAN;
    return mm;
}

// ---- CORRECTED triangulation (mechanical B + fitted phi) ------------------
// Confirmed hardware: B = 90 mm. Mount angle differs from the nominal 5.15°.
//
// Field points (actual Z vs then-shipping software display, which applied the
// legacy 448→300 scale on top of laserDistanceMmOriginal):
//   actual 200 → display 165 ; actual 400 → 540 ; actual 500 → 851
// Recovered sample y_down by inverting that display path, then least-squares
// fit of phi with B=90 and the project lens (f=1.40, p=0.0034, k=3):
//   phi_eff ≈ 10.763°
//
// Long-range residual (post-geometry, not a re-fit of phi/B/f):
//   Below ~500 mm the geometry reads accurately in recent physical tests.
//   At actual 500 mm the raw triangulation reads ~520 mm; at 600 mm ~660 mm.
//   That growth matches Z sensitivity: as the spot approaches the optical
//   axis, small ray-angle bias (principal-point assumption, no undistort,
//   centroid shift) maps to a large ΔZ — without requiring phi to be "wrong".
//   A piecewise-linear residual table maps raw→true and stays identity for
//   raw <= 500 mm so the working near/mid range is preserved.
static constexpr float kLaserBaselineMmCorrected = 90.0f;
static constexpr float kLaserAngleDegCorrected = 10.763f;
static constexpr float kLaserSensorPixelsPerSampleY = 3.0f;

// Residual table: raw triangulation mm → true mm. Sorted by raw_mm.
// Hinge at 500 preserves identity below; 520→500 and 660→600 are the
// long-range observations (~ not claimed exact to the millimetre).
struct LaserHeightResidualPoint {
    float raw_mm;
    float true_mm;
};
static constexpr LaserHeightResidualPoint kLaserHeightResidualCorrected[] = {
    {500.0f, 500.0f},
    {520.0f, 500.0f},
    {660.0f, 600.0f},
};
static constexpr unsigned kLaserHeightResidualCorrectedCount =
    sizeof(kLaserHeightResidualCorrected) /
    sizeof(kLaserHeightResidualCorrected[0]);
// Validated residual span ends at the last table knot (raw 660 → true 600).
// Beyond that knot the end-segment slope is used; accuracy is unclaimed.

// Pure geometry (no residual). Kept intact and callable for tests / audit.
static inline float laserDistanceMmCorrectedGeometry(float spot_y, int height,
                                                     const Config &cfg) {
    if (height <= 0 || cfg.focal_length_mm <= 0.0f) return NAN;
    if (cfg.pixel_size_mm <= 0.0f) return NAN;
    const float pi = 3.14159265358979323846f;
    const float y_down = spot_y - ((float)height - 1.0f) * 0.5f;
    const float tan_theta =
        y_down * kLaserSensorPixelsPerSampleY * cfg.pixel_size_mm /
        cfg.focal_length_mm;
    const float denominator =
        tanf(kLaserAngleDegCorrected * pi / 180.0f) + tan_theta;
    if (denominator <= 1e-6f) return NAN;
    const float mm = kLaserBaselineMmCorrected / denominator;
    if (!isfinite(mm) || mm <= 0.0f || mm >= 10000.0f) return NAN;
    return mm;
}

// Piecewise-linear residual on raw Z. Identity for raw <= first hinge (500).
// Above the last knot, continues with the end-segment slope (unvalidated).
static inline float laserHeightApplyResidualCorrected(float raw_mm) {
    if (!(raw_mm > 0.0f) || !isfinite(raw_mm)) return NAN;
    if (kLaserHeightResidualCorrectedCount == 0) return raw_mm;

    const LaserHeightResidualPoint &first = kLaserHeightResidualCorrected[0];
    // Preserve accurate near/mid band: do not pull values below the hinge.
    if (raw_mm <= first.raw_mm) return raw_mm;

    const unsigned last = kLaserHeightResidualCorrectedCount - 1u;
    if (raw_mm >= kLaserHeightResidualCorrected[last].raw_mm) {
        if (kLaserHeightResidualCorrectedCount == 1u) {
            return kLaserHeightResidualCorrected[0].true_mm;
        }
        const LaserHeightResidualPoint &a =
            kLaserHeightResidualCorrected[last - 1u];
        const LaserHeightResidualPoint &b = kLaserHeightResidualCorrected[last];
        const float dm = b.raw_mm - a.raw_mm;
        if (fabsf(dm) < 1e-3f) return b.true_mm;
        const float t = (raw_mm - a.raw_mm) / dm;
        return a.true_mm + t * (b.true_mm - a.true_mm);
    }

    for (unsigned i = 0; i + 1u < kLaserHeightResidualCorrectedCount; ++i) {
        const LaserHeightResidualPoint &a = kLaserHeightResidualCorrected[i];
        const LaserHeightResidualPoint &b = kLaserHeightResidualCorrected[i + 1u];
        if (raw_mm >= a.raw_mm && raw_mm <= b.raw_mm) {
            const float dm = b.raw_mm - a.raw_mm;
            if (fabsf(dm) < 1e-3f) return a.true_mm;
            const float t = (raw_mm - a.raw_mm) / dm;
            return a.true_mm + t * (b.true_mm - a.true_mm);
        }
    }
    return raw_mm;
}

static inline float laserDistanceMmCorrected(float spot_y, int height,
                                             const Config &cfg) {
    const float raw = laserDistanceMmCorrectedGeometry(spot_y, height, cfg);
    if (!isfinite(raw)) return NAN;
    const float cal = laserHeightApplyResidualCorrected(raw);
    if (!isfinite(cal) || cal <= 0.0f || cal >= 10000.0f) return NAN;
    return cal;
}

// ---- LEGACY single-point scale (archived; not the corrected geometry) -----
// Kept so the previous redesigned-mount workaround remains restorable.
struct LaserHeightCalPoint {
    float measured_mm; // reading from laserDistanceMmOriginal
    float true_mm;     // tape / known hover height
};

static constexpr LaserHeightCalPoint kLaserHeightCalRedesigned[] = {
    {448.0f, 300.0f},
};
static constexpr unsigned kLaserHeightCalRedesignedCount =
    sizeof(kLaserHeightCalRedesigned) / sizeof(kLaserHeightCalRedesigned[0]);

static inline float laserHeightCalibrateMeasuredMm(float measured_mm) {
    if (!(measured_mm > 0.0f) || !isfinite(measured_mm)) return NAN;
    if (kLaserHeightCalRedesignedCount == 0) return measured_mm;

    if (kLaserHeightCalRedesignedCount == 1) {
        const LaserHeightCalPoint &p = kLaserHeightCalRedesigned[0];
        if (!(p.measured_mm > 1e-3f)) return measured_mm;
        return measured_mm * (p.true_mm / p.measured_mm);
    }

    if (measured_mm <= kLaserHeightCalRedesigned[0].measured_mm) {
        const LaserHeightCalPoint &a = kLaserHeightCalRedesigned[0];
        const LaserHeightCalPoint &b = kLaserHeightCalRedesigned[1];
        const float dm = b.measured_mm - a.measured_mm;
        if (fabsf(dm) < 1e-3f) return a.true_mm;
        const float t = (measured_mm - a.measured_mm) / dm;
        return a.true_mm + t * (b.true_mm - a.true_mm);
    }
    const unsigned last = kLaserHeightCalRedesignedCount - 1u;
    if (measured_mm >= kLaserHeightCalRedesigned[last].measured_mm) {
        const LaserHeightCalPoint &a = kLaserHeightCalRedesigned[last - 1u];
        const LaserHeightCalPoint &b = kLaserHeightCalRedesigned[last];
        const float dm = b.measured_mm - a.measured_mm;
        if (fabsf(dm) < 1e-3f) return b.true_mm;
        const float t = (measured_mm - a.measured_mm) / dm;
        return a.true_mm + t * (b.true_mm - a.true_mm);
    }
    for (unsigned i = 0; i + 1u < kLaserHeightCalRedesignedCount; ++i) {
        const LaserHeightCalPoint &a = kLaserHeightCalRedesigned[i];
        const LaserHeightCalPoint &b = kLaserHeightCalRedesigned[i + 1u];
        if (measured_mm >= a.measured_mm && measured_mm <= b.measured_mm) {
            const float dm = b.measured_mm - a.measured_mm;
            if (fabsf(dm) < 1e-3f) return a.true_mm;
            const float t = (measured_mm - a.measured_mm) / dm;
            return a.true_mm + t * (b.true_mm - a.true_mm);
        }
    }
    return measured_mm;
}

static inline float laserDistanceMmLegacyScale(float spot_y, int height,
                                               const Config &cfg) {
    const float raw = laserDistanceMmOriginal(spot_y, height, cfg);
    if (!isfinite(raw)) return NAN;
    const float cal = laserHeightCalibrateMeasuredMm(raw);
    if (!isfinite(cal) || cal <= 0.0f || cal >= 10000.0f) return NAN;
    return cal;
}

static inline float laserDistanceMm(float spot_y, int height, const Config &cfg) {
#if LASER_HEIGHT_ACTIVE == LASER_HEIGHT_ORIGINAL
    return laserDistanceMmOriginal(spot_y, height, cfg);
#elif LASER_HEIGHT_ACTIVE == LASER_HEIGHT_LEGACY_SCALE
    return laserDistanceMmLegacyScale(spot_y, height, cfg);
#else
    return laserDistanceMmCorrected(spot_y, height, cfg);
#endif
}

// Input must be a packed RGB565 framebuffer. Call once per frame.
static inline Result detect(const uint16_t *rgb565, int width, int height,
                            Workspace &workspace, const Config &cfg = defaultConfig()) {
    Result r = {};
    r.green = bestComponent(rgb565, width, height, cfg, workspace,
                            [](uint16_t p, const Config &c){ return greenPixel(p, c); }, false,
                            nullptr, r.greens, &r.green_count, CUSTOM_MAX_GREEN_COMPONENTS);
    mergeGreenFragments(r);
    r.laser = bestComponent(rgb565, width, height, cfg, workspace,
                            [](uint16_t p, const Config &c){ return laserPixel(p, c); }, true);
    // Slow path has no LUT, so re-check the pink/magenta halo on the box.
    if (r.laser.found) {
        uint32_t chroma = 0;
        const int x0 = r.laser.box.x, y0 = r.laser.box.y;
        const int x1 = x0 + r.laser.box.width, y1 = y0 + r.laser.box.height;
        for (int y = y0; y < y1; ++y) {
            for (int x = x0; x < x1; ++x) {
                if (laserChromaticSupport(rgb565[(size_t)y * (size_t)width + (size_t)x])) ++chroma;
            }
        }
        const uint32_t min_area = cfg.min_laser_area ? cfg.min_laser_area : 10u;
        if (r.laser.area < min_area) {
            r.laser = {};
        } else {
            const bool tiny_hot_core =
                cfg.laser_tiny_core_min_area <= 8u &&
                r.laser.area >= cfg.laser_tiny_core_min_area &&
                r.laser.area <= 8u && r.laser.mean_value >= 230u;
            if (!tiny_hot_core) {
                const uint32_t min_chroma = r.laser.area <= 6u ? 1u : 2u;
                if (chroma < min_chroma || chroma * 100u < r.laser.area * 2u)
                    r.laser = {};
            }
        }
    }
    r.error_x = r.green.found ? (int16_t)(r.green.center.x - width / 2) : 0;
    r.error_y = r.green.found ? (int16_t)(r.green.center.y - height / 2) : 0;
    r.height_cm = NAN;
    if (r.laser.found) {
        const float mm = laserDistanceMm((float)r.laser.center.y, height, cfg);
        if (isfinite(mm)) r.height_cm = mm / 10.0f;
    }
    return r;
}

// Optional profile: green_us / laser_us include each bestComponent + merge.
// Green sub-stages are Approach-1 instrumentation (phase A / seed / growth / merge).
struct DetectFastProfile {
    int64_t green_us;
    int64_t green_phase_a_us;
    int64_t green_seed_us;
    int64_t green_growth_us;
    int64_t green_merge_us;
    int64_t laser_us;
};

static inline Result detectFast(const uint16_t *rgb565, int width, int height,
                                Workspace &workspace, const uint8_t *color_lut,
                                const Config &cfg = defaultConfig(),
                                DetectFastProfile *profile = nullptr) {
    Result r = {};
    if (profile) *profile = {};
    const int64_t t_green0 = esp_timer_get_time();
    ComponentProfile green_prof = {};
    // Green growth uses live rgb565Value for enclosed highlights (no V cache).
    // When class_green_valid, green tests use the internal bitset (Approach 1).
    r.green = bestComponent(rgb565, width, height, cfg, workspace,
        [color_lut](uint16_t p, const Config &) {
            return color_lut && (color_lut[p] & COLOR_GREEN);
        }, false, nullptr, r.greens, &r.green_count, CUSTOM_MAX_GREEN_COMPONENTS,
        profile ? &green_prof : nullptr);
    const int64_t t_merge0 = esp_timer_get_time();
    mergeGreenFragments(r);
    const int64_t merge_us = esp_timer_get_time() - t_merge0;
    if (profile) {
        profile->green_us = esp_timer_get_time() - t_green0;
        profile->green_phase_a_us = green_prof.phase_a_us;
        profile->green_seed_us = green_prof.seed_us;
        profile->green_growth_us = green_prof.growth_us;
        profile->green_merge_us = merge_us;
    }
    // Collect laser pieces, merge nearby fringe into one box, then pick the
    // hottest merged blob so the square stays put instead of hopping.
    const int64_t t_laser0 = esp_timer_get_time();
    r.laser = bestComponent(rgb565, width, height, cfg, workspace,
        [color_lut](uint16_t p, const Config &) {
            return color_lut && (color_lut[p] & COLOR_LASER);
        }, true, color_lut, r.lasers, &r.laser_count, CUSTOM_MAX_LASER_COMPONENTS,
        nullptr, &r);
    mergeLaserFragments(r, cfg);
    if (profile) profile->laser_us = esp_timer_get_time() - t_laser0;
    r.error_x = r.green.found ? (int16_t)(r.green.center.x - width / 2) : 0;
    r.error_y = r.green.found ? (int16_t)(r.green.center.y - height / 2) : 0;
    r.height_cm = NAN;
    if (r.laser.found) {
        const float mm = laserDistanceMm((float)r.laser.center.y, height, cfg);
        if (isfinite(mm)) r.height_cm = mm / 10.0f;
    }
    return r;
}

} // namespace custom_cv
#endif // GREEN_DETECTION_CUSTOM_H
