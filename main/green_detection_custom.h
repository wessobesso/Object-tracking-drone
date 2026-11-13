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

namespace custom_cv {

struct Point { int16_t x, y; };
struct Rect { int16_t x, y, width, height; };
struct Detection {
    bool found;
    Rect box;
    Point center;
    uint32_t area;
    uint8_t mean_value;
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
};
struct Config {
    uint32_t min_green_area;
    uint16_t min_green_side;
    uint8_t green_h_min, green_h_max; // OpenCV-style hue scale: 0..179
    uint8_t green_s_min, green_v_min;
    uint8_t laser_s_max, laser_v_min;
    uint32_t max_laser_area;
    float baseline_mm;
    float laser_angle_deg;
    float focal_length_mm;
    float pixel_size_mm;
};

static inline Config defaultConfig() {
    // Green component limits are scaled for the detector's sampled image size.
    // Include small yellow-green/olive objects under imperfect white balance.
    // Dim green keeps a saturation floor of 70 so gray background stays out.
    // Bright green may be paler: a laser highlight on the object drops
    // saturation without leaving the green hue. That case is handled below.
    // baseline_mm: mechanical laser-to-lens offset is ~90 mm, but a true
    // 300 mm hover read a steady 269 mm with B=90 (ratio 269/300). Effective
    // baseline is therefore 90 * 300/269 ≈ 100.4 mm — mounts, principal
    // point, and subsample scale fold into that one factor.
    // laser_angle_deg: 5.14 degrees from straight down, tilted inward.
    // A centered dot is B / tan(5.14 deg) ≈ 1116 mm with the calibrated B.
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
    Config c = {800, 20, 28, 90, 70, 35, 80, 235, 150, 100.4f, 5.14f, 1.40f, 0.0034f};
    return c;
}

// Workspace requirement: visited_bytes >= ceil(width*height/8),
// queue_entries >= width*height uint32_t entries. Allocate it once and reuse.
// At 320x240 this is about 9.6 KB + 38.4 KB. Use PSRAM if available.
struct Workspace {
    uint8_t *visited;
    size_t visited_bytes;
    uint32_t *queue;
    size_t queue_entries;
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

enum : uint8_t { COLOR_GREEN = 1u, COLOR_LASER = 2u, COLOR_LASER_CHROMA = 4u };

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

// Same enclosed-highlight rule as the green component flood, applied to the
// mask the browser draws. Bright pixels the color test cannot call green
// (white core, magenta clip) are painted back only when green surrounds them.
static inline void fillEnclosedHighlights(uint8_t *green_bits, const uint16_t *pixels,
                                          int width, int height, Workspace &ws) {
    const uint32_t n = (uint32_t)width * (uint32_t)height;
    const size_t needed = ((size_t)n + 7u) / 8u;
    if (!green_bits || !pixels || width <= 0 || height <= 0 || !ws.visited || !ws.queue ||
        ws.visited_bytes < needed || ws.queue_entries < n) return;
    memset(ws.visited, 0, needed);
    uint32_t head = 0, tail = 0;
    auto mark_outside = [&](int x, int y) {
        const uint32_t i = (uint32_t)y * (uint32_t)width + (uint32_t)x;
        if (bitGet(ws.visited, i) || bitGet(green_bits, i)) return;
        bitSet(ws.visited, i);
        if (tail < ws.queue_entries) ws.queue[tail++] = i;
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
        const int x = (int)(idx % (uint32_t)width);
        const int y = (int)(idx / (uint32_t)width);
        for (int dy = -1; dy <= 1; ++dy) {
            const int ny = y + dy; if (ny < 0 || ny >= height) continue;
            for (int dx = -1; dx <= 1; ++dx) {
                if (dx == 0 && dy == 0) continue;
                const int nx = x + dx; if (nx < 0 || nx >= width) continue;
                mark_outside(nx, ny);
            }
        }
    }
    for (uint32_t i = 0; i < n; ++i) {
        if (bitGet(green_bits, i) || bitGet(ws.visited, i)) continue;
        if (rgb565Value(pixels[i]) >= kEnclosedHighlightV) bitSet(green_bits, i);
    }
}

// Finds the best connected component for a predicate using 8-neighbour connectivity.
// Pixels are converted on demand, so no full HSV image or binary mask is stored.
template <typename Predicate>
static inline Detection bestComponent(const uint16_t *pixels, int width, int height,
                                      const Config &cfg, Workspace &ws,
                                      Predicate predicate, bool laser_mode,
                                      const uint8_t *support_lut = nullptr,
                                      Detection *components = nullptr,
                                      uint8_t *component_count = nullptr,
                                      uint8_t component_capacity = 0) {
    Detection best = {false, {0,0,0,0}, {0,0}, 0, 0};
    const uint32_t n = (uint32_t)width * (uint32_t)height;
    const size_t needed_bits = ((size_t)n + 7u) / 8u;
    if (!pixels || width <= 0 || height <= 0 || !ws.visited || !ws.queue ||
        ws.visited_bytes < needed_bits || ws.queue_entries < n) return best;
    memset(ws.visited, 0, needed_bits);

    // Background is everything non-green that touches the image border.
    // A clipped laser core inside the object does not, so the flood below
    // can take it back without also taking the laser spot on the floor.
    if (!laser_mode) {
        uint32_t head = 0, tail = 0;
        auto mark_outside = [&](int x, int y) {
            const uint32_t i = (uint32_t)y * (uint32_t)width + (uint32_t)x;
            if (bitGet(ws.visited, i) || predicate(pixels[i], cfg)) return;
            bitSet(ws.visited, i);
            if (tail < ws.queue_entries) ws.queue[tail++] = i;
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
            const int x = (int)(idx % (uint32_t)width);
            const int y = (int)(idx / (uint32_t)width);
            for (int dy = -1; dy <= 1; ++dy) {
                const int ny = y + dy; if (ny < 0 || ny >= height) continue;
                for (int dx = -1; dx <= 1; ++dx) {
                    if (dx == 0 && dy == 0) continue;
                    const int nx = x + dx; if (nx < 0 || nx >= width) continue;
                    mark_outside(nx, ny);
                }
            }
        }
    }

    float best_score = -1.0f;
    for (uint32_t seed = 0; seed < n; ++seed) {
        if (bitGet(ws.visited, seed) || !predicate(pixels[seed], cfg)) continue;
        uint32_t head = 0, tail = 0;
        ws.queue[tail++] = seed; bitSet(ws.visited, seed);
        int minx = width, miny = height, maxx = -1, maxy = -1;
        uint64_t sum_v = 0;
        uint32_t laser_support = 0;
        uint8_t peak_v = 0;
        int peak_x = 0, peak_y = 0;
        while (head < tail) {
            const uint32_t idx = ws.queue[head++];
            const int x = (int)(idx % (uint32_t)width);
            const int y = (int)(idx / (uint32_t)width);
            const uint8_t vv = rgb565Value(pixels[idx]);
            sum_v += vv;
            if (laser_mode && vv >= peak_v) {
                peak_v = vv;
                peak_x = x;
                peak_y = y;
            }
            if (laser_mode && support_lut &&
                (support_lut[pixels[idx]] & COLOR_LASER_CHROMA) != 0) ++laser_support;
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
                    const bool enclosed_highlight =
                        !laser_mode && rgb565Value(pixels[ni]) >= kEnclosedHighlightV;
                    if (!bitGet(ws.visited, ni) &&
                        (predicate(pixels[ni], cfg) || enclosed_highlight)) {
                        bitSet(ws.visited, ni);
                        if (tail < ws.queue_entries) ws.queue[tail++] = ni;
                    }
                }
            }
        }
        const uint32_t area = tail;
        const int bw = maxx - minx + 1, bh = maxy - miny + 1;
        if (!area || bw <= 0 || bh <= 0) continue;
        if (!laser_mode) {
            if (area < cfg.min_green_area || bw < cfg.min_green_side || bh < cfg.min_green_side) continue;
        } else {
            const float aspect = (float)(bw > bh ? bw : bh) / (float)(bw < bh ? bw : bh);
            const uint32_t mean_u = (uint32_t)(sum_v / area);
            // Collect small pieces first; mergeLaserFragments raises the bar.
            if (area < 2u || area > cfg.max_laser_area || aspect > 3.5f) continue;
            const uint32_t min_mean = area <= 8u ? 185u : 200u;
            if (mean_u < min_mean) continue;
            if (peak_v < 210u) continue;
            if (support_lut) {
                const bool tiny_hot_core = area <= 8u && mean_u >= 230u;
                if (!tiny_hot_core) {
                    const uint32_t min_chroma = area <= 6u ? 1u : 2u;
                    if (laser_support < min_chroma ||
                        laser_support * 100u < area * 2u) continue;
                }
            }
        }
        const float mean_v = (float)sum_v / (float)area;
        // Prefer hotter peaks; nearby fringe is merged into the box later.
        const float score = laser_mode
            ? (float)peak_v * (float)peak_v *
                  (1.0f + 0.15f * (float)laser_support) /
                  (1.0f + 0.08f * (float)area + 0.25f * (float)abs(bw - bh))
            : (float)area;
        Detection candidate = {true,
            {(int16_t)minx, (int16_t)miny, (int16_t)bw, (int16_t)bh},
            laser_mode ? Point{(int16_t)peak_x, (int16_t)peak_y}
                       : Point{(int16_t)(minx + (bw - 1) / 2),
                               (int16_t)(miny + (bh - 1) / 2)},
            area, (uint8_t)(laser_mode ? peak_v : (mean_v + 0.5f))};
        if (components && component_count && component_capacity) {
            uint8_t pos = 0;
            while (pos < *component_count && components[pos].area >= area) ++pos;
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
    Detection u = {true,
        {(int16_t)x1, (int16_t)y1, (int16_t)bw, (int16_t)bh},
        {(int16_t)(x1 + (bw - 1) / 2), (int16_t)(y1 + (bh - 1) / 2)},
        area, (uint8_t)(mean + 0.5f)};
    return u;
}

// Nearby fringe / red-core pieces of one laser become one box so the tracker
// does not jump between them frame to frame.
static inline bool laserFragmentsTouch(const Detection &a, const Detection &b) {
    const int ax2 = a.box.x + a.box.width;
    const int ay2 = a.box.y + a.box.height;
    const int bx2 = b.box.x + b.box.width;
    const int by2 = b.box.y + b.box.height;
    const int gap_x = ax2 <= b.box.x ? b.box.x - ax2 : (bx2 <= a.box.x ? a.box.x - bx2 : 0);
    const int gap_y = ay2 <= b.box.y ? b.box.y - ay2 : (by2 <= a.box.y ? a.box.y - by2 : 0);
    constexpr int kLink = 12; // sample pixels; absorb fringe around the core
    return gap_x <= kLink && gap_y <= kLink;
}

static inline Detection uniteLaser(const Detection &a, const Detection &b) {
    const Detection box = uniteGreen(a, b);
    // Keep the hotter peak as the lock point; expand the rectangle only.
    const Detection &hot = a.mean_value >= b.mean_value ? a : b;
    Detection u = box;
    u.center = hot.center;
    u.mean_value = hot.mean_value;
    return u;
}

static inline void mergeLaserFragments(Result &r) {
    bool merged = true;
    while (merged) {
        merged = false;
        for (uint8_t i = 0; i < r.laser_count && !merged; ++i) {
            for (uint8_t j = i + 1; j < r.laser_count; ++j) {
                if (!laserFragmentsTouch(r.lasers[i], r.lasers[j])) continue;
                r.lasers[i] = uniteLaser(r.lasers[i], r.lasers[j]);
                for (uint8_t k = j + 1; k < r.laser_count; ++k) r.lasers[k - 1] = r.lasers[k];
                --r.laser_count;
                merged = true;
                break;
            }
        }
    }
    // Drop tiny leftovers after merge; keep a stable blob on the real spot.
    constexpr uint32_t kMinLaserArea = 6;
    uint8_t w = 0;
    for (uint8_t i = 0; i < r.laser_count; ++i) {
        if (r.lasers[i].area < kMinLaserArea) continue;
        r.lasers[w++] = r.lasers[i];
    }
    r.laser_count = w;
    if (!r.laser_count) {
        r.laser = {};
        return;
    }
    uint8_t best = 0;
    for (uint8_t i = 1; i < r.laser_count; ++i) {
        if (r.lasers[i].mean_value > r.lasers[best].mean_value ||
            (r.lasers[i].mean_value == r.lasers[best].mean_value &&
             r.lasers[i].area > r.lasers[best].area)) {
            best = i;
        }
    }
    r.laser = r.lasers[best];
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

// Camera looks straight down. The laser is offset from the lens and tilted
// 5.14 degrees inward. Closer to the ground moves the dot down; farther up.
//   Z = B / (tan(5.14 deg) + y_down * k * p / f)
// B is the calibrated effective baseline (100.4 mm), not the raw 90 mm
// mechanical spacing — see defaultConfig(). One sample pixel is 3 GC0308
// pixels: CIF 2/3 subsample then detection step 2. f is 1.40 mm.
static inline float laserDistanceMm(float spot_y, int height, const Config &cfg) {
    if (height <= 0 || cfg.focal_length_mm <= 0.0f) return NAN;
    constexpr float kSensorPixelsPerSample = 3.0f;
    const float pi = 3.14159265358979323846f;
    const float y_down = spot_y - ((float)height - 1.0f) * 0.5f;
    const float tan_phi = y_down * kSensorPixelsPerSample * cfg.pixel_size_mm / cfg.focal_length_mm;
    const float denominator = tanf(cfg.laser_angle_deg * pi / 180.0f) + tan_phi;
    if (denominator <= 1e-6f) return NAN;
    const float mm = cfg.baseline_mm / denominator;
    if (!isfinite(mm) || mm <= 0.0f || mm >= 10000.0f) return NAN;
    return mm;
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
        const bool tiny_hot_core =
            r.laser.area <= 8u && r.laser.mean_value >= 230u;
        if (!tiny_hot_core) {
            const uint32_t min_chroma = r.laser.area <= 6u ? 1u : 2u;
            if (chroma < min_chroma || chroma * 100u < r.laser.area * 2u)
                r.laser = {};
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

static inline Result detectFast(const uint16_t *rgb565, int width, int height,
                                Workspace &workspace, const uint8_t *color_lut,
                                const Config &cfg = defaultConfig()) {
    Result r = {};
    r.green = bestComponent(rgb565, width, height, cfg, workspace,
        [color_lut](uint16_t p, const Config &) {
            return color_lut && (color_lut[p] & COLOR_GREEN);
        }, false, nullptr, r.greens, &r.green_count, CUSTOM_MAX_GREEN_COMPONENTS);
    mergeGreenFragments(r);
    // Collect laser pieces, merge nearby fringe into one box, then pick the
    // hottest merged blob so the square stays put instead of hopping.
    r.laser = bestComponent(rgb565, width, height, cfg, workspace,
        [color_lut](uint16_t p, const Config &) {
            return color_lut && (color_lut[p] & COLOR_LASER);
        }, true, color_lut, r.lasers, &r.laser_count, CUSTOM_MAX_LASER_COMPONENTS);
    mergeLaserFragments(r);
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
