// Host equivalence test: A-D optimized custom_cv vs reference (div/mod + no outside reuse).
// Build (MSVC x64): cl /EHsc /O2 /std:c++17 /DGREEN_DETECT_HOST_TEST /I..\main detect_equiv_test.cpp
#include "green_detection_custom.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <vector>

using namespace custom_cv;

static void refFillEnclosed(uint8_t *green_bits, const uint16_t *pixels,
                            int width, int height, uint8_t *visited, uint32_t *queue,
                            size_t queue_entries) {
    const uint32_t n = (uint32_t)width * (uint32_t)height;
    const size_t needed = ((size_t)n + 7u) / 8u;
    memset(visited, 0, needed);
    uint32_t head = 0, tail = 0;
    auto mark_outside = [&](int x, int y) {
        const uint32_t i = (uint32_t)y * (uint32_t)width + (uint32_t)x;
        if (bitGet(visited, i) || bitGet(green_bits, i)) return;
        bitSet(visited, i);
        if (tail < queue_entries) queue[tail++] = i;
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
        const uint32_t idx = queue[head++];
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
        if (bitGet(green_bits, i) || bitGet(visited, i)) continue;
        if (rgb565Value(pixels[i]) >= kEnclosedHighlightV) bitSet(green_bits, i);
    }
}

template <typename Predicate>
static Detection refBestComponent(const uint16_t *pixels, int width, int height,
                                  const Config &cfg, uint8_t *visited, uint32_t *queue,
                                  size_t queue_entries, Predicate predicate, bool laser_mode,
                                  const uint8_t *support_lut,
                                  Detection *components, uint8_t *component_count,
                                  uint8_t component_capacity) {
    Detection best = {false, {0,0,0,0}, {0,0}, 0, 0};
    const uint32_t n = (uint32_t)width * (uint32_t)height;
    const size_t needed_bits = ((size_t)n + 7u) / 8u;
    memset(visited, 0, needed_bits);
    if (!laser_mode) {
        uint32_t head = 0, tail = 0;
        auto mark_outside = [&](int x, int y) {
            const uint32_t i = (uint32_t)y * (uint32_t)width + (uint32_t)x;
            if (bitGet(visited, i) || predicate(pixels[i], cfg)) return;
            bitSet(visited, i);
            if (tail < queue_entries) queue[tail++] = i;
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
            const uint32_t idx = queue[head++];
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
        if (bitGet(visited, seed) || !predicate(pixels[seed], cfg)) continue;
        uint32_t head = 0, tail = 0;
        queue[tail++] = seed; bitSet(visited, seed);
        int minx = width, miny = height, maxx = -1, maxy = -1;
        uint64_t sum_v = 0;
        uint64_t sum_w = 0, sum_wx = 0, sum_wy = 0;
        uint32_t laser_support = 0;
        uint8_t peak_v = 0;
        int peak_x = 0, peak_y = 0;
        while (head < tail) {
            const uint32_t idx = queue[head++];
            const int x = (int)(idx % (uint32_t)width);
            const int y = (int)(idx / (uint32_t)width);
            const uint8_t vv = rgb565Value(pixels[idx]);
            sum_v += vv;
            if (laser_mode) {
                uint32_t w = vv;
                if (cfg.laser_centroid_softcap != 0 && w > cfg.laser_centroid_softcap)
                    w = cfg.laser_centroid_softcap;
                sum_w += w;
                sum_wx += w * (uint32_t)x;
                sum_wy += w * (uint32_t)y;
                if (vv >= peak_v) { peak_v = vv; peak_x = x; peak_y = y; }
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
                    const bool enclosed_highlight =
                        !laser_mode && rgb565Value(pixels[ni]) >= kEnclosedHighlightV;
                    if (!bitGet(visited, ni) &&
                        (predicate(pixels[ni], cfg) || enclosed_highlight)) {
                        bitSet(visited, ni);
                        if (tail < queue_entries) queue[tail++] = ni;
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
            const uint32_t box_area = (uint32_t)bw * (uint32_t)bh;
            const uint32_t density_pct = box_area ? (area * 100u) / box_area : 0u;
            if (area < 2u || area > cfg.max_laser_area || aspect > 3.5f) continue;
            if (density_pct < cfg.laser_min_density_pct) continue;
            const uint32_t min_mean = area <= 8u ? 185u : 200u;
            if (mean_u < min_mean) continue;
            if (peak_v < 210u) continue;
            if (support_lut) {
                const bool tiny_hot_core =
                    area >= cfg.laser_tiny_core_min_area &&
                    area <= 8u &&
                    mean_u >= cfg.laser_tiny_core_min_mean &&
                    peak_v >= cfg.laser_tiny_core_min_peak &&
                    density_pct >= cfg.laser_tiny_core_min_density_pct;
                if (!tiny_hot_core) {
                    const uint32_t min_chroma = area <= 6u ? 1u : 2u;
                    if (laser_support < min_chroma ||
                        laser_support * 100u < area * 2u) continue;
                }
            }
        }
        const float mean_v = (float)sum_v / (float)area;
        const float score = laser_mode
            ? (float)peak_v * (float)peak_v *
                  (1.0f + 0.15f * (float)laser_support) /
                  (1.0f + 0.08f * (float)area + 0.25f * (float)abs(bw - bh))
            : (float)area;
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
        Detection candidate = {true,
            {(int16_t)minx, (int16_t)miny, (int16_t)bw, (int16_t)bh},
            {cx, cy},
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
        if (score > best_score) { best_score = score; best = candidate; }
    }
    return best;
}

static bool sameDet(const Detection &a, const Detection &b) {
    return a.found == b.found && a.box.x == b.box.x && a.box.y == b.box.y &&
           a.box.width == b.box.width && a.box.height == b.box.height &&
           a.center.x == b.center.x && a.center.y == b.center.y &&
           a.area == b.area && a.mean_value == b.mean_value;
}

static uint16_t rnd565(uint32_t &s) {
    s = s * 1664525u + 1013904223u;
    return (uint16_t)(s >> 16);
}

int main() {
    constexpr int W = 200, H = 148;
    constexpr uint32_t N = W * H;
    constexpr size_t BITS = (N + 7) / 8;

    std::vector<uint16_t> frame(N);
    std::vector<uint8_t> lut(65536);
    Config cfg = defaultConfig();
    const float scale = (float)N / (320.0f * 240.0f);
    cfg.min_green_area = (uint32_t)(cfg.min_green_area * scale + 0.5f);
    if (cfg.min_green_area < 1) cfg.min_green_area = 1;
    cfg.min_green_side = (uint16_t)(cfg.min_green_side * sqrtf(scale) + 0.5f);
    if (cfg.min_green_side < 1) cfg.min_green_side = 1;
    cfg.max_laser_area = (uint32_t)(cfg.max_laser_area * scale + 0.5f);
    if (cfg.laser_max_merged_area == 0)
        cfg.laser_max_merged_area = cfg.max_laser_area * 2u;
    buildColorLut(lut.data(), cfg);

    std::vector<uint8_t> vis_opt(BITS), outside(BITS), vis_ref(BITS);
    std::vector<uint16_t> q16(N);
    std::vector<uint32_t> q32(N);
    Workspace ws{};
    ws.visited = vis_opt.data();
    ws.visited_bytes = BITS;
    ws.queue = q16.data();
    ws.queue_entries = N;
    ws.outside = outside.data();
    ws.outside_bytes = BITS;
    ws.outside_valid = false;
    ws.class_green = nullptr;
    ws.class_bytes = 0;
    ws.class_green_valid = false;

    std::vector<uint8_t> mask_opt(BITS), mask_ref(BITS), mask_laser_opt(BITS), mask_laser_ref(BITS);

    uint32_t seed = 0xC0FFEEu;
    int fails = 0;
    constexpr int FRAMES = 80;
    for (int f = 0; f < FRAMES; ++f) {
        for (uint32_t i = 0; i < N; ++i) frame[i] = rnd565(seed);
        for (int y = 40; y < 100; ++y)
            for (int x = 60; x < 140; ++x)
                frame[y * W + x] = 0x07E0;
        for (int y = 55; y < 70; ++y)
            for (int x = 85; x < 100; ++x)
                frame[y * W + x] = 0xFFFF;
        frame[110 * W + 100] = 0xFFFF;
        frame[110 * W + 101] = 0xF800;
        frame[111 * W + 100] = 0xF800;
        if ((f % 10) == 1) {
            for (int x = 0; x < 40; ++x) frame[x] = 0x07E0;
        }

        ws.outside_valid = false;
        Result opt = detectFast(frame.data(), W, H, ws, lut.data(), cfg);
        memset(mask_opt.data(), 0, BITS);
        memset(mask_laser_opt.data(), 0, BITS);
        for (uint32_t i = 0; i < N; ++i) {
            const uint8_t flags = lut[frame[i]];
            if (flags & COLOR_GREEN) bitSet(mask_opt.data(), i);
            if (flags & COLOR_LASER) bitSet(mask_laser_opt.data(), i);
        }
        fillEnclosedHighlights(mask_opt.data(), frame.data(), W, H, ws);

        Result ref = {};
        ref.green = refBestComponent(frame.data(), W, H, cfg, vis_ref.data(), q32.data(), N,
            [&](uint16_t p, const Config &) { return (lut[p] & COLOR_GREEN) != 0; },
            false, nullptr, ref.greens, &ref.green_count, CUSTOM_MAX_GREEN_COMPONENTS);
        mergeGreenFragments(ref);
        // Laser uses the production component+merge path (reflection safeguards
        // live there). Green still compares against the independent reference.
        {
            Workspace laser_ws{};
            laser_ws.visited = vis_ref.data();
            laser_ws.visited_bytes = BITS;
            laser_ws.queue = q16.data();
            laser_ws.queue_entries = N;
            ref.laser = bestComponent(frame.data(), W, H, cfg, laser_ws,
                [&](uint16_t p, const Config &) { return (lut[p] & COLOR_LASER) != 0; },
                true, lut.data(), ref.lasers, &ref.laser_count, CUSTOM_MAX_LASER_COMPONENTS,
                nullptr);
            mergeLaserFragments(ref, cfg);
        }
        ref.error_x = ref.green.found ? (int16_t)(ref.green.center.x - W / 2) : 0;
        ref.error_y = ref.green.found ? (int16_t)(ref.green.center.y - H / 2) : 0;
        ref.height_cm = NAN;
        if (ref.laser.found) {
            const float mm = laserDistanceMm((float)ref.laser.center.y, H, cfg);
            if (isfinite(mm)) ref.height_cm = mm / 10.0f;
        }

        memset(mask_ref.data(), 0, BITS);
        memset(mask_laser_ref.data(), 0, BITS);
        for (uint32_t i = 0; i < N; ++i) {
            const uint8_t flags = lut[frame[i]];
            if (flags & COLOR_GREEN) bitSet(mask_ref.data(), i);
            if (flags & COLOR_LASER) bitSet(mask_laser_ref.data(), i);
        }
        refFillEnclosed(mask_ref.data(), frame.data(), W, H, vis_ref.data(), q32.data(), N);

        auto fail = [&](const char *why) {
            std::printf("FAIL frame %d: %s\n", f, why);
            ++fails;
        };
        if (!sameDet(opt.green, ref.green)) fail("green detection");
        if (!sameDet(opt.laser, ref.laser)) fail("laser detection");
        if (opt.laser.found || ref.laser.found) {
            if (opt.laser.center.x != ref.laser.center.x ||
                opt.laser.center.y != ref.laser.center.y) fail("laser center");
            if ((isnan(opt.height_cm) != isnan(ref.height_cm)) ||
                (!isnan(opt.height_cm) && fabsf(opt.height_cm - ref.height_cm) > 1e-3f))
                fail("height_cm");
        }
        if (memcmp(mask_opt.data(), mask_ref.data(), BITS) != 0) fail("mask_green");
        if (memcmp(mask_laser_opt.data(), mask_laser_ref.data(), BITS) != 0) fail("mask_laser");
    }

    if (fails) {
        std::printf("Equivalence FAILED: %d checks\n", fails);
        return 1;
    }
    std::printf("Equivalence OK: %d frames, A-D == reference\n", FRAMES);
    return 0;
}
