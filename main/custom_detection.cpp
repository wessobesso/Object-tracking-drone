#include "green_detection_custom.h"
#include "detection_api.h"

#include <inttypes.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

namespace {
constexpr char TAG[] = "GreenDetect";
constexpr size_t COLOR_LUT_BYTES = (size_t)UINT16_MAX + 1u;

uint8_t *visited = nullptr;
uint16_t *queue = nullptr;
uint8_t *outside = nullptr;
uint8_t *class_green = nullptr;  // Approach 1: COLOR_GREEN only (internal SRAM)
uint8_t *color_lut = nullptr;
uint16_t *sampled_frame = nullptr;
// Dedicated mask buffers owned by the detection task. Filled after detectFast
// so jpeg/preview never touches the detector workspace.
uint8_t *mask_green = nullptr;
uint8_t *mask_laser = nullptr;
uint32_t pixel_count = 0;
int source_width = 0, source_height = 0;
int sample_width = 0, sample_height = 0;
size_t mask_bytes = 0;
// Keep full-resolution sampling for detection, but stream a quarter-size preview
// to reduce raw Wi-Fi payloads and browser canvas work.
constexpr int SAMPLE_STEP = 2;
size_t visited_bytes = 0;
custom_cv::Workspace workspace = {};
custom_cv::Config config = custom_cv::defaultConfig();
uint32_t frame_number = 0;
camera_center_point_t green_center = {};
camera_center_point_t laser_center = {};
camera_scene_stats_t fused_stats = {};
camera_banding_stats_t banding_stats = {};
camera_detection_summary_t g_last_summary = {};
uint32_t g_last_summary_ms = 0;
uint32_t g_last_summary_seq = 0;
bool g_last_summary_valid = false;
SemaphoreHandle_t g_summary_mtx = nullptr;
// CIF/2 sample is 148 rows; keep a small fixed buffer for row means.
constexpr int kMaxSampleRows = 160;
uint8_t row_mean_v[kMaxSampleRows] = {};
int16_t banding_prev_centroid = -1;

// Temporal laser tracker. Runs after detectFast on the already-merged
// candidate list — no extra image pass. Configurable association / confirm /
// hold / smooth knobs keep jumps down without rewriting the detector.
struct LaserTrackConfig {
    uint8_t confirm_frames;      // new lock needs this many nearby hits
    uint8_t hold_frames;         // keep last lock through brief misses
    uint8_t reacquire_frames;    // far candidate needs this many hits to jump
    float smooth_alpha;          // 0..1; higher = more responsive
    float max_assoc_dist;        // sample px; within this = same track
    float max_reacquire_dist;    // sample px; farther than this ignored while tracking
    float dist_penalty;          // score /= (1 + penalty * dist^2)
};

struct LaserTrackState {
    uint8_t state;               // CAMERA_LASER_TRACK_*
    uint8_t streak;
    uint8_t hold_left;
    uint8_t flags;
    float x, y;                  // smoothed confirmed position
    float pending_x, pending_y;  // confirming / reacquiring candidate
    float dist_prev;             // last association distance
    custom_cv::Detection det;    // last confirmed box / peak metadata
    uint8_t candidate_count;
};

LaserTrackConfig laser_track_cfg = {
    /*confirm_frames*/ 2,
    /*hold_frames*/ 8,
    /*reacquire_frames*/ 3,
    /*smooth_alpha*/ 0.45f,
    /*max_assoc_dist*/ 28.0f,
    /*max_reacquire_dist*/ 90.0f,
    /*dist_penalty*/ 0.012f, // retained for telemetry; selection is appearance-first
};
LaserTrackState laser_track = {};

// Switch to a farther candidate when its appearance is at least this times
// the best in-gate (near) candidate. Prevents weak reflections from locking
// out a substantially stronger real laser.
static constexpr float kLaserAppearanceDominate = 1.5f;

static const char *laser_track_name(uint8_t s)
{
    switch (s) {
    case CAMERA_LASER_TRACK_CONFIRMING: return "confirming";
    case CAMERA_LASER_TRACK_TRACKING: return "tracking";
    case CAMERA_LASER_TRACK_HOLDING: return "holding";
    case CAMERA_LASER_TRACK_REACQUIRING: return "reacquiring";
    default: return "lost";
    }
}

static const char *laser_select_name(uint8_t r)
{
    switch (r) {
    case custom_cv::LASER_SEL_BEST_APPEARANCE: return "appearance";
    case custom_cv::LASER_SEL_TRACK_NEAR: return "track_near";
    case custom_cv::LASER_SEL_TRACK_HOLD: return "track_hold";
    case custom_cv::LASER_SEL_CONFIRMING: return "confirming";
    case custom_cv::LASER_SEL_REACQUIRE: return "reacquire";
    default: return "none";
    }
}

static const char *laser_fail_name(uint8_t r)
{
    switch (r) {
    case custom_cv::LASER_FAIL_AREA_MIN: return "area_min";
    case custom_cv::LASER_FAIL_AREA_MAX: return "area_max";
    case custom_cv::LASER_FAIL_ASPECT: return "aspect";
    case custom_cv::LASER_FAIL_DENSITY: return "density";
    case custom_cv::LASER_FAIL_MEAN: return "mean";
    case custom_cv::LASER_FAIL_PEAK: return "peak";
    case custom_cv::LASER_FAIL_CHROMA: return "chroma";
    case custom_cv::LASER_FAIL_MERGE_MIN: return "merge_min";
    default: return "other";
    }
}

static inline float laser_dist2(float ax, float ay, float bx, float by)
{
    const float dx = ax - bx;
    const float dy = ay - by;
    return dx * dx + dy * dy;
}

static inline float laser_appearance_score(const custom_cv::Detection &d)
{
    return custom_cv::laserAppearanceScore(d);
}

static uint8_t g_laser_select_reason = custom_cv::LASER_SEL_NONE;
static uint8_t g_laser_reject_flags = 0;

// Appearance-first candidate pick. Distance is a secondary preference among
// similar-quality blobs — it must not let a weak nearby reflection beat a
// substantially stronger laser inside the reacquisition range.
//
// When prev_valid:
//   - Consider all candidates within outer_gate (reacq range).
//   - Rank by laserAppearanceScore (primary).
//   - Among candidates with appearance >= best_app / dominate, prefer nearer
//     (stability / anti-chatter).
//   - If the global appearance best is >= dominate * best-near appearance,
//     take the global best even when farther than the near gate.
static int select_laser_candidate(const custom_cv::Result &r, bool prev_valid,
                                  float prev_x, float prev_y, float outer_gate,
                                  float near_gate, float *out_dist,
                                  bool *out_appearance_upgrade)
{
    if (out_dist) *out_dist = 0.0f;
    if (out_appearance_upgrade) *out_appearance_upgrade = false;
    if (!r.laser_count) return -1;

    int best_app_i = -1;
    float best_app = -1.0f;
    float best_app_dist = 0.0f;

    int best_near_i = -1;
    float best_near_app = -1.0f;
    float best_near_dist = 0.0f;

    for (uint8_t i = 0; i < r.laser_count; ++i) {
        const custom_cv::Detection &d = r.lasers[i];
        if (!d.found) continue;
        const float cx = (float)d.center.x;
        const float cy = (float)d.center.y;
        float dist = 0.0f;
        if (prev_valid) {
            dist = sqrtf(laser_dist2(cx, cy, prev_x, prev_y));
            if (outer_gate > 0.0f && dist > outer_gate) continue;
        }
        const float app = laser_appearance_score(d);
        if (app > best_app) {
            best_app = app;
            best_app_i = (int)i;
            best_app_dist = dist;
        } else if (app == best_app && best_app_i >= 0 && dist < best_app_dist) {
            best_app_i = (int)i;
            best_app_dist = dist;
        }
        if (prev_valid && near_gate > 0.0f && dist <= near_gate) {
            if (app > best_near_app ||
                (app == best_near_app && dist < best_near_dist)) {
                best_near_app = app;
                best_near_i = (int)i;
                best_near_dist = dist;
            }
        }
    }

    if (best_app_i < 0) return -1;

    // No previous lock, or nothing in the near gate: pure appearance.
    if (!prev_valid || best_near_i < 0) {
        if (out_dist) *out_dist = best_app_dist;
        if (out_appearance_upgrade) *out_appearance_upgrade = prev_valid;
        return best_app_i;
    }

    // Stronger spatial component must win even if farther than the near gate.
    if (best_app >= best_near_app * kLaserAppearanceDominate &&
        best_app_i != best_near_i) {
        if (out_dist) *out_dist = best_app_dist;
        if (out_appearance_upgrade) *out_appearance_upgrade = true;
        return best_app_i;
    }

    // Similar quality: stay with the nearer association for stability.
    if (out_dist) *out_dist = best_near_dist;
    return best_near_i;
}

static void publish_laser_result(custom_cv::Result &result, bool found)
{
    if (!found) {
        result.laser = {};
        result.height_cm = NAN;
        return;
    }
    result.laser = laser_track.det;
    result.laser.found = true;
    result.laser.center.x = (int16_t)lroundf(laser_track.x);
    result.laser.center.y = (int16_t)lroundf(laser_track.y);
    const float mm = custom_cv::laserDistanceMm(laser_track.y, sample_height, config);
    result.height_cm = isfinite(mm) ? mm / 10.0f : NAN;
}

static void laser_track_reset()
{
    laser_track = {};
    laser_track.state = CAMERA_LASER_TRACK_LOST;
}

static void laser_track_accept(const custom_cv::Detection &d, float meas_x,
                               float meas_y, float dist, bool smooth,
                               uint8_t select_reason)
{
    laser_track.det = d;
    laser_track.dist_prev = dist;
    if (!smooth || laser_track.state == CAMERA_LASER_TRACK_LOST ||
        laser_track.state == CAMERA_LASER_TRACK_CONFIRMING) {
        laser_track.x = meas_x;
        laser_track.y = meas_y;
    } else {
        const float a = laser_track_cfg.smooth_alpha;
        laser_track.x = a * meas_x + (1.0f - a) * laser_track.x;
        laser_track.y = a * meas_y + (1.0f - a) * laser_track.y;
    }
    laser_track.hold_left = laser_track_cfg.hold_frames;
    laser_track.state = CAMERA_LASER_TRACK_TRACKING;
    laser_track.flags = 1u << 1; // confirmed
    laser_track.streak = 0;
    g_laser_select_reason = select_reason;
}

// Associate this frame's laser candidates with the previous lock, confirm new
// detections, hold through brief misses, and reacquire on legitimate jumps.
// Appearance/component quality outranks near-gate distance association.
static void update_laser_track(custom_cv::Result &result)
{
    laser_track.candidate_count = result.laser_count;
    laser_track.flags = 0;
    g_laser_reject_flags = result.laser_reject_flags;
    g_laser_select_reason = result.laser_select_reason;

    const bool have_lock =
        laser_track.state == CAMERA_LASER_TRACK_TRACKING ||
        laser_track.state == CAMERA_LASER_TRACK_HOLDING ||
        laser_track.state == CAMERA_LASER_TRACK_REACQUIRING;
    const float assoc_gate = laser_track_cfg.max_assoc_dist;
    const float reac_gate = laser_track_cfg.max_reacquire_dist;

    float pick_dist = 0.0f;
    bool appearance_upgrade = false;
    const int pick_i = select_laser_candidate(
        result, have_lock, laser_track.x, laser_track.y,
        have_lock ? reac_gate : 0.0f, have_lock ? assoc_gate : 0.0f,
        &pick_dist, &appearance_upgrade);

    // Pure appearance pick with no lock (lost / cold start).
    float lost_dist = 0.0f;
    const int lost_i = (!have_lock)
        ? select_laser_candidate(result, false, 0.0f, 0.0f, 0.0f, 0.0f,
                                 &lost_dist, nullptr)
        : -1;

    switch (laser_track.state) {
    case CAMERA_LASER_TRACK_TRACKING:
    case CAMERA_LASER_TRACK_HOLDING:
        if (pick_i >= 0) {
            const custom_cv::Detection &d = result.lasers[pick_i];
            const bool in_near = pick_dist <= assoc_gate;
            if (appearance_upgrade && !in_near) {
                // Dominating laser outside the near gate: snap immediately so
                // hold/reacquire cannot keep an inferior reflection forever.
                laser_track_accept(d, (float)d.center.x, (float)d.center.y,
                                   pick_dist, false,
                                   custom_cv::LASER_SEL_BEST_APPEARANCE);
            } else if (appearance_upgrade) {
                laser_track_accept(d, (float)d.center.x, (float)d.center.y,
                                   pick_dist, true,
                                   custom_cv::LASER_SEL_BEST_APPEARANCE);
            } else {
                laser_track_accept(d, (float)d.center.x, (float)d.center.y,
                                   pick_dist, true,
                                   custom_cv::LASER_SEL_TRACK_NEAR);
            }
            publish_laser_result(result, true);
            return;
        }
        if (laser_track.hold_left > 0) {
            --laser_track.hold_left;
            laser_track.state = CAMERA_LASER_TRACK_HOLDING;
            laser_track.flags = (1u << 1) | (1u << 2);
            laser_track.dist_prev = 0.0f;
            g_laser_select_reason = custom_cv::LASER_SEL_TRACK_HOLD;
            publish_laser_result(result, true);
            return;
        }
        laser_track_reset();
        g_laser_select_reason = custom_cv::LASER_SEL_NONE;
        publish_laser_result(result, false);
        return;

    case CAMERA_LASER_TRACK_REACQUIRING: {
        // Appearance-first pick relative to the pending target; a dominating
        // better blob may replace the pending before confirmation completes.
        float pend_dist = 0.0f;
        bool pend_upgrade = false;
        const int pend_i = select_laser_candidate(
            result, true, laser_track.pending_x, laser_track.pending_y,
            reac_gate, assoc_gate, &pend_dist, &pend_upgrade);
        if (pend_i >= 0) {
            const custom_cv::Detection &d = result.lasers[pend_i];
            // If a much stronger candidate appears, adopt it as the new pending.
            if (pend_upgrade ||
                laser_appearance_score(d) >=
                    laser_appearance_score(laser_track.det) * kLaserAppearanceDominate) {
                laser_track.pending_x = (float)d.center.x;
                laser_track.pending_y = (float)d.center.y;
                laser_track.det = d;
            } else {
                laser_track.pending_x = (float)d.center.x;
                laser_track.pending_y = (float)d.center.y;
            }
            ++laser_track.streak;
            laser_track.dist_prev = sqrtf(laser_dist2(
                laser_track.pending_x, laser_track.pending_y,
                laser_track.x, laser_track.y));
            laser_track.flags = (1u << 0) | (1u << 1) | (1u << 3);
            g_laser_select_reason = custom_cv::LASER_SEL_REACQUIRE;
            if (laser_track.hold_left > 0) --laser_track.hold_left;
            if (laser_track.streak >= laser_track_cfg.reacquire_frames ||
                pend_upgrade) {
                laser_track_accept(d, laser_track.pending_x,
                                   laser_track.pending_y,
                                   laser_track.dist_prev, false,
                                   pend_upgrade ? custom_cv::LASER_SEL_BEST_APPEARANCE
                                                : custom_cv::LASER_SEL_REACQUIRE);
            }
            publish_laser_result(result, true);
            return;
        }
        if (pick_i >= 0 && !appearance_upgrade) {
            // Weaker original association returned — resume near track.
            const custom_cv::Detection &d = result.lasers[pick_i];
            laser_track_accept(d, (float)d.center.x, (float)d.center.y,
                               pick_dist, true, custom_cv::LASER_SEL_TRACK_NEAR);
            publish_laser_result(result, true);
            return;
        }
        if (laser_track.hold_left > 0) {
            --laser_track.hold_left;
            laser_track.flags = (1u << 1) | (1u << 2) | (1u << 3);
            g_laser_select_reason = custom_cv::LASER_SEL_TRACK_HOLD;
            publish_laser_result(result, true);
            return;
        }
        laser_track.state = CAMERA_LASER_TRACK_CONFIRMING;
        laser_track.streak = 0;
        laser_track.flags = 1u << 0;
        g_laser_select_reason = custom_cv::LASER_SEL_CONFIRMING;
        publish_laser_result(result, false);
        return;
    }

    case CAMERA_LASER_TRACK_CONFIRMING: {
        float pend_dist = 0.0f;
        bool pend_upgrade = false;
        const int pend_i = select_laser_candidate(
            result, true, laser_track.pending_x, laser_track.pending_y,
            reac_gate, assoc_gate, &pend_dist, &pend_upgrade);
        if (pend_i >= 0) {
            const custom_cv::Detection &d = result.lasers[pend_i];
            laser_track.pending_x = (float)d.center.x;
            laser_track.pending_y = (float)d.center.y;
            laser_track.det = d;
            laser_track.dist_prev = pend_dist;
            ++laser_track.streak;
            laser_track.flags = 1u << 0;
            g_laser_select_reason = custom_cv::LASER_SEL_CONFIRMING;
            if (laser_track.streak >= laser_track_cfg.confirm_frames) {
                laser_track_accept(d, laser_track.pending_x,
                                   laser_track.pending_y, pend_dist, false,
                                   custom_cv::LASER_SEL_CONFIRMING);
                publish_laser_result(result, true);
            } else {
                publish_laser_result(result, false);
            }
            return;
        }
        if (lost_i >= 0 || pick_i >= 0) {
            const int ni = pick_i >= 0 ? pick_i : lost_i;
            const custom_cv::Detection &d = result.lasers[ni];
            laser_track.pending_x = (float)d.center.x;
            laser_track.pending_y = (float)d.center.y;
            laser_track.det = d;
            laser_track.streak = 1;
            laser_track.dist_prev = 0.0f;
            laser_track.flags = 1u << 0;
            g_laser_select_reason = custom_cv::LASER_SEL_CONFIRMING;
            publish_laser_result(result, false);
            return;
        }
        laser_track_reset();
        g_laser_select_reason = custom_cv::LASER_SEL_NONE;
        publish_laser_result(result, false);
        return;
    }

    case CAMERA_LASER_TRACK_LOST:
    default:
        if (lost_i >= 0) {
            const custom_cv::Detection &d = result.lasers[lost_i];
            laser_track.pending_x = (float)d.center.x;
            laser_track.pending_y = (float)d.center.y;
            laser_track.det = d;
            laser_track.streak = 1;
            laser_track.state = CAMERA_LASER_TRACK_CONFIRMING;
            laser_track.dist_prev = 0.0f;
            laser_track.flags = 1u << 0;
            g_laser_select_reason = custom_cv::LASER_SEL_CONFIRMING;
            if (laser_track_cfg.confirm_frames <= 1) {
                laser_track_accept(d, laser_track.pending_x,
                                   laser_track.pending_y, 0.0f, false,
                                   custom_cv::LASER_SEL_BEST_APPEARANCE);
                publish_laser_result(result, true);
            } else {
                publish_laser_result(result, false);
            }
            return;
        }
        laser_track_reset();
        g_laser_select_reason = custom_cv::LASER_SEL_NONE;
        publish_laser_result(result, false);
        return;
    }
}

void finish_fused_stats(uint64_t sum_v, const uint64_t q_sum[4],
                        const uint32_t q_count[4], uint32_t hot, uint32_t sat,
                        const uint32_t hist64[64])
{
    const uint16_t prev_bloom = fused_stats.laser_bloom_area;
    fused_stats = {};
    fused_stats.laser_bloom_area = prev_bloom; // kept until detect updates it
    if (pixel_count == 0) return;
    fused_stats.mean_v = static_cast<uint8_t>(sum_v / pixel_count);
    fused_stats.hot_permille = static_cast<uint16_t>(
        (hot * 1000ull) / pixel_count);
    fused_stats.sat_permille = static_cast<uint16_t>(
        (sat * 1000ull) / pixel_count);
    uint8_t bright = 0;
    uint8_t dark = 255;
    for (int i = 0; i < 4; ++i) {
        if (!q_count[i]) continue;
        const uint8_t m = static_cast<uint8_t>(q_sum[i] / q_count[i]);
        if (m > bright) bright = m;
        if (m < dark) dark = m;
    }
    fused_stats.bright_v = bright;
    fused_stats.dark_v = dark;
    // ~20th percentile from 64 bins of width 4 (V 0..255).
    const uint32_t target = (pixel_count * 20u) / 100u;
    uint32_t cum = 0;
    uint8_t p20 = 0;
    for (int b = 0; b < 64; ++b) {
        cum += hist64[b];
        if (cum >= target) {
            p20 = static_cast<uint8_t>(b * 4u + 2u);
            break;
        }
        if (b == 63) p20 = 255;
    }
    fused_stats.dark_p20 = p20;
}

custom_detection_stage_times_t last_stage_times = {};
int64_t last_mask_bits_us = 0;
int64_t last_fill_enclosed_us = 0;

void build_masks_from_sample(void)
{
    last_mask_bits_us = 0;
    last_fill_enclosed_us = 0;
    if (!mask_green || !mask_laser || !sampled_frame || !color_lut ||
        mask_bytes == 0 || pixel_count == 0) return;
    const int64_t t_bits0 = esp_timer_get_time();
    memset(mask_green, 0, mask_bytes);
    memset(mask_laser, 0, mask_bytes);
    for (uint32_t i = 0; i < pixel_count; ++i) {
        const uint8_t flags = color_lut[sampled_frame[i]];
        if ((flags & (custom_cv::COLOR_GREEN | custom_cv::COLOR_LASER)) == 0) continue;
        const uint8_t bit = (uint8_t)(1u << (i & 7));
        const uint32_t byte = i >> 3;
        if (flags & custom_cv::COLOR_GREEN) mask_green[byte] |= bit;
        if (flags & custom_cv::COLOR_LASER) mask_laser[byte] |= bit;
    }
    last_mask_bits_us = esp_timer_get_time() - t_bits0;
    // Same-task use of workspace after detectFast — never concurrent with JPEG.
    const int64_t t_fill0 = esp_timer_get_time();
    custom_cv::fillEnclosedHighlights(mask_green, sampled_frame,
                                      sample_width, sample_height, workspace);
    last_fill_enclosed_us = esp_timer_get_time() - t_fill0;
}
}

extern "C" bool custom_detection_init(int width, int height)
{
    if (width <= 0 || height <= 0 || width > INT16_MAX || height > INT16_MAX) {
        ESP_LOGE(TAG, "Invalid detector dimensions %dx%d", width, height);
        return false;
    }
    if (!g_summary_mtx) {
        g_summary_mtx = xSemaphoreCreateMutex();
    }

    source_width = width;
    source_height = height;
    sample_width = (width + SAMPLE_STEP - 1) / SAMPLE_STEP;
    sample_height = (height + SAMPLE_STEP - 1) / SAMPLE_STEP;
    pixel_count = static_cast<uint32_t>(sample_width) * static_cast<uint32_t>(sample_height);
    // uint16 flood queue indices require n <= 65535 (CIF sample is 29600).
    if (pixel_count == 0 || pixel_count > 65535u) {
        ESP_LOGE(TAG, "Sample pixel count %u unsupported for uint16 queue",
                 (unsigned)pixel_count);
        return false;
    }
    visited_bytes = (pixel_count + 7u) / 8u;
    mask_bytes = visited_bytes;
    const float scale = static_cast<float>(pixel_count) / (320.0f * 240.0f);
    config.min_green_area = static_cast<uint32_t>(config.min_green_area * scale + 0.5f);
    if (config.min_green_area < 1) config.min_green_area = 1;
    config.min_green_side = static_cast<uint16_t>(config.min_green_side * sqrtf(scale) + 0.5f);
    if (config.min_green_side < 1) config.min_green_side = 1;
    config.max_laser_area = static_cast<uint32_t>(config.max_laser_area * scale + 0.5f);
    if (config.laser_max_merged_area == 0) {
        config.laser_max_merged_area = config.max_laser_area * 2u;
    } else {
        config.laser_max_merged_area =
            static_cast<uint32_t>(config.laser_max_merged_area * scale + 0.5f);
    }

    visited = static_cast<uint8_t *>(heap_caps_calloc(
        visited_bytes, sizeof(uint8_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    outside = static_cast<uint8_t *>(heap_caps_calloc(
        visited_bytes, sizeof(uint8_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    // Approach 1: COLOR_GREEN bitset only (~3.7 KB). Prefer internal SRAM so
    // Phase A / seed / growth avoid PSRAM LUT random access for green tests.
    class_green = static_cast<uint8_t *>(heap_caps_calloc(
        visited_bytes, sizeof(uint8_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    bool class_green_internal = class_green != nullptr;
    if (!class_green) {
        class_green = static_cast<uint8_t *>(heap_caps_calloc(
            visited_bytes, sizeof(uint8_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        class_green_internal = false;
    }
    // uint16 indices (~59 KB at 200x148). Kept in PSRAM so Wi-Fi retains
    // internal TX buffers (a prior full internal queue broke SoftAP).
    queue = static_cast<uint16_t *>(heap_caps_malloc(
        pixel_count * sizeof(uint16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    bool queue_in_psram = queue != nullptr;
    if (!queue) {
        queue = static_cast<uint16_t *>(heap_caps_malloc(
            pixel_count * sizeof(uint16_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        queue_in_psram = false;
    }
    color_lut = static_cast<uint8_t *>(heap_caps_malloc(
        COLOR_LUT_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    sampled_frame = static_cast<uint16_t *>(heap_caps_malloc(
        pixel_count * sizeof(uint16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    mask_green = static_cast<uint8_t *>(heap_caps_malloc(
        mask_bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    mask_laser = static_cast<uint8_t *>(heap_caps_malloc(
        mask_bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!visited || !outside || !class_green || !queue || !color_lut || !sampled_frame ||
        !mask_green || !mask_laser) {
        heap_caps_free(visited);
        heap_caps_free(outside);
        heap_caps_free(class_green);
        heap_caps_free(queue);
        heap_caps_free(color_lut);
        heap_caps_free(sampled_frame);
        heap_caps_free(mask_green);
        heap_caps_free(mask_laser);
        visited = nullptr;
        outside = nullptr;
        class_green = nullptr;
        queue = nullptr;
        color_lut = nullptr;
        sampled_frame = nullptr;
        mask_green = nullptr;
        mask_laser = nullptr;
        return false;
    }

    workspace = {};
    workspace.visited = visited;
    workspace.visited_bytes = visited_bytes;
    workspace.queue = queue;
    workspace.queue_entries = pixel_count;
    workspace.outside = outside;
    workspace.outside_bytes = visited_bytes;
    workspace.outside_valid = false;
    workspace.class_green = class_green;
    workspace.class_bytes = visited_bytes;
    workspace.class_green_valid = false;
    custom_cv::buildColorLut(color_lut, config);
    laser_track_reset();
    ESP_LOGI(TAG,
             "Sampling %dx%d -> %dx%d (step %d); queue %u B %s; class_green %u B %s; "
             "masks %u B; outside %u",
             source_width, source_height, sample_width, sample_height, SAMPLE_STEP,
             static_cast<unsigned>(pixel_count * sizeof(uint16_t)),
             queue_in_psram ? "PSRAM" : "internal",
             static_cast<unsigned>(visited_bytes),
             class_green_internal ? "internal" : "PSRAM",
             static_cast<unsigned>(mask_bytes * 2u),
             static_cast<unsigned>(visited_bytes));
    ESP_LOGI(TAG,
             "Laser track: confirm=%u hold=%u reacq=%u alpha=%.2f assoc=%.0f reacq_dist=%.0f",
             laser_track_cfg.confirm_frames, laser_track_cfg.hold_frames,
             laser_track_cfg.reacquire_frames, laser_track_cfg.smooth_alpha,
             laser_track_cfg.max_assoc_dist, laser_track_cfg.max_reacquire_dist);
    return true;
}

extern "C" void custom_detection_last_stage_times(custom_detection_stage_times_t *out)
{
    if (!out) return;
    *out = last_stage_times;
}

extern "C" void custom_detection_process(const uint16_t *pixels, int width, int height,
                                           camera_detection_summary_t *summary)
{
    if (summary) *summary = {};
    last_stage_times = {};
    if (!pixels || !visited || !queue || !sampled_frame || !color_lut ||
        width != source_width || height != source_height) return;

    const int mid_x = sample_width / 2;
    const int mid_y = sample_height / 2;
    uint64_t sum_v = 0;
    uint64_t q_sum[4] = {};
    uint32_t q_count[4] = {};
    uint32_t hot = 0;
    uint32_t sat = 0;
    uint32_t hist64[64] = {};

    // Downsample + byte-swap + AE + Approach-1 green bitset share one pass.
    // class_green mirrors COLOR_GREEN from the same LUT load used for AE hot.
    // Per-row brightness for the banding probe is accumulated here (no second
    // full-frame walk). Saturation + 64-bin hist fuse into the same walk.
    const int64_t t_sample0 = esp_timer_get_time();
    workspace.outside_valid = false;
    workspace.class_green_valid = false;
    memset(class_green, 0, visited_bytes);
    for (int y = 0, sy = 0; y < height; y += SAMPLE_STEP, ++sy) {
        const uint16_t *row = pixels + static_cast<size_t>(y) * width;
        uint16_t *sample_row = sampled_frame + static_cast<size_t>(sy) * sample_width;
        const int q_row = (sy < mid_y) ? 0 : 2;
        uint32_t row_sum = 0;
        uint32_t row_n = 0;
        for (int x = 0, sx = 0; x < width; x += SAMPLE_STEP, ++sx) {
            // esp32-camera supplies RGB565 as MSB-first bytes. ESP32 is
            // little-endian, so the uint16_t load is byte-swapped.
            const uint16_t p = __builtin_bswap16(row[x]);
            sample_row[sx] = p;
            const uint8_t v = custom_cv::rgb565Value(p);
            sum_v += v;
            row_sum += v;
            ++row_n;
            hist64[v >> 2] += 1u;
            if (v >= 250u) ++sat;
            const uint8_t flags = color_lut[p];
            if (flags & custom_cv::COLOR_LASER) ++hot;
            if (flags & custom_cv::COLOR_GREEN) {
                const uint32_t si =
                    (uint32_t)sy * (uint32_t)sample_width + (uint32_t)sx;
                custom_cv::bitSet(class_green, si);
            }
            const int q = q_row + (sx < mid_x ? 0 : 1);
            q_sum[q] += v;
            ++q_count[q];
        }
        if (sy < kMaxSampleRows && row_n > 0) {
            row_mean_v[sy] = static_cast<uint8_t>(row_sum / row_n);
        }
    }
    workspace.class_green_valid = true;
    last_stage_times.sample_us = esp_timer_get_time() - t_sample0;

    const int64_t t_ae0 = esp_timer_get_time();
    finish_fused_stats(sum_v, q_sum, q_count, hot, sat, hist64);
    last_stage_times.ae_finish_us = esp_timer_get_time() - t_ae0;

    // Banding summary from the row means gathered above (O(sample_height)).
    {
        camera_banding_stats_t b = {};
        b.frame_seq = frame_number + 1u;  // about to match post-increment logging
        b.frame_mean_v = fused_stats.mean_v;
        b.first_dark_row = -1;
        b.darkest_row = -1;
        b.centroid_y = -1;
        b.centroid_shift = -1;
        const int rows = (sample_height < kMaxSampleRows) ? sample_height : kMaxSampleRows;
        // Moderate gray bars (prior captures: darkest ~70–75% of frame mean).
        const uint8_t dark_thresh =
            (b.frame_mean_v > 0)
                ? static_cast<uint8_t>((uint16_t)b.frame_mean_v * 85u / 100u)
                : 0;
        uint8_t darkest_mean = 255;
        uint16_t dark_count = 0;
        uint16_t run = 0;
        uint16_t max_run = 0;
        uint32_t cent_num = 0;
        uint32_t cent_den = 0;
        for (int sy = 0; sy < rows; ++sy) {
            const uint8_t rm = row_mean_v[sy];
            if (rm < darkest_mean) {
                darkest_mean = rm;
                b.darkest_row = static_cast<int16_t>(sy);
            }
            const bool dark = (dark_thresh > 0) && (rm <= dark_thresh);
            if (dark) {
                if (b.first_dark_row < 0) b.first_dark_row = static_cast<int16_t>(sy);
                ++dark_count;
                ++run;
                if (run > max_run) max_run = run;
                const uint32_t w = (dark_thresh >= rm) ? (uint32_t)(dark_thresh - rm + 1u) : 1u;
                cent_num += w * (uint32_t)sy;
                cent_den += w;
            } else {
                run = 0;
            }
        }
        b.dark_row_count = dark_count;
        b.max_dark_run = max_run;
        b.darkest_row_mean_v = (rows > 0) ? darkest_mean : 0;
        if (cent_den > 0) {
            b.centroid_y = static_cast<int16_t>(cent_num / cent_den);
            if (banding_prev_centroid >= 0) {
                const int d = (int)b.centroid_y - (int)banding_prev_centroid;
                b.centroid_shift = static_cast<int16_t>(d < 0 ? -d : d);
            }
            banding_prev_centroid = b.centroid_y;
        } else {
            banding_prev_centroid = -1;
        }
        banding_stats = b;
    }

    custom_cv::DetectFastProfile detect_prof = {};
    const int64_t t_detect0 = esp_timer_get_time();
    custom_cv::Result result = custom_cv::detectFast(
        sampled_frame, sample_width, sample_height, workspace, color_lut, config,
        &detect_prof);
    last_stage_times.detect_fast_us = esp_timer_get_time() - t_detect0;
    last_stage_times.detect_green_us = detect_prof.green_us;
    last_stage_times.detect_green_phase_a_us = detect_prof.green_phase_a_us;
    last_stage_times.detect_green_seed_us = detect_prof.green_seed_us;
    last_stage_times.detect_green_growth_us = detect_prof.green_growth_us;
    last_stage_times.detect_green_merge_us = detect_prof.green_merge_us;
    last_stage_times.detect_laser_us = detect_prof.laser_us;

    // Temporal association / confirm / hold / smooth on laser candidates.
    // Masks stay raw color tests — tracking only affects reported coordinates.
    update_laser_track(result);

    // Bloom area for AE: prefer this-frame detection, else last confirmed track.
    if (result.laser.found) {
        fused_stats.laser_bloom_area =
            result.laser.area > 65535u ? 65535u
                                      : static_cast<uint16_t>(result.laser.area);
    } else if (laser_track.det.found &&
               (laser_track.state == CAMERA_LASER_TRACK_TRACKING ||
                laser_track.state == CAMERA_LASER_TRACK_HOLDING)) {
        fused_stats.laser_bloom_area =
            laser_track.det.area > 65535u
                ? 65535u
                : static_cast<uint16_t>(laser_track.det.area);
    } else {
        fused_stats.laser_bloom_area = 0;
    }

    // Masks after detectFast so fillEnclosedHighlights reuses workspace safely
    // on this task only (JPEG path must never call into workspace).
    const int64_t t_masks0 = esp_timer_get_time();
    build_masks_from_sample();
    last_stage_times.masks_us = esp_timer_get_time() - t_masks0;
    last_stage_times.mask_bits_us = last_mask_bits_us;
    last_stage_times.fill_enclosed_us = last_fill_enclosed_us;

    if (summary) {
        summary->width = static_cast<uint16_t>(sample_width);
        summary->height = static_cast<uint16_t>(sample_height);
        summary->green_found = result.green.found;
        summary->laser_found = result.laser.found;
        summary->green_count = result.green_count;
        summary->laser_candidate_count = laser_track.candidate_count;
        summary->laser_track_state = laser_track.state;
        summary->laser_track_flags = laser_track.flags;
        summary->laser_select_reason = g_laser_select_reason;
        summary->laser_reject_flags = g_laser_reject_flags;
        {
            float d = laser_track.dist_prev;
            if (d < 0.0f) d = 0.0f;
            if (d > 4095.0f) d = 4095.0f;
            summary->laser_dist_prev_q4 = static_cast<uint16_t>(d * 16.0f + 0.5f);
        }
        if (result.laser.found || laser_track.det.found) {
            const custom_cv::Detection &ld =
                result.laser.found ? result.laser : laser_track.det;
            summary->laser_peak_v = ld.mean_value;
            summary->laser_mean_v = ld.mean_brightness;
            summary->laser_density_pct = ld.density_pct;
            summary->laser_chroma = ld.chroma_support;
        }
        for (uint8_t i = 0; i < result.green_count; ++i) {
            summary->green_boxes[i] = {
                result.greens[i].box.x, result.greens[i].box.y,
                result.greens[i].box.width, result.greens[i].box.height};
        }
        if (result.green.found) {
            summary->green_x = result.green.center.x;
            summary->green_y = result.green.center.y;
            summary->green_left = result.green.box.x;
            summary->green_top = result.green.box.y;
            summary->green_width = result.green.box.width;
            summary->green_height = result.green.box.height;
        }
        if (result.laser.found) {
            summary->laser_x = result.laser.center.x;
            summary->laser_y = result.laser.center.y;
            summary->laser_left = result.laser.box.x;
            summary->laser_top = result.laser.box.y;
            summary->laser_width = result.laser.box.width;
            summary->laser_height = result.laser.box.height;
            summary->laser_height_cm = result.height_cm;
        }
    }
    green_center.x = result.green.found ? result.green.center.x : 0;
    green_center.y = result.green.found ? result.green.center.y : 0;
    green_center.found = result.green.found;
    laser_center.x = result.laser.found ? result.laser.center.x : 0;
    laser_center.y = result.laser.found ? result.laser.center.y : 0;
    laser_center.found = result.laser.found;
    if (summary) {
        // H6: publish a consistent snapshot under mutex for AUTO consumers.
        if (!g_summary_mtx) {
            g_summary_mtx = xSemaphoreCreateMutex();
        }
        if (g_summary_mtx &&
            xSemaphoreTake(g_summary_mtx, pdMS_TO_TICKS(20)) == pdTRUE) {
            g_last_summary = *summary;
            g_last_summary_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
            g_last_summary_seq++;
            g_last_summary_valid = true;
            xSemaphoreGive(g_summary_mtx);
        } else {
            g_last_summary = *summary;
            g_last_summary_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
            g_last_summary_seq++;
            g_last_summary_valid = true;
        }
    }
    if ((++frame_number % 30u) != 0u) return;

    if (result.green.found) {
        ESP_LOGI(TAG, "Green targets=%u; largest center=(%d,%d), error=(%d,%d), area=%" PRIu32,
                 result.green_count,
                 result.green.center.x * SAMPLE_STEP, result.green.center.y * SAMPLE_STEP,
                 result.error_x * SAMPLE_STEP, result.error_y * SAMPLE_STEP,
                 result.green.area * SAMPLE_STEP * SAMPLE_STEP);
    } else {
        ESP_LOGI(TAG, "Green target: not found");
    }

    if (result.laser.found) {
        ESP_LOGI(TAG,
                 "Laser spot: center=(%d,%d) box=%dx%d area=%" PRIu32
                 " peak=%u mean=%u chroma=%u dens=%u%% height=%s cands=%u %s "
                 "sel=%s reject=0x%02x dist=%.1f",
                 result.laser.center.x * SAMPLE_STEP,
                 result.laser.center.y * SAMPLE_STEP,
                 result.laser.box.width * SAMPLE_STEP,
                 result.laser.box.height * SAMPLE_STEP,
                 result.laser.area * SAMPLE_STEP * SAMPLE_STEP,
                 (unsigned)result.laser.mean_value,
                 (unsigned)result.laser.mean_brightness,
                 (unsigned)result.laser.chroma_support,
                 (unsigned)result.laser.density_pct,
                 isfinite(result.height_cm) ? "ok" : "invalid",
                 laser_track.candidate_count, laser_track_name(laser_track.state),
                 laser_select_name(g_laser_select_reason),
                 (unsigned)g_laser_reject_flags, laser_track.dist_prev);
    } else {
        ESP_LOGI(TAG, "Laser spot: not found (cands=%u, %s, sel=%s reject=0x%02x)",
                 laser_track.candidate_count, laser_track_name(laser_track.state),
                 laser_select_name(g_laser_select_reason),
                 (unsigned)g_laser_reject_flags);
    }
    for (uint8_t i = 0; i < result.laser_count && i < 4; ++i) {
        const custom_cv::Detection &c = result.lasers[i];
        float dist = -1.0f;
        if (laser_track.state == CAMERA_LASER_TRACK_TRACKING ||
            laser_track.state == CAMERA_LASER_TRACK_HOLDING ||
            laser_track.state == CAMERA_LASER_TRACK_REACQUIRING) {
            dist = sqrtf(laser_dist2((float)c.center.x, (float)c.center.y,
                                     laser_track.x, laser_track.y));
        }
        ESP_LOGI(TAG,
                 "Laser cand[%u]: box=%dx%d@(%d,%d) area=%" PRIu32
                 " peak=%u mean=%u chroma=%u dens=%u%% score=%.1f dist=%.1f flags=0x%02x",
                 (unsigned)i, c.box.width, c.box.height, c.box.x, c.box.y,
                 c.area, (unsigned)c.mean_value, (unsigned)c.mean_brightness,
                 (unsigned)c.chroma_support, (unsigned)c.density_pct,
                 custom_cv::laserAppearanceScore(c), dist,
                 (unsigned)c.reject_flags);
    }
    for (uint8_t i = 0; i < result.laser_reject_count && i < 6; ++i) {
        const custom_cv::LaserRejectInfo &e = result.laser_rejects[i];
        ESP_LOGI(TAG,
                 "Laser reject[%u]: center=(%d,%d) area=%u peak=%u dens=%u%% "
                 "chroma=%u reason=%s(%u)",
                 (unsigned)i, (int)e.cx, (int)e.cy, (unsigned)e.area,
                 (unsigned)e.peak_v, (unsigned)e.density_pct, (unsigned)e.chroma,
                 laser_fail_name(e.reason), (unsigned)e.reason);
    }
}

extern "C" void custom_detection_get_centers(camera_center_point_t *green,
                                             camera_center_point_t *laser)
{
    if (green) *green = green_center;
    if (laser) *laser = laser_center;
}

extern "C" bool custom_detection_get_last_summary(camera_detection_summary_t *out,
                                                  uint32_t *age_ms,
                                                  uint32_t *frame_seq)
{
    if (!out) {
        return false;
    }
    if (!g_summary_mtx) {
        g_summary_mtx = xSemaphoreCreateMutex();
    }
    if (g_summary_mtx &&
        xSemaphoreTake(g_summary_mtx, pdMS_TO_TICKS(20)) == pdTRUE) {
        if (!g_last_summary_valid) {
            xSemaphoreGive(g_summary_mtx);
            return false;
        }
        *out = g_last_summary;
        const uint32_t stamp = g_last_summary_ms;
        const uint32_t seq = g_last_summary_seq;
        xSemaphoreGive(g_summary_mtx);
        if (age_ms) {
            const uint32_t now = (uint32_t)(esp_timer_get_time() / 1000ULL);
            *age_ms = now - stamp;
        }
        if (frame_seq) {
            *frame_seq = seq;
        }
        return true;
    }
    // Lock timeout: refuse rather than return a torn snapshot to flight control.
    return false;
}

extern "C" void custom_detection_scene_stats(camera_scene_stats_t *stats)
{
    if (!stats) return;
    *stats = fused_stats;
}

extern "C" void custom_detection_banding_stats(camera_banding_stats_t *stats)
{
    if (!stats) return;
    *stats = banding_stats;
}

extern "C" void custom_detection_write_masks(const uint16_t *pixels, int pixel_count_arg,
                                             uint8_t *green_bits, uint8_t *laser_bits)
{
    if (!green_bits || !laser_bits || pixel_count_arg <= 0) return;
    const int bytes = (pixel_count_arg + 7) / 8;
    memset(green_bits, 0, (size_t)bytes);
    memset(laser_bits, 0, (size_t)bytes);
    if (!pixels || !color_lut) return;
    for (int i = 0; i < pixel_count_arg; ++i) {
        const uint8_t flags = color_lut[pixels[i]];
        if ((flags & (custom_cv::COLOR_GREEN | custom_cv::COLOR_LASER)) == 0) continue;
        const uint8_t bit = (uint8_t)(1u << (i & 7));
        const int byte = i >> 3;
        if (flags & custom_cv::COLOR_GREEN) green_bits[byte] |= bit;
        if (flags & custom_cv::COLOR_LASER) laser_bits[byte] |= bit;
    }
    if (sample_width > 0 && sample_height > 0 &&
        pixel_count_arg == sample_width * sample_height) {
        // write_masks may run without a prior green Phase-A snapshot.
        workspace.outside_valid = false;
        custom_cv::fillEnclosedHighlights(green_bits, pixels, sample_width, sample_height,
                                          workspace);
    }
}

extern "C" const uint16_t *custom_detection_get_sampled_frame(int *width, int *height)
{
    if (width) *width = sample_width;
    if (height) *height = sample_height;
    return sampled_frame;
}

extern "C" bool custom_detection_get_preview(camera_preview_bundle_t *out)
{
    if (!out || !sampled_frame || !mask_green || !mask_laser ||
        sample_width <= 0 || sample_height <= 0 || mask_bytes == 0) {
        return false;
    }
    out->rgb565 = sampled_frame;
    out->green_mask = mask_green;
    out->laser_mask = mask_laser;
    out->width = sample_width;
    out->height = sample_height;
    out->mask_bytes = mask_bytes;
    return true;
}
