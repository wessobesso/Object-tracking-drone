#ifndef DETECTION_API_H
#define DETECTION_API_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CAMERA_MAX_GREEN_BOXES 8

typedef struct {
    int16_t left;
    int16_t top;
    int16_t width;
    int16_t height;
} camera_detection_box_t;

// Laser tracker state exposed to the live-view UI / serial logs.
enum {
    CAMERA_LASER_TRACK_LOST = 0,
    CAMERA_LASER_TRACK_CONFIRMING = 1,
    CAMERA_LASER_TRACK_TRACKING = 2,
    CAMERA_LASER_TRACK_HOLDING = 3,
    CAMERA_LASER_TRACK_REACQUIRING = 4
};

typedef struct {
    uint16_t width;
    uint16_t height;
    bool green_found;
    bool laser_found;
    uint8_t green_count;
    camera_detection_box_t green_boxes[CAMERA_MAX_GREEN_BOXES];
    int16_t green_x;
    int16_t green_y;
    int16_t green_left;
    int16_t green_top;
    int16_t green_width;
    int16_t green_height;
    int16_t laser_x;
    int16_t laser_y;
    int16_t laser_left;
    int16_t laser_top;
    int16_t laser_width;
    int16_t laser_height;
    float laser_height_cm;
    // Temporal tracker debug (sample coordinates).
    uint8_t laser_candidate_count;
    uint8_t laser_track_state;     // CAMERA_LASER_TRACK_*
    uint8_t laser_track_flags;     // bit0 tentative, bit1 confirmed, bit2 holding, bit3 reacquiring
    uint16_t laser_dist_prev_q4;   // distance to previous lock in Q4 (px * 16)
    // Selected laser candidate quality / decision debug.
    uint8_t laser_select_reason;   // custom_cv::LASER_SEL_*
    uint8_t laser_reject_flags;    // custom_cv::LASER_REJECT_* observed this frame
    uint8_t laser_peak_v;
    uint8_t laser_mean_v;
    uint8_t laser_density_pct;
    uint16_t laser_chroma;
} camera_detection_summary_t;

// Center of the tracked box, in the same 200x148 sample coordinates as the
// live-view boxes. found is false and x/y are 0 when that target is absent.
typedef struct {
    int16_t x;
    int16_t y;
    bool found;
} camera_center_point_t;

// Scene brightness for manual exposure control. mean_v is whole-frame
// average max-channel (0..255). bright_v / dark_v are the brightest and
// darkest quadrant means — used when one side of the ground is lit more
// than the other. hot_permille is laser-white pixels per thousand.
// sat_permille counts V>=250 whites (independent of the laser LUT).
// dark_p20 is ~20th-percentile V from a 64-bin histogram fused in sampling.
// laser_bloom_area is the selected laser component area (sample px), 0 if none.
typedef struct {
    uint8_t mean_v;
    uint8_t bright_v;
    uint8_t dark_v;
    uint8_t dark_p20;
    uint16_t hot_permille;
    uint16_t sat_permille;
    uint16_t laser_bloom_area;
} camera_scene_stats_t;

// Horizontal banding probe on the last sampled frame (every-other camera FB
// row). Built from per-row means accumulated inside the existing sample loop.
typedef struct {
    uint32_t frame_seq;
    uint8_t frame_mean_v;
    uint8_t darkest_row_mean_v;
    uint16_t dark_row_count;
    uint16_t max_dark_run;
    int16_t first_dark_row;   // sample Y, or -1
    int16_t darkest_row;      // sample Y, or -1
    int16_t centroid_y;       // sample Y, or -1
    int16_t centroid_shift;   // abs delta vs previous frame centroid, or -1
} camera_banding_stats_t;

// Latest sampled frame + detection masks produced on the detection task.
// Masks use the same packing as before: one bit per pixel, row-major,
// bit 0 of each byte first. Buffers remain valid until the next
// custom_detection_process() call.
typedef struct {
    const uint16_t *rgb565;
    const uint8_t *green_mask;
    const uint8_t *laser_mask;
    int width;
    int height;
    size_t mask_bytes;
} camera_preview_bundle_t;

// Per-frame stage times from the last custom_detection_process() call (µs).
// sample_us includes downsample, byte-swap, and AE stat accumulation (one loop).
typedef struct {
    int64_t sample_us;
    int64_t ae_finish_us;
    int64_t detect_fast_us;
    int64_t detect_green_us;
    int64_t detect_green_phase_a_us;
    int64_t detect_green_seed_us;
    int64_t detect_green_growth_us;
    int64_t detect_green_merge_us;
    int64_t detect_laser_us;
    int64_t masks_us;
    int64_t mask_bits_us;
    int64_t fill_enclosed_us;
} custom_detection_stage_times_t;

bool custom_detection_init(int width, int height);
void custom_detection_get_centers(camera_center_point_t *green,
                                  camera_center_point_t *laser);
void custom_detection_process(const uint16_t *pixels, int width, int height,
                              camera_detection_summary_t *summary);
// Latest detection summary for autonomous control (sample 200x148 coords).
// Returns false if no frame has been processed yet. age_ms/seq optional.
bool custom_detection_get_last_summary(camera_detection_summary_t *out,
                                       uint32_t *age_ms, uint32_t *frame_seq);
// Copies the most recent stage times (detection-task only).
void custom_detection_last_stage_times(custom_detection_stage_times_t *out);
// Returns AE stats fused into the last custom_detection_process() sample pass.
void custom_detection_scene_stats(camera_scene_stats_t *stats);
// Returns banding stats from the last sample pass (no extra full-frame walk).
void custom_detection_banding_stats(camera_banding_stats_t *stats);
// Packed test views of the same color tests the detector uses. One bit per
// pixel, row-major, bit 0 of each byte first. Green is the green test; laser
// is the bright low-saturation test, not a red mask.
// Prefer custom_detection_get_preview() for the live path; this remains for
// callers that need masks into their own buffers (still uses detector workspace
// and must only run on the detection task).
void custom_detection_write_masks(const uint16_t *pixels, int pixel_count,
                                  uint8_t *green_bits, uint8_t *laser_bits);
const uint16_t *custom_detection_get_sampled_frame(int *width, int *height);
bool custom_detection_get_preview(camera_preview_bundle_t *out);

#ifdef __cplusplus
}
#endif

#endif
