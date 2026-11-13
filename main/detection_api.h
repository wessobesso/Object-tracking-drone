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
typedef struct {
    uint8_t mean_v;
    uint8_t bright_v;
    uint8_t dark_v;
    uint16_t hot_permille;
} camera_scene_stats_t;

bool custom_detection_init(int width, int height);
void custom_detection_get_centers(camera_center_point_t *green,
                                  camera_center_point_t *laser);
void custom_detection_process(const uint16_t *pixels, int width, int height,
                              camera_detection_summary_t *summary);
void custom_detection_scene_stats(camera_scene_stats_t *stats);
// Packed test views of the same color tests the detector uses. One bit per
// pixel, row-major, bit 0 of each byte first. Green is the green test; laser
// is the bright low-saturation test, not a red mask.
void custom_detection_write_masks(const uint16_t *pixels, int pixel_count,
                                  uint8_t *green_bits, uint8_t *laser_bits);
const uint16_t *custom_detection_get_sampled_frame(int *width, int *height);

#ifdef __cplusplus
}
#endif

#endif
