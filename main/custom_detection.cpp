#include "green_detection_custom.h"
#include "detection_api.h"

#include <inttypes.h>
#include <esp_heap_caps.h>
#include <esp_log.h>

namespace {
constexpr char TAG[] = "GreenDetect";
constexpr size_t COLOR_LUT_BYTES = (size_t)UINT16_MAX + 1u;

uint8_t *visited = nullptr;
uint32_t *queue = nullptr;
uint8_t *color_lut = nullptr;
uint16_t *sampled_frame = nullptr;
uint32_t pixel_count = 0;
int source_width = 0, source_height = 0;
int sample_width = 0, sample_height = 0;
// Keep full-resolution sampling for detection, but stream a quarter-size preview
// to reduce raw Wi-Fi payloads and browser canvas work.
constexpr int SAMPLE_STEP = 2;
size_t visited_bytes = 0;
custom_cv::Workspace workspace = {};
custom_cv::Config config = custom_cv::defaultConfig();
uint32_t frame_number = 0;
camera_center_point_t green_center = {};
camera_center_point_t laser_center = {};
}

extern "C" bool custom_detection_init(int width, int height)
{
    if (width <= 0 || height <= 0 || width > INT16_MAX || height > INT16_MAX) {
        ESP_LOGE(TAG, "Invalid detector dimensions %dx%d", width, height);
        return false;
    }

    source_width = width;
    source_height = height;
    sample_width = (width + SAMPLE_STEP - 1) / SAMPLE_STEP;
    sample_height = (height + SAMPLE_STEP - 1) / SAMPLE_STEP;
    pixel_count = static_cast<uint32_t>(sample_width) * static_cast<uint32_t>(sample_height);
    visited_bytes = (pixel_count + 7u) / 8u;
    const float scale = static_cast<float>(pixel_count) / (320.0f * 240.0f);
    config.min_green_area = static_cast<uint32_t>(config.min_green_area * scale + 0.5f);
    if (config.min_green_area < 1) config.min_green_area = 1;
    config.min_green_side = static_cast<uint16_t>(config.min_green_side * sqrtf(scale) + 0.5f);
    if (config.min_green_side < 1) config.min_green_side = 1;
    config.max_laser_area = static_cast<uint32_t>(config.max_laser_area * scale + 0.5f);

    visited = static_cast<uint8_t *>(heap_caps_calloc(
        visited_bytes, sizeof(uint8_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    // This queue is one uint32 per sampled pixel (~118 KB at 200x148) and is
    // only walked by the detector task. It used to sit in internal RAM, which
    // left the Wi-Fi driver unable to allocate a transmit buffer. The station
    // then dropped as soon as the browser opened the live view.
    queue = static_cast<uint32_t *>(heap_caps_malloc(
        pixel_count * sizeof(uint32_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    bool queue_in_psram = queue != nullptr;
    if (!queue) {
        queue = static_cast<uint32_t *>(heap_caps_malloc(
            pixel_count * sizeof(uint32_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        queue_in_psram = false;
    }
    color_lut = static_cast<uint8_t *>(heap_caps_malloc(
        COLOR_LUT_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    sampled_frame = static_cast<uint16_t *>(heap_caps_malloc(
        pixel_count * sizeof(uint16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!visited || !queue || !color_lut || !sampled_frame) {
        heap_caps_free(visited);
        heap_caps_free(queue);
        heap_caps_free(color_lut);
        heap_caps_free(sampled_frame);
        visited = nullptr;
        queue = nullptr;
        color_lut = nullptr;
        sampled_frame = nullptr;
        return false;
    }

    workspace = {visited, visited_bytes, queue, pixel_count};
    custom_cv::buildColorLut(color_lut, config);
    ESP_LOGI(TAG, "Sampling %dx%d -> %dx%d (step %d); detector queue %u bytes in %s",
             source_width, source_height, sample_width, sample_height, SAMPLE_STEP,
             static_cast<unsigned>(pixel_count * sizeof(uint32_t)),
             queue_in_psram ? "PSRAM" : "internal RAM");
    return true;
}

extern "C" void custom_detection_process(const uint16_t *pixels, int width, int height,
                                           camera_detection_summary_t *summary)
{
    if (summary) *summary = {};
    if (!pixels || !visited || !queue || !sampled_frame ||
        width != source_width || height != source_height) return;

    for (int y = 0, sy = 0; y < height; y += SAMPLE_STEP, ++sy) {
        const uint16_t *row = pixels + static_cast<size_t>(y) * width;
        uint16_t *sample_row = sampled_frame + static_cast<size_t>(sy) * sample_width;
        for (int x = 0, sx = 0; x < width; x += SAMPLE_STEP, ++sx) {
            // esp32-camera supplies RGB565 as MSB-first bytes. ESP32 is
            // little-endian, so the uint16_t load is byte-swapped.
            sample_row[sx] = __builtin_bswap16(row[x]);
        }
    }

    const custom_cv::Result result = custom_cv::detectFast(
        sampled_frame, sample_width, sample_height, workspace, color_lut, config);
    if (summary) {
        summary->width = static_cast<uint16_t>(sample_width);
        summary->height = static_cast<uint16_t>(sample_height);
        summary->green_found = result.green.found;
        summary->laser_found = result.laser.found;
        summary->green_count = result.green_count;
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
        if (isfinite(result.height_cm)) {
            ESP_LOGI(TAG, "Laser spot: center=(%d,%d), area=%" PRIu32 ", estimated height=%.1f cm",
                     result.laser.center.x * SAMPLE_STEP, result.laser.center.y * SAMPLE_STEP,
                     result.laser.area * SAMPLE_STEP * SAMPLE_STEP, result.height_cm);
        } else {
            ESP_LOGI(TAG, "Laser spot: center=(%d,%d), area=%" PRIu32 ", height geometry invalid",
                     result.laser.center.x * SAMPLE_STEP, result.laser.center.y * SAMPLE_STEP,
                     result.laser.area * SAMPLE_STEP * SAMPLE_STEP);
        }
    } else {
        ESP_LOGI(TAG, "Laser spot: not found");
    }
}

extern "C" void custom_detection_get_centers(camera_center_point_t *green,
                                             camera_center_point_t *laser)
{
    if (green) *green = green_center;
    if (laser) *laser = laser_center;
}

extern "C" void custom_detection_write_masks(const uint16_t *pixels, int pixel_count,
                                             uint8_t *green_bits, uint8_t *laser_bits)
{
    if (!green_bits || !laser_bits || pixel_count <= 0) return;
    const int bytes = (pixel_count + 7) / 8;
    memset(green_bits, 0, (size_t)bytes);
    memset(laser_bits, 0, (size_t)bytes);
    if (!pixels || !color_lut) return;
    for (int i = 0; i < pixel_count; ++i) {
        const uint8_t flags = color_lut[pixels[i]];
        if ((flags & (custom_cv::COLOR_GREEN | custom_cv::COLOR_LASER)) == 0) continue;
        const uint8_t bit = (uint8_t)(1u << (i & 7));
        const int byte = i >> 3;
        if (flags & custom_cv::COLOR_GREEN) green_bits[byte] |= bit;
        if (flags & custom_cv::COLOR_LASER) laser_bits[byte] |= bit;
    }
    if (sample_width > 0 && sample_height > 0 &&
        pixel_count == sample_width * sample_height) {
        custom_cv::fillEnclosedHighlights(green_bits, pixels, sample_width, sample_height, workspace);
    }
}

extern "C" const uint16_t *custom_detection_get_sampled_frame(int *width, int *height)
{
    if (width) *width = sample_width;
    if (height) *height = sample_height;
    return sampled_frame;
}
