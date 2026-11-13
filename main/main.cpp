/*
 * SPDX-FileCopyrightText: 2023 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: CC0-1.0
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>

#include <esp_log.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_system.h"
#include "esp_timer.h"

#include "esp_camera.h"
#include "detection_api.h"
#include "fc_command_centre.h"
#include "web_server.h"

#if defined(CONFIG_CAMERA_MODULE_FREENOVE_S3_WROOM) || defined(CONFIG_CAMERA_MODULE_ESP_S3_EYE)
#if defined(CONFIG_CAMERA_MODULE_FREENOVE_S3_WROOM)
#define CAMERA_MODULE_NAME "Freenove ESP32-S3-WROOM"
#else
#define CAMERA_MODULE_NAME "ESP-S3-EYE"
#endif
// Freenove ESP32-S3-WROOM camera pinout matches ESP-S3-EYE.
#define CAM_PIN_PWDN    -1 //power down is not used
#define CAM_PIN_RESET   -1 //software reset will be performed
#define CAM_PIN_XCLK    15
#define CAM_PIN_SIOD    4
#define CAM_PIN_SIOC    5

#define CAM_PIN_D7      16
#define CAM_PIN_D6      17
#define CAM_PIN_D5      18
#define CAM_PIN_D4      12
#define CAM_PIN_D3      10
#define CAM_PIN_D2      8
#define CAM_PIN_D1      9
#define CAM_PIN_D0       11
#define CAM_PIN_VSYNC   6
#define CAM_PIN_HREF    7
#define CAM_PIN_PCLK    13

#elif CONFIG_CAMERA_MODULE_ESP_EYE
#define CAMERA_MODULE_NAME "ESP-EYE"

#define CAM_PIN_PWDN    -1 //power down is not used
#define CAM_PIN_RESET   -1 //software reset will be performed
#define CAM_PIN_XCLK    4
#define CAM_PIN_SIOD    18
#define CAM_PIN_SIOC    23

#define CAM_PIN_D7      36
#define CAM_PIN_D6      37
#define CAM_PIN_D5      38
#define CAM_PIN_D4      39
#define CAM_PIN_D3      35
#define CAM_PIN_D2      14
#define CAM_PIN_D1      13
#define CAM_PIN_D0      34
#define CAM_PIN_VSYNC   5
#define CAM_PIN_HREF    27
#define CAM_PIN_PCLK    25

#else // CONFIG_CAMERA_MODULE_AI_THINKER

#define CAMERA_MODULE_NAME "AI-THINKER"

#define CAM_PIN_PWDN    32 //power down is not used
#define CAM_PIN_RESET   -1 //software reset will be performed
#define CAM_PIN_XCLK    0
#define CAM_PIN_SIOD    26
#define CAM_PIN_SIOC    27

#define CAM_PIN_D7      35
#define CAM_PIN_D6      34
#define CAM_PIN_D5      39
#define CAM_PIN_D4      36
#define CAM_PIN_D3      21
#define CAM_PIN_D2      19
#define CAM_PIN_D1      18
#define CAM_PIN_D0       5
#define CAM_PIN_VSYNC   25
#define CAM_PIN_HREF    23
#define CAM_PIN_PCLK    22

#endif //

#ifdef CONFIG_IDF_TARGET_ARCH_XTENSA
static camera_config_t camera_config = {
    .pin_pwdn  = CAM_PIN_PWDN,
    .pin_reset = CAM_PIN_RESET,
    .pin_xclk = CAM_PIN_XCLK,
    .pin_sscb_sda = CAM_PIN_SIOD,
    .pin_sscb_scl = CAM_PIN_SIOC,

    .pin_d7 = CAM_PIN_D7,
    .pin_d6 = CAM_PIN_D6,
    .pin_d5 = CAM_PIN_D5,
    .pin_d4 = CAM_PIN_D4,
    .pin_d3 = CAM_PIN_D3,
    .pin_d2 = CAM_PIN_D2,
    .pin_d1 = CAM_PIN_D1,
    .pin_d0 = CAM_PIN_D0,
    .pin_vsync = CAM_PIN_VSYNC,
    .pin_href = CAM_PIN_HREF,
    .pin_pclk = CAM_PIN_PCLK,

    // Keep the camera clock at 20 MHz for the supported DVP sensor modules.
    .xclk_freq_hz = 24000000,
    .ledc_timer = LEDC_TIMER_0,
    .ledc_channel = LEDC_CHANNEL_0,

    .pixel_format = PIXFORMAT_RGB565,
    .frame_size = FRAMESIZE_CIF,
    .jpeg_quality = 12, //0-63 lower number means higher quality
    .fb_count = 2,

    .fb_location = CAMERA_FB_IN_PSRAM,
    .grab_mode = CAMERA_GRAB_LATEST,

};
#endif // CONFIG_IDF_TARGET_ARCH_XTENSA

#ifdef CONFIG_IDF_TARGET_ARCH_XTENSA
typedef struct {
    camera_fb_t *fb;
    int64_t captured_us;
} camera_frame_t;

static QueueHandle_t frame_queue;

// Manual exposure auto-nudge for GC0308. Starts at the dark-room tune
// point (290). Prefer the brightest quadrant when deciding to dim so a
// bright half of the ground does not get averaged away by a dark half.
// Never raise exposure if that bright side is already near the high limit.
static constexpr int EXPOSURE_DEFAULT = 290;
static constexpr int EXPOSURE_MIN = 50;
static constexpr int EXPOSURE_MAX = 400;
static constexpr int EXPOSURE_STEP = 20;
static constexpr int AE_CHECK_EVERY_N_FRAMES = 4;
// Quadrant means (0..255 max-channel). Protect highlights first.
static constexpr uint8_t AE_BRIGHT_V_HIGH = 110;
static constexpr uint8_t AE_DARK_V_LOW = 55;
// Only raise for a dark side if the bright side still has headroom.
static constexpr uint8_t AE_BRIGHT_HEADROOM = 95;
// Secondary: laser-white flood (~1.5%+ of sample).
static constexpr uint16_t AE_HOT_PERMILLE_HIGH = 15;
// Gain 24 made wood speculars look like the laser. 10 keeps the real spot
// while dropping most table glints below laser_v_min.
static constexpr int AE_GAIN = 10;

static int g_exposure = EXPOSURE_DEFAULT;
static bool g_auto_exposure = false;
static uint8_t g_ae_bright_v = 0;
static uint8_t g_ae_dark_v = 0;
static uint16_t g_ae_hot_permille = 0;

extern "C" int greenlaser_current_exposure(void)
{
    return g_exposure;
}

extern "C" void greenlaser_ae_telemetry(uint8_t *bright_v, uint8_t *dark_v,
                                        uint16_t *hot_permille)
{
    if (bright_v) *bright_v = g_ae_bright_v;
    if (dark_v) *dark_v = g_ae_dark_v;
    if (hot_permille) *hot_permille = g_ae_hot_permille;
}

static void apply_gc0308_exposure(sensor_t *s, int exposure)
{
    if (!s) return;
    if (exposure < EXPOSURE_MIN) exposure = EXPOSURE_MIN;
    if (exposure > EXPOSURE_MAX) exposure = EXPOSURE_MAX;
    g_exposure = exposure;
    s->set_aec_value(s, exposure);
    s->set_reg(s, 0xfe, 0xff, 0x00);
    s->set_reg(s, 0x03, 0xff, (exposure >> 8) & 0x0f);
    s->set_reg(s, 0x04, 0xff, exposure & 0xff);
}

static void auto_exposure_nudge(void)
{
    if (!g_auto_exposure) return;
    sensor_t *s = esp_camera_sensor_get();
    if (!s || s->id.PID != GC0308_PID) return;

    camera_scene_stats_t stats = {};
    custom_detection_scene_stats(&stats);
    g_ae_bright_v = stats.bright_v;
    g_ae_dark_v = stats.dark_v;
    g_ae_hot_permille = stats.hot_permille;

    int next = g_exposure;
    const bool too_bright =
        stats.bright_v >= AE_BRIGHT_V_HIGH ||
        stats.hot_permille >= AE_HOT_PERMILLE_HIGH;
    // Raise only when the dark side needs it and the bright side can take it.
    const bool too_dark =
        stats.dark_v <= AE_DARK_V_LOW &&
        stats.bright_v < AE_BRIGHT_HEADROOM &&
        !too_bright;
    if (too_bright) {
        next = g_exposure - EXPOSURE_STEP;
    } else if (too_dark) {
        next = g_exposure + EXPOSURE_STEP;
    }

    if (next < EXPOSURE_MIN) next = EXPOSURE_MIN;
    if (next > EXPOSURE_MAX) next = EXPOSURE_MAX;

    if (next != g_exposure) {
        apply_gc0308_exposure(s, next);
        ESP_LOGI("CAM", "Auto exposure -> %d (bright=%u dark=%u mean=%u hot=%u/1000)",
                 g_exposure, stats.bright_v, stats.dark_v, stats.mean_v,
                 stats.hot_permille);
    } else {
        ESP_LOGI("CAM", "Auto exposure hold %d (bright=%u dark=%u mean=%u hot=%u/1000)%s",
                 g_exposure, stats.bright_v, stats.dark_v, stats.mean_v,
                 stats.hot_permille,
                 too_bright ? " at MIN/still bright" :
                 (too_dark ? " at MAX/still dark" : ""));
    }
}

static void camera_capture_task(void *arg)
{
    (void)arg;
    int64_t first_us = 0;
    uint32_t frames = 0;
    while (true) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) {
            ESP_LOGE("CAM", "Camera capture failed");
            continue;
        }
        camera_frame_t item = {fb, esp_timer_get_time()};
        if (frames == 0) first_us = item.captured_us;
        ++frames;

        if (xQueueSend(frame_queue, &item, 0) != pdTRUE) {
            camera_frame_t stale;
            if (xQueueReceive(frame_queue, &stale, 0) == pdTRUE) {
                esp_camera_fb_return(stale.fb);
            }
            if (xQueueSend(frame_queue, &item, 0) != pdTRUE) {
                esp_camera_fb_return(fb);
            }
        }

        if (frames >= 30) {
            const int64_t elapsed_us = item.captured_us - first_us;
            const float fps = elapsed_us > 0 ?
                (float)(frames - 1) * 1000000.0f / (float)elapsed_us : 0.0f;
            ESP_LOGI("GreenDetect", "Camera input rate %.2f FPS", fps);
            frames = 0;
        }
    }
}

static void detection_task(void *arg)
{
    (void)arg;
    camera_frame_t item;
    uint32_t frames = 0;
    int64_t first_us = 0;
    int64_t detect_total_us = 0;
    uint32_t short_frame_warnings = 0;
    uint32_t ae_frames = 0;
    while (true) {
        if (xQueueReceive(frame_queue, &item, portMAX_DELAY) != pdTRUE) continue;
        const size_t expected_bytes = (size_t)item.fb->width * item.fb->height * sizeof(uint16_t);
        if (item.fb->format != PIXFORMAT_RGB565 || item.fb->len < expected_bytes) {
            if ((short_frame_warnings++ % 30u) == 0u) {
                ESP_LOGW("CAM", "Dropping incomplete/wrong-format frame: %zux%zu len=%u expected=%u format=%d",
                         item.fb->width, item.fb->height, (unsigned)item.fb->len,
                         (unsigned)expected_bytes, item.fb->format);
            }
            esp_camera_fb_return(item.fb);
            continue;
        }
        const int64_t detect_start_us = esp_timer_get_time();
        camera_detection_summary_t summary = {};
        custom_detection_process((const uint16_t *)item.fb->buf,
                                 item.fb->width, item.fb->height, &summary);
        int stream_width = 0, stream_height = 0;
        const uint16_t *stream_frame = custom_detection_get_sampled_frame(
            &stream_width, &stream_height);
        web_server_publish_frame(stream_frame, stream_width, stream_height, &summary);
        detect_total_us += esp_timer_get_time() - detect_start_us;
        if (frames == 0) first_us = item.captured_us;
        ++frames;
        esp_camera_fb_return(item.fb);

        if (++ae_frames >= (uint32_t)AE_CHECK_EVERY_N_FRAMES) {
            ae_frames = 0;
            auto_exposure_nudge();
        }

        if (frames >= 30) {
            const int64_t elapsed_us = item.captured_us - first_us;
            const float fps = elapsed_us > 0 ?
                (float)(frames - 1) * 1000000.0f / (float)elapsed_us : 0.0f;
            ESP_LOGI("GreenDetect", "Processed rate %.2f FPS; detector %.1f ms/frame",
                     fps, (float)detect_total_us / (float)frames / 1000.0f);
            frames = 0;
            detect_total_us = 0;
        }
    }
}
#endif

extern "C" void app_main(void)
{
    printf("Starting RGB565 green and laser detector on %s\n", CAMERA_MODULE_NAME);
#ifdef CONFIG_IDF_TARGET_ARCH_XTENSA

    esp_err_t err = esp_camera_init(&camera_config);
    if (err != ESP_OK) {
        ESP_LOGE("CAM", "Camera Init Failed");
        return;
    }
    camera_fb_t *initial_fb = esp_camera_fb_get();
    if (!initial_fb) {
        ESP_LOGE("CAM", "Could not acquire initial frame");
        esp_camera_deinit();
        return;
    }
    const int detector_width = initial_fb->width;
    const int detector_height = initial_fb->height;
    ESP_LOGI("CAM", "Initializing detector for actual frame %dx%d (%u bytes)",
             detector_width, detector_height, (unsigned)initial_fb->len);
    esp_camera_fb_return(initial_fb);
    if (!custom_detection_init(detector_width, detector_height)) {
        ESP_LOGE("CAM", "Could not allocate detector workspace");
        esp_camera_deinit();
        return;
    }
    if (!web_server_start()) {
        ESP_LOGE("WebCam", "Live-view AP failed to start; detector will continue without Wi-Fi");
    }
    if (!fc_command_centre_start()) {
        ESP_LOGW("FcCmd", "Flight-controller MSP link failed to start; camera UI still available");
    }
    sensor_t *s = esp_camera_sensor_get();
    ESP_LOGI("CAM", "Camera sensor %2.2x %2.2x %4.4x %2.2x", s->id.MIDH, s->id.MIDL, s->id.PID, s->id.VER);
    if (s->id.PID == GC0308_PID) {
        // Exposure is sensor lines. 480 and 300 washed a bright green object
        // out. 240 was the last usable step. 290 is that value plus 50.
        // Gain stays 24. Built-in AEC/AGC stay off; a small software loop
        // nudges exposure from scene brightness instead of letting the
        // sensor hunt freely.
        s->set_exposure_ctrl(s, 0);
        s->set_gain_ctrl(s, 0);
        s->set_agc_gain(s, AE_GAIN);
        // Let AWB correct the warm indoor lighting; fixed daylight gains
        // caused a strong yellow cast and shifted green objects toward olive.
        s->set_wb_mode(s, 0); // automatic white balance
        s->set_saturation(s, 0);
        s->set_contrast(s, 0);
        apply_gc0308_exposure(s, EXPOSURE_DEFAULT);
        g_auto_exposure = true;
        ESP_LOGI("CAM", "GC0308 manual exp=%u gain=%u AEC/AGC=%u/%u auto-nudge %d..%d step %d; regs 22=%02x d0=%02x d2=%02x 03=%02x 04=%02x 50=%02x",
                 s->status.aec_value, s->status.agc_gain, s->status.aec, s->status.agc,
                 EXPOSURE_MIN, EXPOSURE_MAX, EXPOSURE_STEP,
                 s->get_reg(s, 0x22, 0xff), s->get_reg(s, 0xd0, 0xff),
                 s->get_reg(s, 0xd2, 0xff), s->get_reg(s, 0x03, 0xff),
                 s->get_reg(s, 0x04, 0xff), s->get_reg(s, 0x50, 0xff));
    } else {
        s->set_exposure_ctrl(s, 1);
    }

    //initial sensors are flipped vertically and colors are a bit saturated
    if (s->id.PID == OV3660_PID)
    {
        s->set_brightness(s, 1);  //up the brightness just a bit
        s->set_saturation(s, -2); //lower the saturation
    }

    frame_queue = xQueueCreate(1, sizeof(camera_frame_t));
    if (!frame_queue) {
        ESP_LOGE("CAM", "Could not allocate camera frame queue");
        esp_camera_deinit();
        return;
    }
    if (xTaskCreatePinnedToCore(camera_capture_task, "camera_capture", 4096,
                                NULL, 6, NULL, 0) != pdPASS ||
        xTaskCreatePinnedToCore(detection_task, "detection", 6144,
                                NULL, 5, NULL, 1) != pdPASS) {
        ESP_LOGE("CAM", "Could not start capture and detection tasks");
        esp_camera_deinit();
        return;
    }
#else
    ESP_LOGW("OpenCV", "Camera module not defined!");
#endif
}
