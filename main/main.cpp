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
#include <limits.h>

#include <esp_log.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_system.h"
#include "esp_timer.h"

#include "esp_camera.h"
#include "detection_api.h"
#include "fc_command_centre.h"
#include "tone_lut.h"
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

// ---------------------------------------------------------------------------
// Experimental GC0308 anti-flicker A/B (diagnostic builds only).
// Change GC0308_FLICKER_TEST_ARM and rebuild — do not switch at runtime.
//   FLICKER_ARM_OFF  — production path (software AE nudge enabled)
//   FLICKER_ARM_A    — 50 Hz step 0x0078, fixed exposure 240, AE off
//   FLICKER_ARM_B    — 60 Hz step 0x0064, fixed exposure 300, AE off
//   FLICKER_ARM_C50  — control: exposure 290, 50 Hz step, AE off
//   FLICKER_ARM_C60  — control: exposure 290, 60 Hz step, AE off
// Does not modify vendor gc0308_settings.h; overrides are applied after init.
// ---------------------------------------------------------------------------
#define FLICKER_ARM_OFF  0
#define FLICKER_ARM_A    1
#define FLICKER_ARM_B    2
#define FLICKER_ARM_C50  3
#define FLICKER_ARM_C60  4
#ifndef GC0308_FLICKER_TEST_ARM
#define GC0308_FLICKER_TEST_ARM FLICKER_ARM_OFF
#endif

// Manual exposure auto-nudge for GC0308. Starts at the dark-room tune
// point (290). Prefer the brightest quadrant when deciding to dim so a
// bright half of the ground does not get averaged away by a dark half.
// Never raise exposure if that bright side is already near the high limit.
//
// Oscillation cause (observed on serial): every-frame ±20 steps with a narrow
// gap between "too bright" (bright>=110) and "too dark" (dark<=55 &&
// bright<95) formed a limit cycle — raise → overshoot bright → cut →
// overshoot dark → raise. Sensor also needs settle time after register writes.
static constexpr int EXPOSURE_DEFAULT = 290;
static constexpr int EXPOSURE_MIN = 50;
static constexpr int EXPOSURE_MAX = 430;
// Adaptive step: small near the hysteresis band, larger when far off target so
// sudden lighting changes catch up without a large fixed step when already close.
static constexpr int EXPOSURE_STEP_NEAR = 10;
static constexpr int EXPOSURE_STEP_FAR = 25;
static constexpr int EXPOSURE_STEP = EXPOSURE_STEP_NEAR; // legacy alias / logs

#if GC0308_FLICKER_TEST_ARM == FLICKER_ARM_A
static constexpr int FLICKER_TEST_HZ = 50;
static constexpr int FLICKER_TEST_STEP = 0x0078;  // 120 lines
static constexpr int FLICKER_TEST_EXPOSURE = 240; // 2 * 120
static constexpr const char *FLICKER_TEST_NAME = "ARM_A_50Hz_exp240";
#elif GC0308_FLICKER_TEST_ARM == FLICKER_ARM_B
static constexpr int FLICKER_TEST_HZ = 60;
static constexpr int FLICKER_TEST_STEP = 0x0064;  // 100 lines
static constexpr int FLICKER_TEST_EXPOSURE = 300; // 3 * 100
static constexpr const char *FLICKER_TEST_NAME = "ARM_B_60Hz_exp300";
#elif GC0308_FLICKER_TEST_ARM == FLICKER_ARM_C50
static constexpr int FLICKER_TEST_HZ = 50;
static constexpr int FLICKER_TEST_STEP = 0x0078;
static constexpr int FLICKER_TEST_EXPOSURE = 290; // production default (not quantized)
static constexpr const char *FLICKER_TEST_NAME = "ARM_C50_ctrl_exp290";
#elif GC0308_FLICKER_TEST_ARM == FLICKER_ARM_C60
static constexpr int FLICKER_TEST_HZ = 60;
static constexpr int FLICKER_TEST_STEP = 0x0064;
static constexpr int FLICKER_TEST_EXPOSURE = 290;
static constexpr const char *FLICKER_TEST_NAME = "ARM_C60_ctrl_exp290";
#endif
// Hysteresis bands (0..255 quadrant means). Hold in the middle; only act
// outside these enter thresholds so bright/dark cannot chase each other.
static constexpr uint8_t AE_BRIGHT_V_HIGH = 125;   // enter dimming
static constexpr uint8_t AE_DARK_V_LOW = 40;       // enter brightening (quadrant)
static constexpr uint8_t AE_DARK_P20_LOW = 35;     // enter brightening (percentile)
static constexpr uint8_t AE_BRIGHT_HEADROOM = 85;  // allow raise only if bright side is cool
// Far-from-target thresholds → EXPOSURE_STEP_FAR (still outside enter bands).
// Slightly closer to enter thresholds so large lighting swings use the big
// step sooner without shrinking the mid-band hold region.
static constexpr uint8_t AE_BRIGHT_V_FAR = 145;
static constexpr uint8_t AE_DARK_V_FAR = 28;
static constexpr uint8_t AE_DARK_P20_FAR = 25;
// Secondary: laser-white flood (~1.5%+ of sample).
static constexpr uint16_t AE_HOT_PERMILLE_HIGH = 15;
// Soft saturation limits (V>=250 whites /1000). Configurable; hard exp max stays 430.
#ifndef AE_SAT_PERMILLE_DIM
#define AE_SAT_PERMILLE_DIM 10
#endif
#ifndef AE_SAT_PERMILLE_BLOCK_RAISE
#define AE_SAT_PERMILLE_BLOCK_RAISE 4
#endif
// Laser bloom area (sample px) soft limits.
#ifndef AE_BLOOM_AREA_DIM
#define AE_BLOOM_AREA_DIM 48
#endif
#ifndef AE_BLOOM_AREA_BLOCK_RAISE
#define AE_BLOOM_AREA_BLOCK_RAISE 24
#endif
// Optional soft exposure ceiling when sat/bloom elevated (still <= EXPOSURE_MAX).
#ifndef AE_SOFT_EXP_CEILING_WHEN_HOT
#define AE_SOFT_EXP_CEILING_WHEN_HOT 360
#endif
// Skip nudges for N frames after an exposure write so GC0308 can settle.
// Was 4, then 2; 1 frame (~100 ms at ~9–10 FPS) is enough for the next sample
// to reflect the register write without doubling AE I2C traffic.
static constexpr uint8_t AE_SETTLE_FRAMES = 1;
// Gain 24 made wood speculars look like the laser. 10 keeps the real spot
// while dropping most table glints below laser_v_min.
static constexpr int AE_GAIN = 10;

static int g_exposure = EXPOSURE_DEFAULT;
static bool g_auto_exposure = false;
static uint8_t g_ae_bright_v = 0;
static uint8_t g_ae_dark_v = 0;
static uint8_t g_ae_dark_p20 = 0;
static uint16_t g_ae_hot_permille = 0;
static uint16_t g_ae_sat_permille = 0;
static uint16_t g_ae_laser_bloom = 0;
static uint8_t g_ae_settle_left = 0;
static uint8_t g_preview_tone_on = PREVIEW_TONE_ENABLE ? 1 : 0;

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

extern "C" void greenlaser_ae_telemetry_ex(uint8_t *bright_v, uint8_t *dark_v,
                                           uint8_t *dark_p20, uint16_t *hot_permille,
                                           uint16_t *sat_permille, uint16_t *bloom,
                                           uint8_t *preview_tone)
{
    if (bright_v) *bright_v = g_ae_bright_v;
    if (dark_v) *dark_v = g_ae_dark_v;
    if (dark_p20) *dark_p20 = g_ae_dark_p20;
    if (hot_permille) *hot_permille = g_ae_hot_permille;
    if (sat_permille) *sat_permille = g_ae_sat_permille;
    if (bloom) *bloom = g_ae_laser_bloom;
    if (preview_tone) *preview_tone = g_preview_tone_on;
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

#if GC0308_FLICKER_TEST_ARM != FLICKER_ARM_OFF
// Page-0 anti-flicker step only. Does not touch Hb/Vb, XCLK, or exp levels.
static void apply_gc0308_flicker_test(sensor_t *s)
{
    if (!s) return;
    s->set_reg(s, 0xfe, 0xff, 0x00);
    s->set_reg(s, 0xe2, 0xff, (FLICKER_TEST_STEP >> 8) & 0x0f);
    s->set_reg(s, 0xe3, 0xff, FLICKER_TEST_STEP & 0xff);
    apply_gc0308_exposure(s, FLICKER_TEST_EXPOSURE);

    const int rb_01 = s->get_reg(s, 0x01, 0xff);
    const int rb_02 = s->get_reg(s, 0x02, 0xff);
    const int rb_0f = s->get_reg(s, 0x0f, 0xff);
    const int rb_12 = s->get_reg(s, 0x12, 0xff);
    const int rb_0b = s->get_reg(s, 0x0b, 0xff);
    const int rb_0c = s->get_reg(s, 0x0c, 0xff);
    const int rb_28 = s->get_reg(s, 0x28, 0xff);
    const int rb_e2 = s->get_reg(s, 0xe2, 0xff);
    const int rb_e3 = s->get_reg(s, 0xe3, 0xff);
    const int rb_03 = s->get_reg(s, 0x03, 0xff);
    const int rb_04 = s->get_reg(s, 0x04, 0xff);
    const int rb_50 = s->get_reg(s, 0x50, 0xff);

    const unsigned hb = (unsigned)(((rb_0f & 0x0f) << 8) | (rb_01 & 0xff));
    const unsigned vb = (unsigned)((((rb_0f >> 4) & 0x0f) << 8) | (rb_02 & 0xff));
    const unsigned sh = (unsigned)(rb_12 & 0xff);
    const unsigned win_w = (unsigned)(((rb_0b & 0xff) << 8) | (rb_0c & 0xff));
    const unsigned row_clks = hb + sh + win_w + 4u;
    const unsigned clk_div = (unsigned)(((rb_28 >> 4) & 0x07) + 1);  // datasheet: [6:4]+1

    // Timing: distinguish verified register math from unmeasured PCLK Hz.
    ESP_LOGI("CAM",
             "FLICKER_TEST %s: hz=%d step=0x%04x (%d) fixed_exp=%d gain=%d AE=OFF",
             FLICKER_TEST_NAME, FLICKER_TEST_HZ, FLICKER_TEST_STEP, FLICKER_TEST_STEP,
             FLICKER_TEST_EXPOSURE, AE_GAIN);
    ESP_LOGI("CAM",
             "FLICKER_TEST regs readback: 01=%02x 02=%02x 0f=%02x 12=%02x 0b=%02x 0c=%02x "
             "28=%02x e2=%02x e3=%02x 03=%02x 04=%02x 50=%02x",
             rb_01 & 0xff, rb_02 & 0xff, rb_0f & 0xff, rb_12 & 0xff,
             rb_0b & 0xff, rb_0c & 0xff, rb_28 & 0xff, rb_e2 & 0xff, rb_e3 & 0xff,
             rb_03 & 0xff, rb_04 & 0xff, rb_50 & 0xff);
    ESP_LOGI("CAM",
             "FLICKER_TEST timing VERIFIED from regs: Hb=%u Vb=%u Sh=%u win_w=%u "
             "row_clks=%u clk_div_field=%u (0x28[6:4]+1) XCLK_cfg=24000000",
             hb, vb, sh, win_w, row_clks, clk_div);
    // step ≈ T_sec * PCLK_Hz / row_clks  (GalaxyCore anti-flicker note).
    const unsigned pclk_assumed = 24000000u / (clk_div ? clk_div : 1u);
    const unsigned step50_12m =
        row_clks ? (unsigned)((12000000u + 50u * row_clks) / (100u * row_clks)) : 0u;
    const unsigned step60_12m =
        row_clks ? (unsigned)((12000000u + 60u * row_clks) / (120u * row_clks)) : 0u;
    const unsigned step50_24m =
        row_clks ? (unsigned)((24000000u + 50u * row_clks) / (100u * row_clks)) : 0u;
    const unsigned step60_24m =
        row_clks ? (unsigned)((24000000u + 60u * row_clks) / (120u * row_clks)) : 0u;
    ESP_LOGI("CAM",
             "FLICKER_TEST timing ASSUMED (not measured on PCLK pin): "
             "if PCLK=XCLK/clk_div => PCLK=%u Hz; "
             "theory step@12MHz: 50Hz=%u 60Hz=%u; theory@24MHz: 50Hz=%u 60Hz=%u; "
             "programmed_step=%d",
             pclk_assumed, step50_12m, step60_12m, step50_24m, step60_24m,
             FLICKER_TEST_STEP);
}
#endif

static void auto_exposure_nudge(void)
{
    if (!g_auto_exposure) return;
    sensor_t *s = esp_camera_sensor_get();
    if (!s || s->id.PID != GC0308_PID) return;

    camera_scene_stats_t stats = {};
    custom_detection_scene_stats(&stats);
    g_ae_bright_v = stats.bright_v;
    g_ae_dark_v = stats.dark_v;
    g_ae_dark_p20 = stats.dark_p20;
    g_ae_hot_permille = stats.hot_permille;
    g_ae_sat_permille = stats.sat_permille;
    g_ae_laser_bloom = stats.laser_bloom_area;
    g_preview_tone_on = PREVIEW_TONE_ENABLE ? 1 : 0;

    // Telemetry always updates; wait out sensor settle before another step.
    if (g_ae_settle_left > 0) {
        --g_ae_settle_left;
        return;
    }

    // Bloom area is the selected laser component (typically <= max_laser_area
    // ~58). A normal tracked spot therefore looks "hot" by absolute area even
    // when the scene is fine — do NOT dim, soft-ceiling, or raise-block on
    // bloom alone. Scene-wide heat uses sat_permille / hot_permille / bright_v.
    // (AE_BLOOM_AREA_* remain for telemetry / future wash heuristics.)
    const bool sat_hot = stats.sat_permille >= (uint16_t)AE_SAT_PERMILLE_DIM;
    const bool sat_block =
        stats.sat_permille >= (uint16_t)AE_SAT_PERMILLE_BLOCK_RAISE;
    const bool laser_white_flood =
        stats.hot_permille >= AE_HOT_PERMILLE_HIGH;
    const bool quadrant_bright =
        stats.bright_v >= AE_BRIGHT_V_HIGH;
    // Soft ceiling / dim: genuine scene highlights only (no bloom_hot).
    const bool highlights_hot = sat_hot || laser_white_flood || quadrant_bright;

    int next = g_exposure;
    const bool too_bright = highlights_hot;
    // Raise only when dark needs it, bright side has headroom, and scene
    // saturation is not already elevated. Ordinary laser bloom must not
    // freeze recovery.
    const bool dark_needs =
        stats.dark_v <= AE_DARK_V_LOW || stats.dark_p20 <= AE_DARK_P20_LOW;
    const bool too_dark =
        dark_needs &&
        stats.bright_v < AE_BRIGHT_HEADROOM &&
        !too_bright &&
        !sat_block;
    // Note: hue and saturation are NOT adjusted here (or anywhere at runtime).
    // GC0308 sat/contrast/AWB are set once at init; only exposure is nudged.
    int step = EXPOSURE_STEP_NEAR;
    if (too_bright) {
        const bool far =
            stats.bright_v >= AE_BRIGHT_V_FAR ||
            stats.sat_permille >= (uint16_t)(AE_SAT_PERMILLE_DIM * 2) ||
            stats.hot_permille >= (uint16_t)(AE_HOT_PERMILLE_HIGH * 2);
        if (far) step = EXPOSURE_STEP_FAR;
        next = g_exposure - step;
    } else if (too_dark) {
        const bool far =
            stats.dark_v <= AE_DARK_V_FAR || stats.dark_p20 <= AE_DARK_P20_FAR;
        if (far) step = EXPOSURE_STEP_FAR;
        next = g_exposure + step;
    }

    if (next < EXPOSURE_MIN) next = EXPOSURE_MIN;
    if (next > EXPOSURE_MAX) next = EXPOSURE_MAX;
    // Hard ceiling remains EXPOSURE_MAX (430). While highlights are hot,
    // apply a configurable soft ceiling and step down toward it (no jumps).
    if (highlights_hot && AE_SOFT_EXP_CEILING_WHEN_HOT < EXPOSURE_MAX) {
        const int soft = AE_SOFT_EXP_CEILING_WHEN_HOT;
        if (next > soft && next > g_exposure) next = g_exposure; // block raise
        if (g_exposure > soft) {
            const int down_step =
                (stats.bright_v >= AE_BRIGHT_V_FAR ||
                 stats.sat_permille >= (uint16_t)(AE_SAT_PERMILLE_DIM * 2))
                    ? EXPOSURE_STEP_FAR
                    : EXPOSURE_STEP_NEAR;
            int down = g_exposure - down_step;
            if (down < soft) down = soft;
            if (down < EXPOSURE_MIN) down = EXPOSURE_MIN;
            if (next >= g_exposure) next = down;
        }
    }

    static uint32_t hold_logs = 0;
    static uint32_t change_logs = 0;
    if (next != g_exposure) {
        // Register writes are the costly part of AE (serial baselines showed
        // ae_nudge spikes of ~9–30 ms). Avoid extra UART work on every step.
        apply_gc0308_exposure(s, next);
        g_ae_settle_left = AE_SETTLE_FRAMES;
        hold_logs = 0;
        if ((++change_logs % 8u) == 1u) {
            ESP_LOGI("CAM",
                     "Auto exposure -> %d (bright=%u dark=%u p20=%u mean=%u "
                     "hot=%u/1000 sat=%u/1000 bloom=%u tone=%u)",
                     g_exposure, stats.bright_v, stats.dark_v, stats.dark_p20,
                     stats.mean_v, stats.hot_permille, stats.sat_permille,
                     stats.laser_bloom_area, (unsigned)g_preview_tone_on);
        }
    } else if ((++hold_logs % 120u) == 1u) {
        // Low-frequency summary only — avoid UART spam on every hold.
        ESP_LOGI("CAM",
                 "Auto exposure hold %d (bright=%u dark=%u p20=%u mean=%u "
                 "hot=%u/1000 sat=%u/1000 bloom=%u tone=%u)%s",
                 g_exposure, stats.bright_v, stats.dark_v, stats.dark_p20,
                 stats.mean_v, stats.hot_permille, stats.sat_permille,
                 stats.laser_bloom_area, (unsigned)g_preview_tone_on,
                 too_bright ? " protect/dim" :
                 (too_dark ? " at MAX/still dark" :
                  (dark_needs && sat_block
                       ? " raise-blocked (sat)" : "")));
    }
}

static volatile uint32_t g_cam_frames_got = 0;
static volatile uint32_t g_cam_queue_drops = 0;
static volatile uint32_t g_det_frames_processed = 0;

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
        __atomic_fetch_add(&g_cam_frames_got, 1u, __ATOMIC_RELAXED);

        if (xQueueSend(frame_queue, &item, 0) != pdTRUE) {
            camera_frame_t stale;
            if (xQueueReceive(frame_queue, &stale, 0) == pdTRUE) {
                esp_camera_fb_return(stale.fb);
                __atomic_fetch_add(&g_cam_queue_drops, 1u, __ATOMIC_RELAXED);
            }
            if (xQueueSend(frame_queue, &item, 0) != pdTRUE) {
                esp_camera_fb_return(fb);
                __atomic_fetch_add(&g_cam_queue_drops, 1u, __ATOMIC_RELAXED);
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

struct StageAcc {
    int64_t sum = 0;
    int64_t min_v = INT64_MAX;
    int64_t max_v = 0;
    void add(int64_t v)
    {
        sum += v;
        if (v < min_v) min_v = v;
        if (v > max_v) max_v = v;
    }
    void reset()
    {
        sum = 0;
        min_v = INT64_MAX;
        max_v = 0;
    }
    float avg_ms(uint32_t n) const
    {
        return n ? (float)sum / (float)n / 1000.0f : 0.0f;
    }
    float min_ms() const { return min_v == INT64_MAX ? 0.0f : (float)min_v / 1000.0f; }
    float max_ms() const { return (float)max_v / 1000.0f; }
};

static void detection_task(void *arg)
{
    (void)arg;
    camera_frame_t item;
    uint32_t frames = 0;
    int64_t first_us = 0;
    int64_t detect_total_us = 0;
    uint32_t short_frame_warnings = 0;
    StageAcc acc_sample, acc_ae_fin, acc_detect, acc_green, acc_laser;
    StageAcc acc_green_a, acc_green_seed, acc_green_growth, acc_green_merge;
    StageAcc acc_masks, acc_mask_bits, acc_fill, acc_publish, acc_ae_nudge;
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
        custom_detection_stage_times_t stages = {};
        custom_detection_last_stage_times(&stages);
        acc_sample.add(stages.sample_us);
        acc_ae_fin.add(stages.ae_finish_us);
        acc_detect.add(stages.detect_fast_us);
        acc_green.add(stages.detect_green_us);
        acc_green_a.add(stages.detect_green_phase_a_us);
        acc_green_seed.add(stages.detect_green_seed_us);
        acc_green_growth.add(stages.detect_green_growth_us);
        acc_green_merge.add(stages.detect_green_merge_us);
        acc_laser.add(stages.detect_laser_us);
        acc_masks.add(stages.masks_us);
        acc_mask_bits.add(stages.mask_bits_us);
        acc_fill.add(stages.fill_enclosed_us);

        camera_banding_stats_t band = {};
        custom_detection_banding_stats(&band);
        static uint32_t band_win_n = 0;
        static uint32_t band_dark_sum = 0;
        static uint32_t band_dark_max = 0;
        static uint32_t band_run_max = 0;
        static uint32_t band_shift_sum = 0;
        static uint32_t band_shift_n = 0;
        static camera_banding_stats_t band_last = {};
        static int64_t band_log_us = 0;
        band_dark_sum += band.dark_row_count;
        if (band.dark_row_count > band_dark_max) band_dark_max = band.dark_row_count;
        if (band.max_dark_run > band_run_max) band_run_max = band.max_dark_run;
        if (band.centroid_shift >= 0) {
            band_shift_sum += (uint32_t)band.centroid_shift;
            ++band_shift_n;
        }
        ++band_win_n;
        band_last = band;
        const int64_t now_us = esp_timer_get_time();
        if (band_log_us == 0) band_log_us = now_us;
        if ((now_us - band_log_us) >= 3000000) {
            const float dark_avg =
                band_win_n ? (float)band_dark_sum / (float)band_win_n : 0.0f;
            const float shift_avg =
                band_shift_n ? (float)band_shift_sum / (float)band_shift_n : 0.0f;
            ESP_LOGI("GreenDetect",
                     "Banding (sample=camera FB): seq=%u dark_rows avg=%.1f max=%u "
                     "max_run=%u shift_abs_avg=%.1f last mean=%u darkest_row=%d "
                     "mean=%u first=%d centroid=%d shift=%d",
                     (unsigned)band_last.frame_seq, dark_avg,
                     (unsigned)band_dark_max, (unsigned)band_run_max, shift_avg,
                     (unsigned)band_last.frame_mean_v, (int)band_last.darkest_row,
                     (unsigned)band_last.darkest_row_mean_v, (int)band_last.first_dark_row,
                     (int)band_last.centroid_y, (int)band_last.centroid_shift);
            band_win_n = 0;
            band_dark_sum = 0;
            band_dark_max = 0;
            band_run_max = 0;
            band_shift_sum = 0;
            band_shift_n = 0;
            band_log_us = now_us;
        }

        camera_preview_bundle_t preview = {};
        const int64_t t_pub0 = esp_timer_get_time();
        if (custom_detection_get_preview(&preview)) {
            web_server_publish_frame(preview.rgb565, preview.width, preview.height,
                                     &summary, preview.green_mask, preview.laser_mask,
                                     preview.mask_bytes);
        }
        acc_publish.add(esp_timer_get_time() - t_pub0);
        detect_total_us += esp_timer_get_time() - detect_start_us;
        if (frames == 0) first_us = item.captured_us;
        ++frames;
        __atomic_fetch_add(&g_det_frames_processed, 1u, __ATOMIC_RELAXED);
        esp_camera_fb_return(item.fb);

        // AE stats already fused into the sample pass; nudge every frame.
        // Flicker A/B arms keep AE disabled (fixed exposure).
        const int64_t t_ae0 = esp_timer_get_time();
        auto_exposure_nudge();
        acc_ae_nudge.add(esp_timer_get_time() - t_ae0);

        if (frames >= 30) {
            const int64_t elapsed_us = item.captured_us - first_us;
            const float fps = elapsed_us > 0 ?
                (float)(frames - 1) * 1000000.0f / (float)elapsed_us : 0.0f;
            ESP_LOGI("GreenDetect", "Processed rate %.2f FPS; detector %.1f ms/frame",
                     fps, (float)detect_total_us / (float)frames / 1000.0f);
            ESP_LOGI("GreenDetect",
                     "Stages ms avg/min/max over %u: sample %.1f/%.1f/%.1f ae_fin %.2f/%.2f/%.2f "
                     "detect %.1f/%.1f/%.1f (green %.1f/%.1f/%.1f "
                     "[A %.1f/%.1f/%.1f seed %.1f/%.1f/%.1f growth %.1f/%.1f/%.1f merge %.2f/%.2f/%.2f] "
                     "laser %.1f/%.1f/%.1f) "
                     "masks %.1f/%.1f/%.1f (bits %.1f/%.1f/%.1f fill %.1f/%.1f/%.1f) "
                     "publish %.2f/%.2f/%.2f ae_nudge %.2f/%.2f/%.2f",
                     (unsigned)frames,
                     acc_sample.avg_ms(frames), acc_sample.min_ms(), acc_sample.max_ms(),
                     acc_ae_fin.avg_ms(frames), acc_ae_fin.min_ms(), acc_ae_fin.max_ms(),
                     acc_detect.avg_ms(frames), acc_detect.min_ms(), acc_detect.max_ms(),
                     acc_green.avg_ms(frames), acc_green.min_ms(), acc_green.max_ms(),
                     acc_green_a.avg_ms(frames), acc_green_a.min_ms(), acc_green_a.max_ms(),
                     acc_green_seed.avg_ms(frames), acc_green_seed.min_ms(), acc_green_seed.max_ms(),
                     acc_green_growth.avg_ms(frames), acc_green_growth.min_ms(), acc_green_growth.max_ms(),
                     acc_green_merge.avg_ms(frames), acc_green_merge.min_ms(), acc_green_merge.max_ms(),
                     acc_laser.avg_ms(frames), acc_laser.min_ms(), acc_laser.max_ms(),
                     acc_masks.avg_ms(frames), acc_masks.min_ms(), acc_masks.max_ms(),
                     acc_mask_bits.avg_ms(frames), acc_mask_bits.min_ms(), acc_mask_bits.max_ms(),
                     acc_fill.avg_ms(frames), acc_fill.min_ms(), acc_fill.max_ms(),
                     acc_publish.avg_ms(frames), acc_publish.min_ms(), acc_publish.max_ms(),
                     acc_ae_nudge.avg_ms(frames), acc_ae_nudge.min_ms(), acc_ae_nudge.max_ms());
            web_server_diag_counters_t wc = {};
            web_server_diag_take_counters(&wc);
            const uint32_t cam_got = __atomic_exchange_n(&g_cam_frames_got, 0u, __ATOMIC_RELAXED);
            const uint32_t cam_drop = __atomic_exchange_n(&g_cam_queue_drops, 0u, __ATOMIC_RELAXED);
            const uint32_t det_n = __atomic_exchange_n(&g_det_frames_processed, 0u, __ATOMIC_RELAXED);
            ESP_LOGI("GreenDetect",
                     "Counters (since last): cam_got=%u cam_q_drop=%u det_proc=%u "
                     "pub_ok=%u pub_busy=%u pub_noview=%u jpeg_ok=%u http_ok=%u",
                     (unsigned)cam_got, (unsigned)cam_drop, (unsigned)det_n,
                     (unsigned)wc.publish_ok, (unsigned)wc.publish_reject_busy,
                     (unsigned)wc.publish_reject_noview, (unsigned)wc.jpeg_ok,
                     (unsigned)wc.http_frame_ok);
            frames = 0;
            detect_total_us = 0;
            acc_sample.reset();
            acc_ae_fin.reset();
            acc_detect.reset();
            acc_green.reset();
            acc_green_a.reset();
            acc_green_seed.reset();
            acc_green_growth.reset();
            acc_green_merge.reset();
            acc_laser.reset();
            acc_masks.reset();
            acc_mask_bits.reset();
            acc_fill.reset();
            acc_publish.reset();
            acc_ae_nudge.reset();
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
        ESP_LOGW("FcCmd", "Flight-controller MAVLink link failed to start; camera UI still available");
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
#if GC0308_FLICKER_TEST_ARM != FLICKER_ARM_OFF
        // Diagnostic A/B: fixed exposure + anti-flicker step; no AE nudge.
        apply_gc0308_flicker_test(s);
        g_auto_exposure = false;
#else
        apply_gc0308_exposure(s, EXPOSURE_DEFAULT);
        g_auto_exposure = true;
        ESP_LOGI("CAM", "GC0308 manual exp=%u gain=%u AEC/AGC=%u/%u auto-nudge %d..%d step %d; regs 22=%02x d0=%02x d2=%02x 03=%02x 04=%02x 50=%02x",
                 s->status.aec_value, s->status.agc_gain, s->status.aec, s->status.agc,
                 EXPOSURE_MIN, EXPOSURE_MAX, EXPOSURE_STEP,
                 s->get_reg(s, 0x22, 0xff), s->get_reg(s, 0xd0, 0xff),
                 s->get_reg(s, 0xd2, 0xff), s->get_reg(s, 0x03, 0xff),
                 s->get_reg(s, 0x04, 0xff), s->get_reg(s, 0x50, 0xff));
#endif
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
