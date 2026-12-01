#include "auto_flight.h"

#include "detection_api.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "fc_command_centre.h"
#include "fc_mavlink.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include <cmath>
#include <math.h>
#include <stdio.h>
#include <string.h>

namespace {

constexpr char TAG[] = "AutoFlight";

// --- Image setpoints (sample 200x148) ---
constexpr float kImgW = 200.0f;
constexpr float kImgH = 148.0f;
constexpr float kDesX = kImgW * 0.5f;          // image centre X
constexpr float kDesY = kImgH * 0.5f;          // image centre Y
constexpr float kPixelDeadband = 4.0f;

// --- Laser height (400 mm setpoint) ---
constexpr float kHeightDesCm = 40.0f;          // 400 mm
constexpr float kHeightMinCm = 5.0f;
constexpr float kHeightMaxCm = 80.0f;
constexpr float kHeightRateMaxCmPerFrame = 8.0f;
constexpr uint32_t kDetFreshMs = 250;

// --- Visual attitude (STABILIZE lean sticks) ---
// Image: +x right, +y down (200×148 sample). Errors: ex=green_x−DesX, ey=green_y−DesY.
// RC override AETR → ArduPilot STABILIZE (FC inner-loop attitude controller).
// PWM map: cmd_deg / kRcStickAngleMaxDeg → ±500 µs about 1500.
constexpr bool kEnableVisualCorrections = true;
constexpr float kAxisSignRollFromEx = 1.0f;    // flip to -1.0f if roll axis inverted
constexpr float kAxisSignPitchFromEy = 1.0f;   // flip to -1.0f if pitch axis inverted
constexpr float kMaxAttCmdDeg = 3.0f;          // hard bound on visual R/P command
constexpr float kVisCmdRateDegPerS = 6.0f;     // rate-limit visual R/P cmd slew
constexpr float kRcStickAngleMaxDeg = 30.0f;   // stick scale; should match FC ANGLE_MAX

constexpr float kVisKp = 0.025f;
constexpr float kVisKi = 0.002f;
constexpr float kVisKd = 0.01f;
constexpr float kVisILimit = 1.5f;

constexpr float kHKp = 4.0f;
constexpr float kHKi = 0.6f;
constexpr float kHKd = 1.5f;
constexpr float kHILimit = 80.0f;
constexpr uint16_t kHeightThrMaxPct = 1000;    // full 0-100% protocol/FC channel range

// --- Sustained rapid-upward-acceleration landing safeguard (tracking only) ---
constexpr float kRapidUpAccelMps2 = 5.0f;      // ~0.5 g net upward acceleration
constexpr uint32_t kRapidUpAccelPersistMs = 150;
constexpr float kUpAccelFilterAlpha = 0.25f;   // attenuate vibration spikes

// --- Exposure & recovery timers ---
constexpr uint32_t kExposureWaitMs = 5000;     // 5 s exposure settle interval
constexpr uint32_t kGreenRecoverMs = 20000;    // 20 s green-loss recovery hold
constexpr uint32_t kGreenReliableFrames = 5;
constexpr uint32_t kGreenMissFrames = 5;
constexpr uint32_t kLaserReliableFrames = 5;

// --- Pilot USB controller thresholds ---
constexpr uint32_t kPilotInputFreshMs = 400;   // browser/helper poll timeout (8 missed 20 Hz ticks)
constexpr uint32_t kLandModeConfirmMs = 1500;  // wait for fresh FC heartbeat confirming LAND mode
constexpr uint32_t kLandModeRetryMs = 250;     // re-send LAND mode request while unconfirmed
constexpr uint32_t kLandedStateFreshMs = 1000; // require recent FC touchdown telemetry
constexpr uint32_t kStabilizeModeRetryMs = 500; // retry STABILIZE only after landed + disarmed
constexpr int kStickNeutralBandUs = 40;        // |R/P/Y - 1500| <= 40 µs = neutral
constexpr int kPilotTakeoverStickUs = 45;      // meaningful stick move → immediate PILOT
constexpr int kPilotTakeoverThrPct = 40;       // 4.0% throttle move → immediate PILOT

// --- Attitude / rate / mode safety limits ---
constexpr float kAttLimitDeg = 18.0f;
constexpr float kAttErrorLimitDeg = 12.0f;
constexpr float kOriginAttDriftDeg = 15.0f;    // sustained R/P vs tracking-start attitude ref
constexpr float kOriginYawDriftDeg = 40.0f;
constexpr uint32_t kOriginDriftPersistMs = 400;
constexpr float kRateLimitRadS = 1.8f;
constexpr uint32_t kInstabilityPersistMs = 300;
constexpr uint32_t kSatPersistMs = 500;
constexpr uint32_t kAttFreshMs = 500;
constexpr uint32_t kModeLostPersistMs = 300;
constexpr uint32_t kHeartbeatFreshMs = 2000;

// MAV_SYS_STATUS_SENSOR bits for attitude health (ignore GPS/flow/vision).
constexpr uint32_t kSysHealthWatchMask =
    (1u << 0) |   // 3D_GYRO
    (1u << 1) |   // 3D_ACCEL
    (1u << 10) |  // ANGULAR_RATE_CONTROL
    (1u << 11) |  // ATTITUDE_STABILIZATION
    (1u << 19);   // AHRS

// --- Controlled landing ---
constexpr uint16_t kLandThrStepPerTick = 4;
constexpr float kLandHeightNearCm = 6.0f;
constexpr uint32_t kTouchdownHoldMs = 800;
constexpr uint32_t kLandedStatePersistMs = 500;
constexpr uint32_t kLandMaxMs = 15000;

constexpr float kRadToDeg = 57.2957795f;

struct Pid {
    float kp, ki, kd;
    float i;
    float prev_e;
    float i_limit;
    bool have_prev;
};

struct State {
    auto_flight_state_t state;
    auto_control_owner_t owner;
    bool session_active;
    bool emergency_latched;
    bool link_loss_latched;
    bool streaming;
    bool fc_mode_stabilize;
    bool visual_axis_warning_logged;

    uint16_t roll_pwm;
    uint16_t pitch_pwm;
    uint16_t yaw_pwm;
    uint16_t thr_pct;

    // Pilot USB controller state (from PC browser via /api/auto/pilot)
    bool pilot_connected;
    bool pilot_sticks_neutral;
    uint16_t pilot_roll_pwm;
    uint16_t pilot_pitch_pwm;
    uint16_t pilot_yaw_pwm;
    uint16_t pilot_thr_pct;
    uint32_t pilot_last_rx_ms;
    uint16_t tracking_entry_thr_pct;

    float hover_thr_pct;
    float height_filt_cm;
    bool height_filt_valid;
    float last_height_cm;

    float err_x_f;
    float err_y_f;
    float roll_cmd_deg;
    float pitch_cmd_deg;

    // Attitude reference recorded at START OBJECT TRACKING (not world XY).
    bool origin_att_valid;
    float origin_roll_deg;
    float origin_pitch_deg;
    float origin_yaw_deg;
    uint32_t origin_drift_ms;
    uint32_t mode_lost_ms;

    // ATTITUDE freshness watch via advancing FC time_boot_ms.
    bool att_watch_init;
    uint32_t att_boot_ms;
    uint32_t att_change_wall_ms;

    // Sustained rapid-upward-acceleration safeguard (active in tracking only).
    float imu_up_accel_lp;
    bool imu_up_accel_lp_init;
    uint32_t rapid_up_accel_ms;

    // Armed pilot-controller link-loss LAND failsafe confirmation & fallback.
    bool land_failsafe_pending;
    bool land_failsafe_confirmed;
    bool land_failsafe_fallback;
    uint32_t land_failsafe_start_ms;
    uint32_t land_failsafe_last_tx_ms;
    uint32_t link_loss_ground_ms;
    uint32_t link_loss_stabilize_last_tx_ms;
    bool link_loss_stabilize_restored;

    uint32_t state_enter_ms;
    uint32_t exposure_start_ms;
    uint32_t instability_ms;
    uint32_t sat_ms;
    uint32_t touchdown_ms;
    uint32_t on_ground_ms;
    uint32_t green_ok_streak;
    uint32_t green_miss_streak;
    uint32_t laser_ok_streak;
    uint32_t last_seen_frame_seq;
    uint32_t last_seen_frame_ms;
    uint32_t disarm_sent_ms;
    bool disarm_sent;

    Pid pid_roll;
    Pid pid_pitch;
    Pid pid_height;

    uint8_t landed_state;
    bool landed_state_valid;

    char status[96];
};

SemaphoreHandle_t g_mtx = nullptr;
State g = {};

uint32_t now_ms()
{
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

bool lock_ms(int ms)
{
    if (!g_mtx) return false;
    return xSemaphoreTake(g_mtx, pdMS_TO_TICKS(ms)) == pdTRUE;
}

void unlock()
{
    if (g_mtx) xSemaphoreGive(g_mtx);
}

void pid_reset(Pid *p)
{
    p->i = 0;
    p->prev_e = 0;
    p->have_prev = false;
}

float pid_step(Pid *p, float e, float dt, bool enable_i)
{
    if (dt < 1e-4f) dt = 0.05f;
    if (enable_i) {
        p->i += e * dt;
        if (p->i > p->i_limit) p->i = p->i_limit;
        if (p->i < -p->i_limit) p->i = -p->i_limit;
    }
    float d = 0;
    if (p->have_prev) {
        d = (e - p->prev_e) / dt;
    }
    p->prev_e = e;
    p->have_prev = true;
    return p->kp * e + p->ki * p->i + p->kd * d;
}

float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

uint16_t clamp_u16(int v, int lo, int hi)
{
    if (v < lo) return (uint16_t)lo;
    if (v > hi) return (uint16_t)hi;
    return (uint16_t)v;
}

uint16_t angle_deg_to_pwm(float deg)
{
    const float frac = clampf(deg / kRcStickAngleMaxDeg, -1.0f, 1.0f);
    return clamp_u16((int)lroundf(1500.0f + frac * 500.0f), 1000, 2000);
}

void set_status(const char *msg)
{
    snprintf(g.status, sizeof(g.status), "%s", msg ? msg : "");
}

void log_transition(auto_flight_state_t from, auto_flight_state_t to, const char *why)
{
    ESP_LOGW(TAG, "STATE %s -> %s owner=%s (%s) thr=%u R/P=%u/%u h=%.1f",
             auto_flight_state_name(from), auto_flight_state_name(to),
             auto_flight_owner_name(g.owner),
             why ? why : "",
             (unsigned)g.thr_pct, (unsigned)g.roll_pwm, (unsigned)g.pitch_pwm,
             (double)(g.height_filt_valid ? g.height_filt_cm : -1.0f));
}

void neutral_attitude()
{
    g.roll_pwm = FC_RC_PWM_TRIM;
    g.pitch_pwm = FC_RC_PWM_TRIM;
    g.yaw_pwm = FC_RC_PWM_TRIM;
    g.roll_cmd_deg = 0;
    g.pitch_cmd_deg = 0;
}

void clear_control_outputs()
{
    g.streaming = false;
    g.thr_pct = 0;
    neutral_attitude();
    pid_reset(&g.pid_roll);
    pid_reset(&g.pid_pitch);
    pid_reset(&g.pid_height);
}

bool sticks_within_band(uint16_t r, uint16_t p, uint16_t y, int band_us)
{
    return (abs((int)r - FC_RC_PWM_TRIM) <= band_us) &&
           (abs((int)p - FC_RC_PWM_TRIM) <= band_us) &&
           (abs((int)y - FC_RC_PWM_TRIM) <= band_us);
}

bool fc_reports_stabilize()
{
    fc_mav_heartbeat_t hb = {};
    if (!fc_mavlink_get_heartbeat(&hb)) return false;
    const uint32_t hb_ms = fc_mavlink_last_heartbeat_ms();
    if (!hb_ms || (now_ms() - hb_ms) >= kHeartbeatFreshMs) return false;
    return (hb.autopilot == MAV_AUTOPILOT_ARDUPILOTMEGA) &&
           (hb.custom_mode == COPTER_MODE_STABILIZE);
}

bool fc_is_armed()
{
    fc_mav_heartbeat_t hb = {};
    if (!fc_mavlink_get_heartbeat(&hb)) return false;
    const uint32_t hb_ms = fc_mavlink_last_heartbeat_ms();
    if (!hb_ms || (now_ms() - hb_ms) >= kHeartbeatFreshMs) return false;
    return (hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
}

bool fc_reports_disarmed()
{
    fc_mav_heartbeat_t hb = {};
    if (!fc_mavlink_get_heartbeat(&hb)) return false;
    const uint32_t hb_ms = fc_mavlink_last_heartbeat_ms();
    if (!hb_ms || (now_ms() - hb_ms) >= kHeartbeatFreshMs) return false;
    return (hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) == 0;
}

bool fc_reports_land()
{
    fc_mav_heartbeat_t hb = {};
    if (!fc_mavlink_get_heartbeat(&hb)) return false;
    const uint32_t hb_ms = fc_mavlink_last_heartbeat_ms();
    if (!hb_ms || (now_ms() - hb_ms) >= kHeartbeatFreshMs) return false;
    return (hb.autopilot == MAV_AUTOPILOT_ARDUPILOTMEGA) &&
           (hb.custom_mode == COPTER_MODE_LAND);
}

bool is_tracking_state(auto_flight_state_t s)
{
    return s == AUTO_STATE_EXPOSURE_WAIT_5S ||
           s == AUTO_STATE_ACTIVE_VISUAL_TRACKING ||
           s == AUTO_STATE_TARGET_RECOVERY_20S;
}

void enter_state(auto_flight_state_t next, const char *why)
{
    const auto_flight_state_t prev = g.state;
    if (prev == next) return;
    g.state = next;
    g.state_enter_ms = now_ms();

    if (next == AUTO_STATE_PILOT_MANUAL) {
        g.owner = AUTO_OWNER_PILOT;
        pid_reset(&g.pid_roll);
        pid_reset(&g.pid_pitch);
        pid_reset(&g.pid_height);
        g.roll_cmd_deg = 0;
        g.pitch_cmd_deg = 0;
        g.err_x_f = 0;
        g.err_y_f = 0;
        g.origin_att_valid = false;
        g.origin_drift_ms = 0;
        g.mode_lost_ms = 0;
        g.instability_ms = 0;
        g.sat_ms = 0;
        g.rapid_up_accel_ms = 0;
        g.imu_up_accel_lp = 0.0f;
        g.imu_up_accel_lp_init = false;
    } else if (next == AUTO_STATE_EXPOSURE_WAIT_5S) {
        g.owner = AUTO_OWNER_TRACKING;
        g.exposure_start_ms = now_ms();
        g.mode_lost_ms = 0;
        g.instability_ms = 0;
        g.sat_ms = 0;
        g.rapid_up_accel_ms = 0;
        g.imu_up_accel_lp = 0.0f;
        g.imu_up_accel_lp_init = false;
        pid_reset(&g.pid_roll);
        pid_reset(&g.pid_pitch);
        pid_reset(&g.pid_height);
        neutral_attitude();
    } else if (next == AUTO_STATE_ACTIVE_VISUAL_TRACKING) {
        g.owner = AUTO_OWNER_TRACKING;
        pid_reset(&g.pid_roll);
        pid_reset(&g.pid_pitch);
        g.err_x_f = 0;
        g.err_y_f = 0;
    } else if (next == AUTO_STATE_TARGET_RECOVERY_20S) {
        g.owner = AUTO_OWNER_TRACKING;
        pid_reset(&g.pid_roll);
        pid_reset(&g.pid_pitch);
        neutral_attitude();
    } else if (next == AUTO_STATE_CONTROLLED_LANDING) {
        g.owner = AUTO_OWNER_TRACKING;
        pid_reset(&g.pid_roll);
        pid_reset(&g.pid_pitch);
        neutral_attitude();
        g.touchdown_ms = 0;
        g.on_ground_ms = 0;
        g.disarm_sent = false;
        g.disarm_sent_ms = 0;
    } else if (next == AUTO_STATE_IDLE || next == AUTO_STATE_DISARMED ||
               next == AUTO_STATE_EMERGENCY_STOP || next == AUTO_STATE_LINK_LOSS_ABORT) {
        g.owner = AUTO_OWNER_NONE;
        g.rapid_up_accel_ms = 0;
        g.imu_up_accel_lp = 0.0f;
        g.imu_up_accel_lp_init = false;
        clear_control_outputs();
    }

    log_transition(prev, next, why);
    set_status(why ? why : auto_flight_state_name(next));
}

bool laser_measurement_trusted(const camera_detection_summary_t &s, uint32_t age_ms,
                               float *h_cm_out)
{
    if (age_ms > kDetFreshMs) return false;
    if (!s.laser_found) return false;
    if (s.laser_track_state != CAMERA_LASER_TRACK_TRACKING) return false;
    if (!isfinite(s.laser_height_cm)) return false;
    if (s.laser_height_cm < kHeightMinCm || s.laser_height_cm > kHeightMaxCm) return false;
    if (g.height_filt_valid) {
        const float dh = fabsf(s.laser_height_cm - g.last_height_cm);
        if (dh > kHeightRateMaxCmPerFrame) return false;
    }
    if (h_cm_out) *h_cm_out = s.laser_height_cm;
    return true;
}

bool green_measurement_trusted(const camera_detection_summary_t &s, uint32_t age_ms)
{
    if (age_ms > kDetFreshMs) return false;
    if (!s.green_found) return false;
    if (s.green_width < 4 || s.green_height < 4) return false;
    return true;
}

void update_height_filter(bool trusted, float h_cm)
{
    if (!trusted) {
        g.height_filt_valid = false;
        return;
    }
    if (!g.height_filt_valid) {
        g.height_filt_cm = h_cm;
        g.height_filt_valid = true;
    } else {
        g.height_filt_cm = 0.35f * h_cm + 0.65f * g.height_filt_cm;
    }
    g.last_height_cm = h_cm;
}

float height_pid_thr(float dt, bool enable)
{
    if (!enable || !g.height_filt_valid) {
        pid_reset(&g.pid_height);
        return g.hover_thr_pct > 1.0f ? g.hover_thr_pct : (float)g.thr_pct;
    }
    const float e = kHeightDesCm - g.height_filt_cm; // below 400 mm → +e → +thr
    const float raw = g.hover_thr_pct + pid_step(&g.pid_height, e, dt, true);
    const float lo = 0.0f;
    const float hi = (float)kHeightThrMaxPct;
    float u = clampf(raw, lo, hi);
    if (u >= hi - 0.5f && e > 0) {
        if (g.pid_height.i > 0) g.pid_height.i *= 0.9f;
    } else if (u <= lo + 0.5f && e < 0) {
        if (g.pid_height.i < 0) g.pid_height.i *= 0.9f;
    }
    return u;
}

void visual_pid_update(float ex, float ey, float dt, bool enable)
{
    if (!enable || !kEnableVisualCorrections) {
        pid_reset(&g.pid_roll);
        pid_reset(&g.pid_pitch);
        neutral_attitude();
        return;
    }
    if (!g.visual_axis_warning_logged) {
        ESP_LOGW(TAG,
                 "Visual corrections ON (axis signs roll_ex=%+.0f pitch_ey=%+.0f "
                 "stick_scale=%.1f deg) max_cmd=%.1f deg — verify axes on bench",
                 (double)kAxisSignRollFromEx, (double)kAxisSignPitchFromEy,
                 (double)kRcStickAngleMaxDeg, (double)kMaxAttCmdDeg);
        g.visual_axis_warning_logged = true;
    }

    if (fabsf(ex) < kPixelDeadband) ex = 0;
    if (fabsf(ey) < kPixelDeadband) ey = 0;
    g.err_x_f = ex;
    g.err_y_f = ey;

    float roll = kAxisSignRollFromEx * pid_step(&g.pid_roll, ex, dt, true);
    float pitch = kAxisSignPitchFromEy * pid_step(&g.pid_pitch, ey, dt, true);
    roll = clampf(roll, -kMaxAttCmdDeg, kMaxAttCmdDeg);
    pitch = clampf(pitch, -kMaxAttCmdDeg, kMaxAttCmdDeg);
    const float max_step = kVisCmdRateDegPerS * ((dt > 1e-4f) ? dt : 0.05f);
    roll = clampf(roll, g.roll_cmd_deg - max_step, g.roll_cmd_deg + max_step);
    pitch = clampf(pitch, g.pitch_cmd_deg - max_step, g.pitch_cmd_deg + max_step);
    roll = clampf(roll, -kMaxAttCmdDeg, kMaxAttCmdDeg);
    pitch = clampf(pitch, -kMaxAttCmdDeg, kMaxAttCmdDeg);
    g.roll_cmd_deg = roll;
    g.pitch_cmd_deg = pitch;
    g.roll_pwm = angle_deg_to_pwm(roll);
    g.pitch_pwm = angle_deg_to_pwm(pitch);
    g.yaw_pwm = FC_RC_PWM_TRIM;
}

bool get_fresh_attitude(fc_mav_attitude_t *out)
{
    fc_mav_attitude_t att = {};
    if (!out || !fc_mavlink_get_attitude(&att)) {
        return false;
    }
    const uint32_t t = now_ms();
    if (!g.att_watch_init) {
        g.att_boot_ms = att.time_boot_ms;
        g.att_change_wall_ms = t;
        g.att_watch_init = true;
        return false;
    }
    if (att.time_boot_ms != g.att_boot_ms) {
        g.att_boot_ms = att.time_boot_ms;
        g.att_change_wall_ms = t;
        *out = att;
        return true;
    }
    if ((t - g.att_change_wall_ms) > kAttFreshMs) {
        return false;
    }
    *out = att;
    return true;
}

bool capture_attitude_baseline()
{
    fc_mav_attitude_t att = {};
    if (!get_fresh_attitude(&att)) {
        g.origin_att_valid = false;
        return false;
    }
    g.origin_roll_deg = att.roll_rad * kRadToDeg;
    g.origin_pitch_deg = att.pitch_rad * kRadToDeg;
    g.origin_yaw_deg = att.yaw_rad * kRadToDeg;
    g.origin_att_valid = true;
    g.origin_drift_ms = 0;
    ESP_LOGW(TAG,
             "Tracking attitude ref R/P/Y=%.1f/%.1f/%.1f (STABILIZE)",
             (double)g.origin_roll_deg, (double)g.origin_pitch_deg,
             (double)g.origin_yaw_deg);
    return true;
}

float yaw_delta_deg(float a, float b)
{
    float d = a - b;
    while (d > 180.0f) d -= 360.0f;
    while (d < -180.0f) d += 360.0f;
    return d;
}

bool check_rapid_upward_accel(uint32_t t_ms)
{
    // Active ONLY while tracking owns control; never active in PILOT_MANUAL.
    if (g.owner != AUTO_OWNER_TRACKING || !is_tracking_state(g.state)) {
        g.rapid_up_accel_ms = 0;
        g.imu_up_accel_lp_init = false;
        return false;
    }
    fc_mav_scaled_imu_t imu = {};
    if (!fc_mavlink_get_scaled_imu(&imu)) {
        g.rapid_up_accel_ms = 0;
        return false;
    }
    const float ax_mps2 = (float)imu.xacc_mG * 0.00980665f;
    const float ay_mps2 = (float)imu.yacc_mG * 0.00980665f;
    const float az_mps2 = (float)imu.zacc_mG * 0.00980665f;

    fc_mav_attitude_t att = {};
    float a_up_mps2 = 0.0f;
    if (get_fresh_attitude(&att)) {
        const float cr = cosf(att.roll_rad);
        const float sr = sinf(att.roll_rad);
        const float cp = cosf(att.pitch_rad);
        const float sp = sinf(att.pitch_rad);
        const float f_down = (-sp) * ax_mps2 + (sr * cp) * ay_mps2 + (cr * cp) * az_mps2;
        // SCALED_IMU is specific force: at rest its vector opposes gravity (~ -g along NED-down).
        a_up_mps2 = -(f_down + 9.80665f);
    } else {
        a_up_mps2 = -(az_mps2 + 9.80665f);
    }

    if (!g.imu_up_accel_lp_init) {
        g.imu_up_accel_lp = a_up_mps2;
        g.imu_up_accel_lp_init = true;
    } else {
        g.imu_up_accel_lp += kUpAccelFilterAlpha * (a_up_mps2 - g.imu_up_accel_lp);
    }

    if (g.imu_up_accel_lp >= kRapidUpAccelMps2) {
        if (!g.rapid_up_accel_ms) g.rapid_up_accel_ms = t_ms;
        if ((uint32_t)(t_ms - g.rapid_up_accel_ms) >= kRapidUpAccelPersistMs) {
            ESP_LOGE(TAG,
                     "Rapid upward acceleration %.2f m/s^2 persists — controlled landing",
                     (double)g.imu_up_accel_lp);
            return true;
        }
    } else {
        g.rapid_up_accel_ms = 0;
    }
    return false;
}

bool check_instability(bool visual_on)
{
    fc_mav_attitude_t att = {};
    if (!get_fresh_attitude(&att)) {
        const uint32_t t = now_ms();
        if (!g.instability_ms) g.instability_ms = t;
        if ((t - g.instability_ms) >= kInstabilityPersistMs) {
            ESP_LOGE(TAG, "Attitude telemetry stale/unavailable");
            return true;
        }
        return false;
    }
    const float roll_deg = att.roll_rad * kRadToDeg;
    const float pitch_deg = att.pitch_rad * kRadToDeg;
    const float yaw_deg = att.yaw_rad * kRadToDeg;
    bool bad = false;
    bool origin_bad = false;
    if (fabsf(roll_deg) > kAttLimitDeg || fabsf(pitch_deg) > kAttLimitDeg) {
        bad = true;
    }
    if (att.rates_valid) {
        if (fabsf(att.rollspeed_rad_s) > kRateLimitRadS ||
            fabsf(att.pitchspeed_rad_s) > kRateLimitRadS) {
            bad = true;
        }
    }
    if (visual_on) {
        if (fabsf(roll_deg - g.roll_cmd_deg) > kAttErrorLimitDeg ||
            fabsf(pitch_deg - g.pitch_cmd_deg) > kAttErrorLimitDeg) {
            bad = true;
        }
    }
    if (g.origin_att_valid) {
        if (fabsf(roll_deg - g.origin_roll_deg) > kOriginAttDriftDeg ||
            fabsf(pitch_deg - g.origin_pitch_deg) > kOriginAttDriftDeg ||
            fabsf(yaw_delta_deg(yaw_deg, g.origin_yaw_deg)) > kOriginYawDriftDeg) {
            origin_bad = true;
        }
    }
    const bool sat =
        (g.roll_pwm <= 1000 + 5 || g.roll_pwm >= 2000 - 5 ||
         g.pitch_pwm <= 1000 + 5 || g.pitch_pwm >= 2000 - 5);
    const uint32_t t = now_ms();
    if (sat) {
        if (!g.sat_ms) g.sat_ms = t;
        if ((t - g.sat_ms) >= kSatPersistMs) bad = true;
    } else {
        g.sat_ms = 0;
    }

    fc_mav_sys_status_t sys = {};
    if (fc_mavlink_get_sys_status(&sys)) {
        const uint32_t watched = sys.sensors_enabled & kSysHealthWatchMask;
        const uint32_t bad_bits = watched & ~sys.sensors_health;
        if (bad_bits != 0) {
            bad = true;
            ESP_LOGW(TAG, "Attitude-health bits unhealthy mask=0x%08x",
                     (unsigned)bad_bits);
        }
    }

    if (origin_bad) {
        if (!g.origin_drift_ms) g.origin_drift_ms = t;
        if ((t - g.origin_drift_ms) >= kOriginDriftPersistMs) {
            ESP_LOGE(TAG, "Attitude-ref drift persist R=%.1f P=%.1f Y=%.1f",
                     (double)roll_deg, (double)pitch_deg, (double)yaw_deg);
            return true;
        }
    } else {
        g.origin_drift_ms = 0;
    }

    if (bad) {
        if (!g.instability_ms) g.instability_ms = t;
        if ((t - g.instability_ms) >= kInstabilityPersistMs) {
            ESP_LOGE(TAG, "Instability persist R=%.1f P=%.1f",
                     (double)roll_deg, (double)pitch_deg);
            return true;
        }
    } else {
        g.instability_ms = 0;
    }
    return false;
}

bool camera_frozen(bool have_det, uint32_t age_ms, uint32_t seq, uint32_t t_ms)
{
    if (!have_det) return true;
    if (age_ms > 1000) return true;
    if (seq != g.last_seen_frame_seq) {
        g.last_seen_frame_seq = seq;
        g.last_seen_frame_ms = t_ms;
        return false;
    }
    return (t_ms - g.last_seen_frame_ms) > 600u;
}

bool touchdown_confirmed(bool laser_ok, float h_cm)
{
    const uint32_t t = now_ms();
    const bool thr_low = g.thr_pct <= 5;
    const bool h_low = laser_ok && h_cm <= kLandHeightNearCm;

    fc_mav_extended_sys_state_t ext = {};
    bool on_ground_persist = false;
    if (fc_mavlink_get_extended_sys_state(&ext)) {
        g.landed_state = ext.landed_state;
        g.landed_state_valid = true;
        if (ext.landed_state == MAV_LANDED_STATE_ON_GROUND) {
            if (!g.on_ground_ms) g.on_ground_ms = t;
            on_ground_persist = (t - g.on_ground_ms) >= kLandedStatePersistMs;
        } else {
            g.on_ground_ms = 0;
        }
    } else {
        g.landed_state_valid = false;
        g.on_ground_ms = 0;
    }

    fc_mav_attitude_t att = {};
    bool att_level = false;
    if (get_fresh_attitude(&att)) {
        att_level = fabsf(att.roll_rad * kRadToDeg) < 8.0f &&
                    fabsf(att.pitch_rad * kRadToDeg) < 8.0f;
    }

    if (on_ground_persist && thr_low && att_level) {
        if (laser_ok && !h_low) {
            // Still reading high AGL — do not trust ON_GROUND alone.
        } else {
            if (!g.touchdown_ms) g.touchdown_ms = t;
            if ((t - g.touchdown_ms) >= kTouchdownHoldMs) return true;
            return false;
        }
    }

    if (thr_low && h_low && att_level) {
        if (!g.touchdown_ms) g.touchdown_ms = t;
        return (t - g.touchdown_ms) >= kTouchdownHoldMs;
    }

    g.touchdown_ms = 0;
    return false;
}

bool compute_tracking_ready_unlocked()
{
    const bool green_ok = g.green_ok_streak >= kGreenReliableFrames;
    const bool laser_ok = g.laser_ok_streak >= kLaserReliableFrames;
    const bool state_ok = (g.state == AUTO_STATE_IDLE || g.state == AUTO_STATE_PILOT_MANUAL);
    const bool sticks_ok = (!g.pilot_connected) || g.pilot_sticks_neutral;
    return green_ok && laser_ok && g.fc_mode_stabilize &&
           !g.emergency_latched && !g.link_loss_latched &&
           state_ok && sticks_ok;
}

void trigger_pilot_takeover_unlocked(const char *why)
{
    g.session_active = true;
    g.streaming = true;
    g.roll_pwm = g.pilot_roll_pwm;
    g.pitch_pwm = g.pilot_pitch_pwm;
    g.yaw_pwm = g.pilot_yaw_pwm;
    g.thr_pct = g.pilot_thr_pct;
    enter_state(AUTO_STATE_PILOT_MANUAL, why);
}

} // namespace

extern "C" const char *auto_flight_state_name(auto_flight_state_t s)
{
    switch (s) {
        case AUTO_STATE_IDLE: return "IDLE";
        case AUTO_STATE_PILOT_MANUAL: return "PILOT_MANUAL";
        case AUTO_STATE_EXPOSURE_WAIT_5S: return "EXPOSURE_WAIT_5S";
        case AUTO_STATE_ACTIVE_VISUAL_TRACKING: return "ACTIVE_VISUAL_TRACKING";
        case AUTO_STATE_TARGET_RECOVERY_20S: return "TARGET_RECOVERY_20S";
        case AUTO_STATE_CONTROLLED_LANDING: return "CONTROLLED_LANDING";
        case AUTO_STATE_LANDING_UNCONFIRMED: return "LANDING_UNCONFIRMED";
        case AUTO_STATE_DISARMED: return "DISARMED";
        case AUTO_STATE_EMERGENCY_STOP: return "EMERGENCY_STOP";
        case AUTO_STATE_LINK_LOSS_ABORT: return "LINK_LOSS_ABORT";
        default: return "?";
    }
}

extern "C" const char *auto_flight_owner_name(auto_control_owner_t o)
{
    switch (o) {
        case AUTO_OWNER_PILOT: return "PILOT";
        case AUTO_OWNER_TRACKING: return "TRACKING";
        default: return "NONE";
    }
}

extern "C" void auto_flight_init(void)
{
    if (!g_mtx) {
        g_mtx = xSemaphoreCreateMutex();
    }
    memset(&g, 0, sizeof(g));
    g.state = AUTO_STATE_IDLE;
    g.owner = AUTO_OWNER_NONE;
    g.roll_pwm = FC_RC_PWM_TRIM;
    g.pitch_pwm = FC_RC_PWM_TRIM;
    g.yaw_pwm = FC_RC_PWM_TRIM;
    g.pilot_roll_pwm = FC_RC_PWM_TRIM;
    g.pilot_pitch_pwm = FC_RC_PWM_TRIM;
    g.pilot_yaw_pwm = FC_RC_PWM_TRIM;
    g.pilot_sticks_neutral = true;
    g.pid_roll = {kVisKp, kVisKi, kVisKd, 0, 0, kVisILimit, false};
    g.pid_pitch = {kVisKp, kVisKi, kVisKd, 0, 0, kVisILimit, false};
    g.pid_height = {kHKp, kHKi, kHKd, 0, 0, kHILimit, false};
    set_status("Idle — fly manually in STABILIZE; await green + laser");
}

extern "C" bool auto_flight_session_active(void)
{
    bool v = false;
    if (lock_ms(20)) {
        v = g.session_active;
        unlock();
    }
    return v;
}

extern "C" bool auto_flight_emergency_latched(void)
{
    bool v = false;
    if (lock_ms(20)) {
        v = g.emergency_latched;
        unlock();
    }
    return v;
}

extern "C" bool auto_flight_link_loss_latched(void)
{
    bool v = false;
    if (lock_ms(20)) {
        v = g.link_loss_latched;
        unlock();
    }
    return v;
}

extern "C" bool auto_flight_hb_inhibit_requested(void)
{
    bool v = false;
    if (lock_ms(20)) {
        v = g.link_loss_latched && g.land_failsafe_fallback;
        unlock();
    }
    return v;
}

extern "C" bool auto_flight_start_blocked(void)
{
    bool v = false;
    if (lock_ms(20)) {
        v = g.emergency_latched || g.link_loss_latched;
        unlock();
    }
    return v;
}

extern "C" void auto_flight_get_rc(auto_flight_rc_t *out)
{
    if (!out) return;
    if (!lock_ms(20)) {
        out->roll_pwm = FC_RC_PWM_TRIM;
        out->pitch_pwm = FC_RC_PWM_TRIM;
        out->yaw_pwm = FC_RC_PWM_TRIM;
        out->thr_pct = 0;
        out->streaming = false;
        return;
    }
    out->roll_pwm = g.roll_pwm;
    out->pitch_pwm = g.pitch_pwm;
    out->yaw_pwm = g.yaw_pwm;
    out->thr_pct = g.thr_pct;
    out->streaming = g.streaming && g.session_active &&
                     !g.emergency_latched && !g.link_loss_latched;
    unlock();
}

extern "C" void auto_flight_get_status(auto_flight_status_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (!lock_ms(40)) {
        snprintf(out->status, sizeof(out->status), "lock busy");
        return;
    }
    out->state = g.state;
    out->owner = g.owner;
    out->session_active = g.session_active;
    out->emergency_latched = g.emergency_latched;
    out->link_loss_latched = g.link_loss_latched;
    out->fc_mode_stabilize = g.fc_mode_stabilize;
    out->visual_enabled = kEnableVisualCorrections &&
                          (g.state == AUTO_STATE_ACTIVE_VISUAL_TRACKING);
    out->laser_trusted = g.laser_ok_streak >= kLaserReliableFrames;
    out->green_trusted = g.green_ok_streak >= kGreenReliableFrames;
    out->tracking_ready = compute_tracking_ready_unlocked();
    out->pilot_connected = g.pilot_connected;
    out->sticks_neutral = g.pilot_sticks_neutral;
    out->landed_state_available = g.landed_state_valid;
    out->landed_state = g.landed_state;
    out->state_ms = now_ms() - g.state_enter_ms;
    if (g.state == AUTO_STATE_EXPOSURE_WAIT_5S) {
        const uint32_t elapsed = now_ms() - g.exposure_start_ms;
        out->exposure_ms_left = (elapsed < kExposureWaitMs) ? (kExposureWaitMs - elapsed) : 0;
    }
    if (g.state == AUTO_STATE_TARGET_RECOVERY_20S) {
        const uint32_t elapsed = now_ms() - g.state_enter_ms;
        out->recovery_ms_left = (elapsed < kGreenRecoverMs) ? (kGreenRecoverMs - elapsed) : 0;
    }
    out->height_cm = g.height_filt_valid ? g.height_filt_cm : NAN;
    out->error_x_px = g.err_x_f;
    out->error_y_px = g.err_y_f;
    out->roll_cmd_deg = g.roll_cmd_deg;
    out->pitch_cmd_deg = g.pitch_cmd_deg;
    out->thr_pct_cmd = (float)g.thr_pct;
    out->hover_thr_pct = g.hover_thr_pct;
    out->pilot_roll_pwm = g.pilot_roll_pwm;
    out->pilot_pitch_pwm = g.pilot_pitch_pwm;
    out->pilot_yaw_pwm = g.pilot_yaw_pwm;
    out->pilot_thr_pct = g.pilot_thr_pct;
    snprintf(out->status, sizeof(out->status), "%s", g.status);
    unlock();
}

extern "C" bool auto_flight_set_pilot_input(bool connected,
                                            uint16_t roll_pwm,
                                            uint16_t pitch_pwm,
                                            uint16_t yaw_pwm,
                                            uint16_t thr_pct,
                                            char *err,
                                            size_t err_len)
{
    const uint16_t r = clamp_u16((int)roll_pwm, FC_RC_PWM_MIN, FC_RC_PWM_MAX);
    const uint16_t p = clamp_u16((int)pitch_pwm, FC_RC_PWM_MIN, FC_RC_PWM_MAX);
    const uint16_t y = clamp_u16((int)yaw_pwm, FC_RC_PWM_MIN, FC_RC_PWM_MAX);
    const uint16_t thr = clamp_u16((int)thr_pct, 0, FC_THR_PERMILLE_MAX);
    const uint32_t t = now_ms();

    if (!lock_ms(40)) {
        if (err && err_len) snprintf(err, err_len, "lock busy");
        return false;
    }

    // Each packet is also a heartbeat. Identical stick/throttle values remain
    // live pilot input; loss is based on missing packets or an explicit disconnect.
    g.pilot_connected = connected;
    g.pilot_last_rx_ms = connected ? t : 0;
    g.pilot_roll_pwm = connected ? r : FC_RC_PWM_TRIM;
    g.pilot_pitch_pwm = connected ? p : FC_RC_PWM_TRIM;
    g.pilot_yaw_pwm = connected ? y : FC_RC_PWM_TRIM;
    g.pilot_thr_pct = connected ? thr : 0;
    g.pilot_sticks_neutral = !connected ||
                             sticks_within_band(g.pilot_roll_pwm, g.pilot_pitch_pwm,
                                                g.pilot_yaw_pwm, kStickNeutralBandUs);

    if (g.emergency_latched || g.link_loss_latched) {
        unlock();
        if (err && err_len) snprintf(err, err_len, "Safety latched");
        return false;
    }

    const bool stab = fc_reports_stabilize();
    g.fc_mode_stabilize = stab;

    // Immediate PILOT takeover from any tracking state on meaningful stick movement.
    if (connected && is_tracking_state(g.state)) {
        const bool stick_moved = !sticks_within_band(r, p, y, kPilotTakeoverStickUs);
        const bool thr_moved = abs((int)thr - (int)g.tracking_entry_thr_pct) > kPilotTakeoverThrPct;
        if (stick_moved || thr_moved) {
            trigger_pilot_takeover_unlocked(
                "Pilot takeover — visual tracking paused (sticks moved)");
            unlock();
            return true;
        }
    }

    if (!connected) {
        if (g.state == AUTO_STATE_PILOT_MANUAL) {
            const bool armed = fc_is_armed();
            if (armed) {
                g.link_loss_latched = true;
                g.session_active = false;
                g.land_failsafe_pending = true;
                g.land_failsafe_confirmed = false;
                g.land_failsafe_fallback = false;
                g.land_failsafe_start_ms = t;
                g.land_failsafe_last_tx_ms = t;
                g.link_loss_ground_ms = 0;
                g.link_loss_stabilize_last_tx_ms = 0;
                g.link_loss_stabilize_restored = false;
                clear_control_outputs();
                enter_state(AUTO_STATE_LINK_LOSS_ABORT,
                            "Controller disconnected while armed — requesting FC LAND");
            } else {
                g.session_active = false;
                g.streaming = false;
                clear_control_outputs();
                enter_state(AUTO_STATE_IDLE, "Controller disconnected (disarmed)");
            }
            unlock();
            (void)fc_command_centre_set_auto(false);
            if (armed && !fc_mavlink_set_mode_land()) {
                if (lock_ms(40)) {
                    g.land_failsafe_fallback = true;
                    set_status("Controller disconnected (LATCHED) — LAND TX failed; retrying LAND with RC released");
                    unlock();
                }
            }
            return true;
        }
        unlock();
        return true;
    }

    if (!stab) {
        if (g.state == AUTO_STATE_PILOT_MANUAL) {
            g.streaming = false;
            set_status("Waiting FC STABILIZE — pilot RC override paused");
        }
        unlock();
        if (err && err_len) snprintf(err, err_len, "FC must report STABILIZE");
        return false;
    }

    bool need_claim = false;
    if (g.state == AUTO_STATE_IDLE) {
        need_claim = true;
    } else if (g.state == AUTO_STATE_PILOT_MANUAL) {
        g.roll_pwm = r;
        g.pitch_pwm = p;
        g.yaw_pwm = y;
        g.thr_pct = thr;
        g.streaming = true;
        g.session_active = true;
        g.owner = AUTO_OWNER_PILOT;
    }
    unlock();

    if (need_claim) {
        fc_command_status_t st = {};
        fc_command_centre_get_status(&st);
        if (!st.fc_connected || st.flight_enabled || st.motor_test_enabled) {
            if (err && err_len) {
                snprintf(err, err_len, "FC offline or motor-test/manual conflict");
            }
            return false;
        }
        if (!fc_command_centre_set_auto(true)) {
            if (err && err_len) snprintf(err, err_len, "FC must report STABILIZE");
            return false;
        }
        if (lock_ms(40)) {
            if (g.state == AUTO_STATE_IDLE && !g.emergency_latched && !g.link_loss_latched) {
                g.session_active = true;
                g.streaming = true;
                g.roll_pwm = r;
                g.pitch_pwm = p;
                g.yaw_pwm = y;
                g.thr_pct = thr;
                enter_state(AUTO_STATE_PILOT_MANUAL,
                            "PILOT manual STABILIZE (USB controller active)");
            }
            unlock();
        }
    }
    return true;
}

extern "C" bool auto_flight_pilot_takeover(char *err, size_t err_len)
{
    const uint32_t t = now_ms();
    if (!lock_ms(40)) {
        if (err && err_len) snprintf(err, err_len, "lock busy");
        return false;
    }
    if (g.emergency_latched || g.link_loss_latched) {
        unlock();
        if (err && err_len) snprintf(err, err_len, "Safety latched");
        return false;
    }
    if (!is_tracking_state(g.state)) {
        unlock();
        return true;
    }
    if (!g.pilot_connected || !g.pilot_last_rx_ms ||
        (t - g.pilot_last_rx_ms) > kPilotInputFreshMs) {
        unlock();
        if (err && err_len) snprintf(err, err_len, "Fresh pilot input unavailable");
        return false;
    }
    if (!fc_reports_stabilize()) {
        unlock();
        if (err && err_len) snprintf(err, err_len, "FC must report STABILIZE");
        return false;
    }
    trigger_pilot_takeover_unlocked("Tracking switch OFF — PILOT control");
    unlock();
    return true;
}

extern "C" void auto_flight_on_link_lost(void)
{
    if (!lock_ms(50)) {
        g.link_loss_latched = true;
        g.session_active = false;
        g.streaming = false;
        g.thr_pct = 0;
        g.owner = AUTO_OWNER_NONE;
        g.state = AUTO_STATE_LINK_LOSS_ABORT;
        return;
    }
    if (!g.session_active && g.state != AUTO_STATE_LANDING_UNCONFIRMED &&
        g.state != AUTO_STATE_CONTROLLED_LANDING) {
        unlock();
        return;
    }
    g.link_loss_latched = true;
    g.session_active = false;
    g.link_loss_ground_ms = 0;
    g.link_loss_stabilize_last_tx_ms = 0;
    g.link_loss_stabilize_restored = false;
    clear_control_outputs();
    enter_state(AUTO_STATE_LINK_LOSS_ABORT,
                "Link lost during flight — RC stopped; FC FS_GCS owns failsafe");
    unlock();
}

extern "C" bool auto_flight_clear_emergency_latch(char *err, size_t err_len)
{
    if (!lock_ms(100)) {
        if (err && err_len) snprintf(err, err_len, "lock busy");
        return false;
    }
    if (g.session_active) {
        unlock();
        if (err && err_len) snprintf(err, err_len, "Stop active session first");
        return false;
    }
    g.emergency_latched = false;
    g.link_loss_latched = false;
    g.land_failsafe_pending = false;
    g.land_failsafe_confirmed = false;
    g.land_failsafe_fallback = false;
    g.link_loss_ground_ms = 0;
    g.link_loss_stabilize_last_tx_ms = 0;
    g.link_loss_stabilize_restored = false;
    enter_state(AUTO_STATE_IDLE, "Safety latch cleared");
    unlock();
    return true;
}

extern "C" bool auto_flight_start(char *err, size_t err_len)
{
    if (!lock_ms(100)) {
        if (err && err_len) snprintf(err, err_len, "lock busy");
        return false;
    }
    if (g.emergency_latched || g.link_loss_latched) {
        unlock();
        if (err && err_len) {
            snprintf(err, err_len, "Safety latched — clear latch before tracking");
        }
        return false;
    }
    if (is_tracking_state(g.state) ||
        g.state == AUTO_STATE_CONTROLLED_LANDING ||
        g.state == AUTO_STATE_LANDING_UNCONFIRMED) {
        unlock();
        if (err && err_len) snprintf(err, err_len, "Tracking/landing already active");
        return false;
    }
    if (g.state != AUTO_STATE_PILOT_MANUAL || g.owner != AUTO_OWNER_PILOT ||
        !g.session_active || !g.pilot_connected || !g.pilot_last_rx_ms ||
        (now_ms() - g.pilot_last_rx_ms) > kPilotInputFreshMs) {
        unlock();
        if (err && err_len) snprintf(err, err_len, "Arm and fly manually in PILOT control first");
        return false;
    }
    const bool green_ready = g.green_ok_streak >= kGreenReliableFrames;
    const bool laser_ready = g.laser_ok_streak >= kLaserReliableFrames;
    if (!green_ready || !laser_ready) {
        unlock();
        if (err && err_len) {
            snprintf(err, err_len, "Need both green object and laser height ready");
        }
        return false;
    }
    if (g.pilot_connected && !g.pilot_sticks_neutral) {
        unlock();
        if (err && err_len) {
            snprintf(err, err_len, "Center joystick sticks before starting tracking");
        }
        return false;
    }
    unlock();

    fc_command_status_t st = {};
    fc_command_centre_get_status(&st);
    if (!st.fc_connected) {
        if (err && err_len) snprintf(err, err_len, "FC offline");
        return false;
    }
    if (!st.fc_armed) {
        if (err && err_len) snprintf(err, err_len, "Arm and fly manually before starting tracking");
        return false;
    }
    if (strcmp(st.flight_mode, "STABILIZE") != 0 || !fc_reports_stabilize()) {
        if (err && err_len) {
            snprintf(err, err_len, "FC must report STABILIZE (got %s)",
                     st.flight_mode[0] ? st.flight_mode : "—");
        }
        return false;
    }
    if (st.flight_enabled) {
        if (err && err_len) snprintf(err, err_len, "Revoke manual flight panel first");
        return false;
    }
    if (st.motor_test_enabled) {
        if (err && err_len) snprintf(err, err_len, "Revoke motor test first");
        return false;
    }

    if (!fc_command_centre_auto_enabled()) {
        if (!fc_command_centre_set_auto(true)) {
            if (err && err_len) snprintf(err, err_len, "Could not claim STABILIZE RC override");
            return false;
        }
    }

    if (!lock_ms(200)) {
        if (err && err_len) snprintf(err, err_len, "lock busy after claim");
        return false;
    }
    g.fc_mode_stabilize = true;
    g.session_active = true;
    g.streaming = true;
    // Preserve pilot's current hover throttle (clamped to tracking ceiling); never jump.
    const uint16_t base_thr = g.pilot_connected ? g.pilot_thr_pct : g.thr_pct;
    g.hover_thr_pct = clampf((float)base_thr, 0.0f, (float)kHeightThrMaxPct);
    g.thr_pct = (uint16_t)g.hover_thr_pct;
    g.tracking_entry_thr_pct = base_thr;
    neutral_attitude();
    g.green_miss_streak = 0;
    g.disarm_sent = false;
    g.origin_drift_ms = 0;
    g.mode_lost_ms = 0;
    g.instability_ms = 0;
    g.sat_ms = 0;
    (void)capture_attitude_baseline();
    enter_state(AUTO_STATE_EXPOSURE_WAIT_5S,
                "Tracking armed — 5 s exposure settle (move sticks for PILOT)");
    unlock();
    return true;
}

extern "C" bool auto_flight_land(char *err, size_t err_len)
{
    if (!lock_ms(100)) {
        if (err && err_len) snprintf(err, err_len, "lock busy");
        return false;
    }
    if (!g.session_active) {
        unlock();
        if (err && err_len) snprintf(err, err_len, "No active tracking/pilot session");
        return false;
    }
    if (g.state == AUTO_STATE_EMERGENCY_STOP || g.state == AUTO_STATE_LINK_LOSS_ABORT) {
        unlock();
        if (err && err_len) snprintf(err, err_len, "Abort/E-Stop active");
        return false;
    }
    if (g.state == AUTO_STATE_CONTROLLED_LANDING ||
        g.state == AUTO_STATE_LANDING_UNCONFIRMED ||
        g.state == AUTO_STATE_DISARMED ||
        g.state == AUTO_STATE_IDLE) {
        unlock();
        if (err && err_len) snprintf(err, err_len, "Already landing/idle");
        return false;
    }
    enter_state(AUTO_STATE_CONTROLLED_LANDING, "Land Drone requested");
    unlock();
    return true;
}

extern "C" bool auto_flight_emergency_stop(char *err, size_t err_len)
{
    (void)err;
    (void)err_len;
    if (lock_ms(100)) {
        g.emergency_latched = true;
        g.session_active = false;
        clear_control_outputs();
        enter_state(AUTO_STATE_EMERGENCY_STOP, "Emergency Disarm");
        unlock();
    } else {
        g.emergency_latched = true;
        g.session_active = false;
        g.streaming = false;
        g.thr_pct = 0;
        g.owner = AUTO_OWNER_NONE;
        g.state = AUTO_STATE_EMERGENCY_STOP;
    }

    (void)fc_command_centre_set_auto(false);

    (void)fc_mavlink_rc_override(FC_RC_PWM_TRIM, FC_RC_PWM_TRIM, FC_RC_THR_ZERO, FC_RC_PWM_TRIM);
    const bool sent = fc_mavlink_force_disarm();
    uint8_t result = 0xFF;
    const bool ack = sent && fc_mavlink_wait_ack(MAV_CMD_COMPONENT_ARM_DISARM, &result, 1500);
    ESP_LOGE(TAG, "EMERGENCY force-disarm sent=%d ack=%d result=%u",
             (int)sent, (int)ack, (unsigned)result);
    if (lock_ms(50)) {
        set_status(ack && result == MAV_RESULT_ACCEPTED
                       ? "EMERGENCY STOP — motors force-disarmed"
                       : "EMERGENCY STOP — check FC ARM (force-disarm uncertain)");
        unlock();
    }
    return sent;
}

extern "C" void auto_flight_tick(uint32_t t_ms)
{
    if (!lock_ms(30)) {
        return;
    }

    // Always refresh FC STABILIZE status and live green/laser readiness from existing telemetry.
    g.fc_mode_stabilize = fc_reports_stabilize();
    fc_mav_attitude_t att_poll = {};
    (void)get_fresh_attitude(&att_poll);

    // Expire stale browser controller input promptly; if armed under pilot ownership,
    // trigger the existing link-loss safety path and release RC overrides immediately.
    if (g.pilot_connected && (t_ms - g.pilot_last_rx_ms) > kPilotInputFreshMs) {
        g.pilot_connected = false;
        g.pilot_roll_pwm = FC_RC_PWM_TRIM;
        g.pilot_pitch_pwm = FC_RC_PWM_TRIM;
        g.pilot_yaw_pwm = FC_RC_PWM_TRIM;
        g.pilot_thr_pct = 0;
        g.pilot_sticks_neutral = true;
        if (g.state == AUTO_STATE_PILOT_MANUAL) {
            const bool armed = fc_is_armed();
            if (armed) {
                ESP_LOGE(TAG,
                         "Pilot controller packet timeout (>%u ms) while armed — requesting FC LAND",
                         (unsigned)kPilotInputFreshMs);
                g.link_loss_latched = true;
                g.session_active = false;
                g.land_failsafe_pending = true;
                g.land_failsafe_confirmed = false;
                g.land_failsafe_fallback = false;
                g.land_failsafe_start_ms = t_ms;
                g.land_failsafe_last_tx_ms = t_ms;
                g.link_loss_ground_ms = 0;
                g.link_loss_stabilize_last_tx_ms = 0;
                g.link_loss_stabilize_restored = false;
                clear_control_outputs();
                enter_state(AUTO_STATE_LINK_LOSS_ABORT,
                            "Pilot controller timeout while armed — requesting FC LAND");
            } else {
                g.session_active = false;
                g.streaming = false;
                clear_control_outputs();
                enter_state(AUTO_STATE_IDLE, "Controller stream timed out (disarmed)");
            }
            unlock();
            (void)fc_command_centre_set_auto(false);
            if (armed && !fc_mavlink_set_mode_land()) {
                if (lock_ms(40)) {
                    g.land_failsafe_fallback = true;
                    set_status("Pilot timeout (LATCHED) — LAND TX failed; retrying LAND with RC released");
                    unlock();
                }
            }
            return;
        }
    }

    const float dt = 0.05f;
    camera_detection_summary_t det = {};
    uint32_t age_ms = 0;
    uint32_t seq = 0;
    const bool have_det = custom_detection_get_last_summary(&det, &age_ms, &seq);

    float h_cm = 0;
    const bool laser_ok = have_det && laser_measurement_trusted(det, age_ms, &h_cm);
    if (laser_ok) {
        update_height_filter(true, h_cm);
        g.laser_ok_streak++;
    } else {
        update_height_filter(false, 0);
        g.laser_ok_streak = 0;
    }

    const bool green_ok = have_det && green_measurement_trusted(det, age_ms);
    if (green_ok) {
        g.green_ok_streak++;
        g.green_miss_streak = 0;
    } else {
        g.green_ok_streak = 0;
        g.green_miss_streak++;
    }

    // Terminal latch states: never produce RC output.
    if (g.emergency_latched && g.state == AUTO_STATE_EMERGENCY_STOP) {
        clear_control_outputs();
        unlock();
        return;
    }
    if (g.link_loss_latched && g.state == AUTO_STATE_LINK_LOSS_ABORT) {
        clear_control_outputs();
        const bool fc_land = fc_reports_land();
        if (fc_land) {
            if (!g.land_failsafe_confirmed) {
                g.land_failsafe_confirmed = true;
                set_status("Link-loss failsafe (LATCHED) — FC LAND confirmed");
                ESP_LOGW(TAG, "Link-loss failsafe: FC LAND mode confirmed");
            }
            if (g.land_failsafe_pending) {
                g.land_failsafe_pending = false;
            }
        } else {
            // Keep trying until telemetry confirms LAND. The fallback also
            // inhibits GCS heartbeats, but must not stop command retries: a
            // missed initial release/mode packet must not leave old pilot RC
            // values latched at the FC.
            if (g.land_failsafe_pending && !g.land_failsafe_fallback &&
                (uint32_t)(t_ms - g.land_failsafe_start_ms) >= kLandModeConfirmMs) {
                g.land_failsafe_fallback = true;
                set_status("Pilot link lost (LATCHED) — LAND unconfirmed; retrying LAND, FC GCS failsafe fallback active");
                ESP_LOGE(TAG,
                         "Armed pilot link-loss: FC LAND not confirmed within %u ms — continuing LAND retries; "
                         "GCS heartbeat fallback active",
                         (unsigned)kLandModeConfirmMs);
            }
            if (!g.land_failsafe_pending ||
                (uint32_t)(t_ms - g.land_failsafe_last_tx_ms) < kLandModeRetryMs) {
                unlock();
                return;
            }
            g.land_failsafe_last_tx_ms = t_ms;
            unlock();
            (void)fc_mavlink_rc_override(0, 0, 0, 0);
            if (!fc_mavlink_set_mode_land()) {
                if (lock_ms(30)) {
                    g.land_failsafe_fallback = true;
                    set_status("Pilot link lost (LATCHED) — LAND retry TX failed; continuing retries with RC released");
                    unlock();
                }
            }
            return;
        }

        // Once LAND touchdown and FC disarm are both confirmed, restore STABILIZE
        // on the ground. Keep the link-loss latch set; this never arms the FC.
        fc_mav_extended_sys_state_t ext = {};
        const bool landed_fresh = fc_mavlink_get_extended_sys_state(&ext) &&
                                  ext.landed_state == MAV_LANDED_STATE_ON_GROUND &&
                                  (uint32_t)(t_ms - ext.last_ms) <= kLandedStateFreshMs;
        if (g.land_failsafe_confirmed && landed_fresh && fc_reports_disarmed()) {
            if (!g.link_loss_ground_ms) g.link_loss_ground_ms = t_ms;
            if ((uint32_t)(t_ms - g.link_loss_ground_ms) >= kLandedStatePersistMs) {
                if (fc_reports_stabilize()) {
                    if (!g.link_loss_stabilize_restored) {
                        g.link_loss_stabilize_restored = true;
                        set_status("Landed/disarmed — STABILIZE restored; safety latch remains set");
                    }
                } else if (!g.link_loss_stabilize_last_tx_ms ||
                           (uint32_t)(t_ms - g.link_loss_stabilize_last_tx_ms) >=
                               kStabilizeModeRetryMs) {
                    g.link_loss_stabilize_last_tx_ms = t_ms;
                    set_status("Landed/disarmed — requesting STABILIZE; safety latch remains set");
                    unlock();
                    (void)fc_mavlink_set_mode_stabilize();
                    return;
                }
            }
        } else {
            g.link_loss_ground_ms = 0;
        }
        unlock();
        return;
    }

    // Safety gates while tracking is active (EXPOSURE_WAIT_5S / ACTIVE_VISUAL_TRACKING / RECOVERY).
    if (g.session_active && is_tracking_state(g.state)) {
        // Immediate pilot takeover check on every tick too.
        if (g.pilot_connected) {
            const bool stick_moved = !sticks_within_band(
                g.pilot_roll_pwm, g.pilot_pitch_pwm, g.pilot_yaw_pwm, kPilotTakeoverStickUs);
            const bool thr_moved =
                abs((int)g.pilot_thr_pct - (int)g.tracking_entry_thr_pct) > kPilotTakeoverThrPct;
            if (stick_moved || thr_moved) {
                trigger_pilot_takeover_unlocked(
                    "Pilot takeover — visual tracking paused (sticks moved)");
                unlock();
                return;
            }
        }

        // Verify FC remains in STABILIZE during tracking.
        if (!g.fc_mode_stabilize) {
            if (!g.mode_lost_ms) g.mode_lost_ms = t_ms;
            if ((t_ms - g.mode_lost_ms) >= kModeLostPersistMs) {
                enter_state(AUTO_STATE_CONTROLLED_LANDING, "FC left STABILIZE — landing");
            }
        } else {
            g.mode_lost_ms = 0;
        }

        const bool visual_active =
            (g.state == AUTO_STATE_ACTIVE_VISUAL_TRACKING) && kEnableVisualCorrections;
        if (is_tracking_state(g.state)) {
            if (check_rapid_upward_accel(t_ms)) {
                enter_state(AUTO_STATE_CONTROLLED_LANDING,
                            "Rapid upward acceleration — controlled landing");
            } else if (camera_frozen(have_det, age_ms, seq, t_ms)) {
                enter_state(AUTO_STATE_CONTROLLED_LANDING, "Camera freeze — landing");
            } else if (check_instability(visual_active)) {
                enter_state(AUTO_STATE_CONTROLLED_LANDING, "Instability — landing");
            }
        }
    }

    switch (g.state) {
    case AUTO_STATE_IDLE: {
        g.owner = AUTO_OWNER_NONE;
        g.streaming = false;
        if (!g.fc_mode_stabilize) {
            set_status("Waiting for FC STABILIZE mode");
        } else if (compute_tracking_ready_unlocked()) {
            set_status("Ready — green + laser OK; press START OBJECT TRACKING");
        } else {
            set_status("Idle — fly manually in STABILIZE; await green + laser");
        }
        break;
    }
    case AUTO_STATE_PILOT_MANUAL: {
        g.owner = AUTO_OWNER_PILOT;
        if (!g.fc_mode_stabilize) {
            g.streaming = false;
            set_status("PILOT paused — FC must report STABILIZE");
            break;
        }
        g.streaming = g.pilot_connected;
        g.roll_pwm = g.pilot_roll_pwm;
        g.pitch_pwm = g.pilot_pitch_pwm;
        g.yaw_pwm = g.pilot_yaw_pwm;
        g.thr_pct = g.pilot_thr_pct;
        if (compute_tracking_ready_unlocked()) {
            set_status("PILOT STABILIZE — green + laser ready (sticks neutral)");
        } else if (!g.pilot_sticks_neutral) {
            set_status("PILOT STABILIZE — center sticks to allow tracking");
        } else {
            set_status("PILOT STABILIZE — hold over target for green + laser");
        }
        break;
    }
    case AUTO_STATE_EXPOSURE_WAIT_5S: {
        g.owner = AUTO_OWNER_TRACKING;
        g.streaming = true;
        neutral_attitude();
        g.thr_pct = (uint16_t)clampf(g.hover_thr_pct, 0.0f, (float)kHeightThrMaxPct);
        {
            const uint32_t elapsed = t_ms - g.exposure_start_ms;
            const uint32_t left =
                (elapsed < kExposureWaitMs) ? (kExposureWaitMs - elapsed) : 0;
            char buf[96];
            snprintf(buf, sizeof(buf),
                     "Exposure settle %u.%us left (move sticks for PILOT)",
                     (unsigned)(left / 1000u),
                     (unsigned)((left % 1000u) / 100u));
            set_status(buf);
        }
        if ((t_ms - g.exposure_start_ms) >= kExposureWaitMs) {
            if (g.laser_ok_streak >= kLaserReliableFrames &&
                g.green_ok_streak >= kGreenReliableFrames) {
                enter_state(AUTO_STATE_ACTIVE_VISUAL_TRACKING,
                            "Tracking active — green centre + laser 400 mm (STABILIZE)");
            } else if (g.laser_ok_streak >= kLaserReliableFrames) {
                enter_state(AUTO_STATE_TARGET_RECOVERY_20S,
                            "Exposure done — laser OK, awaiting green (20 s)");
            } else {
                enter_state(AUTO_STATE_CONTROLLED_LANDING,
                            "Laser height lost during exposure settle");
            }
        }
        break;
    }
    case AUTO_STATE_ACTIVE_VISUAL_TRACKING: {
        g.owner = AUTO_OWNER_TRACKING;
        g.streaming = true;
        set_status("TRACKING — green centre + laser 400 mm (STABILIZE)");
        if (!laser_ok) {
            pid_reset(&g.pid_height);
        } else {
            g.thr_pct = (uint16_t)clampf(height_pid_thr(dt, true), 0, kHeightThrMaxPct);
            g.hover_thr_pct = 0.98f * g.hover_thr_pct + 0.02f * (float)g.thr_pct;
        }
        if (g.green_miss_streak >= kGreenMissFrames) {
            enter_state(AUTO_STATE_TARGET_RECOVERY_20S, "Green lost — 20 s recovery hold");
            break;
        }
        if (green_ok) {
            visual_pid_update((float)det.green_x - kDesX,
                              (float)det.green_y - kDesY, dt, true);
        } else {
            pid_reset(&g.pid_roll);
            pid_reset(&g.pid_pitch);
            neutral_attitude();
        }
        break;
    }
    case AUTO_STATE_TARGET_RECOVERY_20S: {
        g.owner = AUTO_OWNER_TRACKING;
        g.streaming = true;
        neutral_attitude();
        {
            const uint32_t elapsed = t_ms - g.state_enter_ms;
            const uint32_t left =
                (elapsed < kGreenRecoverMs) ? (kGreenRecoverMs - elapsed) : 0;
            char buf[96];
            snprintf(buf, sizeof(buf),
                     "Green recovery %us — level + laser 400 mm (move sticks for PILOT)",
                     (unsigned)((left + 999u) / 1000u));
            set_status(buf);
        }
        if (laser_ok) {
            g.thr_pct = (uint16_t)clampf(height_pid_thr(dt, true), 0, kHeightThrMaxPct);
        } else {
            pid_reset(&g.pid_height);
        }
        if (g.green_ok_streak >= kGreenReliableFrames && laser_ok) {
            enter_state(AUTO_STATE_ACTIVE_VISUAL_TRACKING, "Green reacquired — tracking");
            break;
        }
        if ((t_ms - g.state_enter_ms) >= kGreenRecoverMs) {
            enter_state(AUTO_STATE_CONTROLLED_LANDING,
                        "Green recovery 20 s timeout — landing");
        }
        break;
    }
    case AUTO_STATE_CONTROLLED_LANDING: {
        g.owner = AUTO_OWNER_TRACKING;
        g.streaming = true;
        neutral_attitude();
        if (laser_ok && g.height_filt_valid) {
            const float soft = clampf(g.height_filt_cm * 3.0f, 0.0f,
                                      (float)kHeightThrMaxPct);
            const uint16_t want = (uint16_t)soft;
            if (g.thr_pct > want) {
                g.thr_pct = (g.thr_pct > want + kLandThrStepPerTick)
                                ? (uint16_t)(g.thr_pct - kLandThrStepPerTick)
                                : want;
            } else if (g.thr_pct > 0) {
                g.thr_pct = (g.thr_pct > kLandThrStepPerTick)
                                ? (uint16_t)(g.thr_pct - kLandThrStepPerTick)
                                : 0;
            }
        } else {
            g.thr_pct = (g.thr_pct > kLandThrStepPerTick)
                            ? (uint16_t)(g.thr_pct - kLandThrStepPerTick)
                            : 0;
        }

        if (touchdown_confirmed(laser_ok, laser_ok ? h_cm : 999.0f)) {
            if (!g.disarm_sent) {
                unlock();
                (void)fc_mavlink_disarm();
                if (!lock_ms(30)) return;
                if (g.state != AUTO_STATE_CONTROLLED_LANDING) break;
                g.disarm_sent = true;
                g.disarm_sent_ms = t_ms;
                set_status("Touchdown — disarm requested");
            } else {
                unlock();
                fc_command_status_t st = {};
                fc_command_centre_get_status(&st);
                fc_mav_command_ack_t ack = {};
                const bool got = fc_mavlink_get_last_ack(&ack);
                if (!lock_ms(30)) return;
                if (g.state != AUTO_STATE_CONTROLLED_LANDING) break;
                if (!st.fc_armed ||
                    (got && ack.command == MAV_CMD_COMPONENT_ARM_DISARM &&
                     ack.result == MAV_RESULT_ACCEPTED)) {
                    enter_state(AUTO_STATE_DISARMED, "Touchdown confirmed — disarmed");
                } else if ((t_ms - g.disarm_sent_ms) > 1500) {
                    enter_state(AUTO_STATE_LANDING_UNCONFIRMED,
                                "Touchdown cue but disarm not confirmed");
                }
            }
            break;
        }
        if ((t_ms - g.state_enter_ms) > kLandMaxMs) {
            enter_state(AUTO_STATE_LANDING_UNCONFIRMED,
                        "Landing unconfirmed — use Emergency Disarm if needed");
        }
        break;
    }
    case AUTO_STATE_LANDING_UNCONFIRMED: {
        g.thr_pct = 0;
        neutral_attitude();
        g.streaming = true;
        set_status("LANDING_UNCONFIRMED — Emergency Disarm available");
        fc_mav_extended_sys_state_t ext = {};
        if (fc_mavlink_get_extended_sys_state(&ext) &&
            ext.landed_state == MAV_LANDED_STATE_ON_GROUND && g.thr_pct <= 5) {
            if (!g.on_ground_ms) g.on_ground_ms = t_ms;
            if ((t_ms - g.on_ground_ms) >= kLandedStatePersistMs) {
                if (!g.disarm_sent) {
                    unlock();
                    (void)fc_mavlink_disarm();
                    if (!lock_ms(30)) return;
                    g.disarm_sent = true;
                    g.disarm_sent_ms = t_ms;
                } else {
                    unlock();
                    fc_command_status_t st = {};
                    fc_command_centre_get_status(&st);
                    if (!lock_ms(30)) return;
                    if (!st.fc_armed) {
                        enter_state(AUTO_STATE_DISARMED,
                                    "Landed state ON_GROUND — disarmed");
                    }
                }
            }
        } else {
            g.on_ground_ms = 0;
        }
        break;
    }
    case AUTO_STATE_DISARMED: {
        g.session_active = false;
        clear_control_outputs();
        if ((t_ms - g.state_enter_ms) > 1000) {
            enter_state(AUTO_STATE_IDLE, "Landing complete — idle");
            unlock();
            (void)fc_command_centre_set_auto(false);
            return;
        }
        break;
    }
    default:
        break;
    }

    unlock();
}
