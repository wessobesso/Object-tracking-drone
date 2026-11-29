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

// --- Height ---
constexpr float kInitialHoverCm = 25.0f;       // IMU-guided initial ascent target
constexpr float kInitialHoverTolCm = 3.0f;      // target approach tolerance only; no height-ceiling landing
constexpr float kHeightDesCm = 35.0f;          // 350 mm (laser phase)
constexpr float kHeightMinCm = 5.0f;
constexpr float kHeightMaxCm = 80.0f;
constexpr float kHeightRateMaxCmPerFrame = 8.0f;
constexpr uint32_t kDetFreshMs = 250;

// --- Visual attitude (ENABLED) ---
// Image: +x right, +y down (200×148 sample). Errors: ex=green_x−DesX, ey=green_y−DesY.
// RC override AETR → ArduPilot STABILIZE (not a second attitude controller).
// PWM map: cmd_deg / kRcStickAngleMaxDeg → ±500 µs about 1500 (ArduCopter default
// ANGLE_MAX is typically 30° — match FC param before props-on).
//
// Axis signs are CONFIGURABLE for controlled bench verification. Source code does
// not encode the physical camera-to-body mount, so signs default to +1 and must be
// confirmed (or flipped to −1) during props-off / tethered testing:
//   kAxisSignRollFromEx:  +1 → +ex (target right of aim) produces +roll cmd
//   kAxisSignPitchFromEy: +1 → +ey (target below aim) produces +pitch cmd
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

// Throttle values are 0.1% RC-stick units. Bound the initial climb/learned
// hover command so a missed liftoff cue cannot keep ramping toward full stick.
constexpr uint16_t kLiftoffThrMaxPct = 700;       // 70.0% throttle-stick ceiling
constexpr uint16_t kHeightThrMaxPct = 700;      // same 70.0% throttle-stick ceiling after laser engage
// Smooth bounded pre-liftoff ramp (initial idle at thr_pct=0 / 1100 µs unchanged):
//   +kLiftoffThrRampStep every kLiftoffThrRampPeriodMs → 4.0 % stick / s.
constexpr uint16_t kLiftoffThrRampStep = 4;     // +0.4% stick per ramp event
constexpr uint32_t kLiftoffThrRampPeriodMs = 100;
constexpr uint16_t kLiftoffThrMinDetectPct = 50; // ≥5.0% before IMU liftoff scoring
constexpr uint32_t kLiftoffCapConfirmMs = 1500; // abort if lift remains unconfirmed at cap

/*
 * C2 — Liftoff + initial ~25 cm ascent (NO laser / NO green / NO VFR/baro):
 *
 * Vibration alone MUST NEVER declare liftoff (ground spool routinely >80 mG HP).
 *
 * While thr_pct >= kLiftoffThrMinDetectPct, evaluate each 20 Hz tick (IMU only):
 *   primary:   leaky gravity-compensated vz_est > kImuVzLiftMps (0.18 m/s)
 *   secondary: | |az|-1000 mG | > kLiftoffAzDeltaMg (180) — vib never sole cue
 * Require primary AND secondary for the same tick ("score").
 * Require kLiftoffConfirmTicks (12 ≈ 600 ms) consecutive scoring ticks.
 *
 * If EXTENDED_SYS_STATE is fresh and landed_state == ON_GROUND → do not advance
 * the confirm counter (FC still believes on ground). IN_AIR/TAKEOFF may help
 * but is never required (may lag).
 *
 * After liftoff confirm: continue extremely slow climb while integrating a
 * SHORT-HORIZON relative height from IMU vz (from liftoff). This is an estimate
 * only (accel bias / leaky integrator — NOT measured/guaranteed AGL). Cue toward
 * ≈25 cm; then HOVER_SETTLE (IMU |vz| quiet) → EXPOSURE 5 s (still no laser/green).
 * LIMITATION: ~25 cm is a short-horizon estimate cue, not a verified AGL; settle
 * uses IMU vz quiet only (drifts) — bounded thr + timeouts remain the safety net.
 * Required IMU/attitude stale → CONTROLLED_LANDING. Ambiguous / timeout:
 * kLiftoffMaxMs without reaching settle → CONTROLLED_LANDING.
 * Exposure timer starts ONLY after hover is learned; thr held at hover (NOT zero).
 */
constexpr uint32_t kLiftoffMaxMs = 90000;       // allow very slow ramp to reach detect
constexpr uint32_t kLiftoffConfirmTicks = 12;
constexpr float kLiftoffAzDeltaMg = 180.0f;
constexpr float kImuVzLeak = 0.90f;
constexpr float kImuVzLiftMps = 0.18f;
constexpr float kRelHMaxCm = 45.0f;             // clamp absurd relative-height drift
constexpr float kRapidUpAccelMps2 = 5.0f;        // ~0.5 g net upward acceleration
constexpr uint32_t kRapidUpAccelPersistMs = 150;
constexpr float kUpAccelFilterAlpha = 0.25f;     // attenuate vibration spikes

// Hover settle: learn thr when short-horizon IMU |vz| is quiet (no VFR/baro/AGL).
constexpr uint32_t kHoverSettleMaxMs = 5000;
constexpr uint32_t kHoverStableMs = 750;        // consecutive IMU |vz| quiet
constexpr float kHoverVzStableMps = 0.12f;      // |imu_vz_est| quiet threshold

constexpr uint32_t kExposureWaitMs = 5000;      // 5 s exposure hold (no laser/green)
constexpr uint32_t kSensorAcquireMs = 5000;
constexpr uint32_t kGreenRecoverMs = 20000;
constexpr uint32_t kGreenReliableFrames = 5;
constexpr uint32_t kGreenMissFrames = 5;        // H5: exit ACTIVE only after N misses
constexpr uint32_t kLaserReliableFrames = 5;

// Absolute attitude / rate limits plus drift vs recorded start origin.
constexpr float kAttLimitDeg = 18.0f;
constexpr float kAttErrorLimitDeg = 12.0f;
constexpr float kOriginAttDriftDeg = 15.0f;     // sustained R/P vs start attitude ref
constexpr float kOriginYawDriftDeg = 40.0f;
constexpr uint32_t kOriginDriftPersistMs = 400;
constexpr float kRateLimitRadS = 1.8f;
constexpr uint32_t kInstabilityPersistMs = 300;
constexpr uint32_t kSatPersistMs = 500;
// ATTITUDE has no reception last_ms in fc_mavlink; verify freshness via
// advancing FC time_boot_ms. Reject unchanged samples older than this window.
constexpr uint32_t kAttFreshMs = 500;
constexpr uint32_t kRequiredTelemPersistMs = 500; // sustained missing IMU → land
constexpr uint32_t kModeRequestPeriodMs = 500;
constexpr uint32_t kModeConfirmTimeoutMs = 3000;
constexpr uint32_t kModeRecoveryTimeoutMs = 1500;
/*
 * STABILIZE RC semantics (ArduCopter): RC1=roll, RC2=pitch are lean-angle sticks;
 * neutral (1500) = level attitude request (FC attitude stabilize only — NOT
 * world XY hold). +roll stick → right, +pitch stick → forward (VERIFY on bench —
 * mount/frame may require kAxisSign* flip). Visual PID maps image error → small
 * bounded lean cmds for relative object tracking, NOT world-position setpoints.
 */

// MAV_SYS_STATUS_SENSOR bits we care about for attitude health (H2).
// Ignore GPS / flow / vision / terrain / etc.
constexpr uint32_t kSysHealthWatchMask =
    (1u << 0) |   // 3D_GYRO
    (1u << 1) |   // 3D_ACCEL
    (1u << 10) |  // ANGULAR_RATE_CONTROL
    (1u << 11) |  // ATTITUDE_STABILIZATION
    (1u << 19);   // AHRS
// Landing if (enabled & watch & ~health) nonzero for persist time.

constexpr uint16_t kLandThrStepPerTick = 4;
constexpr float kLandHeightNearCm = 6.0f;
constexpr uint32_t kTouchdownHoldMs = 800;
constexpr uint32_t kLandedStatePersistMs = 500; // H3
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
    bool session_active;
    bool emergency_latched;
    bool link_loss_latched;
    bool streaming;
    bool imu_liftoff;
    bool visual_axis_warning_logged;
    bool hover_settling;

    uint16_t roll_pwm;
    uint16_t pitch_pwm;
    uint16_t yaw_pwm;
    uint16_t thr_pct;

    float hover_thr_pct;
    float height_filt_cm;
    bool height_filt_valid;
    float last_height_cm;

    float err_x_f;
    float err_y_f;
    float roll_cmd_deg;
    float pitch_cmd_deg;

    float imu_vz_est;
    float imu_up_accel_lp;
    bool imu_up_accel_lp_init;
    float ax_lp, ay_lp, az_lp;
    bool accel_lp_init;

    // Attitude reference recorded at Start (STABILIZE — no world XY origin).
    bool origin_att_valid;
    float origin_roll_deg;
    float origin_pitch_deg;
    float origin_yaw_deg;
    uint32_t origin_drift_ms;

    // ATTITUDE freshness watch: FC time_boot_ms must advance (reject stale repeats).
    bool att_watch_init;
    uint32_t att_boot_ms;
    uint32_t att_change_wall_ms;
    uint32_t imu_stale_ms;

    // Short-horizon relative height from liftoff (IMU vz∫dt). Estimate only.
    bool rel_h_active;
    float rel_h_cm;

    uint32_t state_enter_ms;
    uint32_t mode_confirm_start_ms;
    uint32_t mode_request_ms;
    uint32_t mode_lost_ms;
    uint32_t liftoff_detect_ms;
    uint32_t liftoff_ramp_ms;       // last thr ramp event during IMU ascent
    uint32_t liftoff_cap_ms;
    uint32_t rapid_up_accel_ms;
    uint32_t exposure_start_ms;
    uint32_t instability_ms;
    uint32_t sat_ms;
    uint32_t touchdown_ms;
    uint32_t on_ground_ms;
    uint32_t green_ok_streak;
    uint32_t green_miss_streak;
    uint32_t laser_ok_streak;
    uint32_t liftoff_score_streak;
    uint32_t hover_stable_ms;       // consecutive IMU |vz| quiet while settling
    bool hover_learned;
    uint32_t last_seen_frame_seq;
    uint32_t last_seen_frame_ms;
    uint32_t disarm_sent_ms;
    bool disarm_sent;
    uint32_t arm_sent_ms;
    bool arm_sent;

    Pid pid_roll;
    Pid pid_pitch;
    Pid pid_height;

    uint8_t landed_state;
    bool landed_state_valid;

    char status[96];
};

State g = {};
SemaphoreHandle_t g_mtx = nullptr;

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
    // Map commanded attitude degrees to RC stick using kRcStickAngleMaxDeg full-scale.
    const float frac = clampf(deg / kRcStickAngleMaxDeg, -1.0f, 1.0f);
    return clamp_u16((int)lroundf(1500.0f + frac * 500.0f), 1000, 2000);
}

void set_status(const char *msg)
{
    snprintf(g.status, sizeof(g.status), "%s", msg ? msg : "");
}

bool fc_mode_is_stabilize(const fc_command_status_t &st)
{
    return st.fc_connected && strcmp(st.flight_mode, "STABILIZE") == 0;
}

void request_stabilize_if_due(uint32_t t_ms)
{
    if (!g.mode_request_ms ||
        (uint32_t)(t_ms - g.mode_request_ms) >= kModeRequestPeriodMs) {
        (void)fc_mavlink_set_mode_stabilize();
        g.mode_request_ms = t_ms;
    }
}

void log_transition(auto_flight_state_t from, auto_flight_state_t to, const char *why)
{
    ESP_LOGW(TAG, "STATE %s -> %s (%s) thr=%u R/P=%u/%u h=%.1f",
             auto_flight_state_name(from), auto_flight_state_name(to),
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

void enter_state(auto_flight_state_t next, const char *why)
{
    const auto_flight_state_t prev = g.state;
    if (prev == next) return;
    g.state = next;
    g.state_enter_ms = now_ms();
    log_transition(prev, next, why);
    set_status(why ? why : auto_flight_state_name(next));

    if (next == AUTO_STATE_GENTLE_LIFTOFF_IMU) {
        g.imu_liftoff = false;
        g.hover_settling = false;
        g.hover_learned = false;
        g.hover_stable_ms = 0;
        g.imu_vz_est = 0;
        g.accel_lp_init = false;
        g.liftoff_detect_ms = 0;
        g.liftoff_ramp_ms = now_ms();
        g.liftoff_score_streak = 0;
        g.rel_h_active = false;
        g.rel_h_cm = 0;
        g.imu_stale_ms = 0;
        g.liftoff_cap_ms = 0;
        g.rapid_up_accel_ms = 0;
        g.imu_up_accel_lp_init = false;
    }
    if (next == AUTO_STATE_HOVER_SETTLE) {
        g.hover_settling = true;
        g.hover_learned = false;
        g.hover_stable_ms = 0;
        g.hover_thr_pct = 0; // not learned yet — thr held at freeze value
    }
    if (next == AUTO_STATE_EXPOSURE_WAIT_5S) {
        g.exposure_start_ms = now_ms();
        g.hover_settling = false;
        if (!g.hover_learned && g.hover_thr_pct < 1.0f) {
            // Should not happen if HOVER_SETTLE completed; refuse to invent a value.
            ESP_LOGE(TAG, "EXPOSURE entered without learned hover — landing");
        }
    }
    if (next == AUTO_STATE_ACTIVE_VISUAL_TRACKING) {
        pid_reset(&g.pid_roll);
        pid_reset(&g.pid_pitch);
        g.err_x_f = 0;
        g.err_y_f = 0;
    }
    if (next == AUTO_STATE_TARGET_RECOVERY_20S ||
        next == AUTO_STATE_CONTROLLED_LANDING) {
        pid_reset(&g.pid_roll);
        pid_reset(&g.pid_pitch);
        neutral_attitude();
    }
    if (next == AUTO_STATE_CONTROLLED_LANDING) {
        g.touchdown_ms = 0;
        g.on_ground_ms = 0;
        g.disarm_sent = false;
        g.disarm_sent_ms = 0;
    }
    if (next == AUTO_STATE_IDLE || next == AUTO_STATE_DISARMED ||
        next == AUTO_STATE_EMERGENCY_STOP || next == AUTO_STATE_LINK_LOSS_ABORT) {
        clear_control_outputs();
    }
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
        // M1: invalidate so PID cannot reuse a stale filter.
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

// H1: anti-windup against actual command ceiling kHeightThrMaxPct.
float height_pid_thr(float dt, bool enable)
{
    if (!enable || !g.height_filt_valid) {
        pid_reset(&g.pid_height);
        return g.hover_thr_pct > 1.0f ? g.hover_thr_pct : (float)g.thr_pct;
    }
    const float e = kHeightDesCm - g.height_filt_cm; // below target → +e → +thr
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
    // Direct green tracker → bounded STABILIZE lean sticks (neutral = level).
    // Verify kAxisSign* on bench. Relative visual tracking — not world-pos hold.
    // Uses existing green_x/green_y error only — no movement-progress layer.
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
    // Rate-limit commanded attitude changes (bounded PID corrections).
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

// Fresh ATTITUDE only: fc_mavlink_get_attitude does not age out samples.
// Arm on first sighting, then require time_boot_ms to advance (proves a new
// message). Reject unchanged samples older than kAttFreshMs.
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
        return false; // do not treat the first cached sample as proven-fresh
    }
    if (att.time_boot_ms != g.att_boot_ms) {
        g.att_boot_ms = att.time_boot_ms;
        g.att_change_wall_ms = t;
        *out = att;
        return true;
    }
    if ((t - g.att_change_wall_ms) > kAttFreshMs) {
        return false; // repeated old sample
    }
    *out = att;
    return true;
}

bool update_imu_liftoff_cues(float dt, float *az_delta_mg, float *vib_mg,
                             float *up_accel_mps2)
{
    *az_delta_mg = 0;
    *vib_mg = 0;
    *up_accel_mps2 = 0;
    fc_mav_scaled_imu_t imu = {};
    if (!fc_mavlink_get_scaled_imu(&imu)) {
        return false;
    }
    const float ax = (float)imu.xacc_mG;
    const float ay = (float)imu.yacc_mG;
    const float az = (float)imu.zacc_mG;
    if (!g.accel_lp_init) {
        g.ax_lp = ax;
        g.ay_lp = ay;
        g.az_lp = az;
        g.accel_lp_init = true;
    } else {
        g.ax_lp = 0.9f * g.ax_lp + 0.1f * ax;
        g.ay_lp = 0.9f * g.ay_lp + 0.1f * ay;
        g.az_lp = 0.9f * g.az_lp + 0.1f * az;
    }
    const float hx = ax - g.ax_lp;
    const float hy = ay - g.ay_lp;
    const float hz = az - g.az_lp;
    *vib_mg = sqrtf(hx * hx + hy * hy + hz * hz);
    *az_delta_mg = fabsf(fabsf(az) - 1000.0f);

    fc_mav_attitude_t att = {};
    float a_up_mps2 = 0;
    if (get_fresh_attitude(&att)) {
        const float ax_mps2 = ax * 0.00980665f;
        const float ay_mps2 = ay * 0.00980665f;
        const float az_mps2 = az * 0.00980665f;
        const float cr = cosf(att.roll_rad);
        const float sr = sinf(att.roll_rad);
        const float cp = cosf(att.pitch_rad);
        const float sp = sinf(att.pitch_rad);
        const float f_down = (-sp) * ax_mps2 + (sr * cp) * ay_mps2 + (cr * cp) * az_mps2;
        // SCALED_IMU is specific force: at rest its vector opposes gravity,
        // so the level NED-down projection is about -g. Inertial acceleration
        // is specific force plus gravity; upward is the negative NED-down axis.
        a_up_mps2 = -(f_down + 9.80665f);
    } else {
        // No fresh attitude — body-z only; still valid for short-horizon vz cue.
        a_up_mps2 = -((az * 0.00980665f) + 9.80665f);
    }
    if (!g.imu_up_accel_lp_init) {
        g.imu_up_accel_lp = a_up_mps2;
        g.imu_up_accel_lp_init = true;
    } else {
        g.imu_up_accel_lp +=
            kUpAccelFilterAlpha * (a_up_mps2 - g.imu_up_accel_lp);
    }
    *up_accel_mps2 = g.imu_up_accel_lp;
    g.imu_vz_est = kImuVzLeak * g.imu_vz_est + a_up_mps2 * dt;
    g.imu_vz_est = clampf(g.imu_vz_est, -1.0f, 1.5f);
    return true;
}

void update_initial_height_estimate(float dt, bool have_imu)
{
    if (!g.imu_liftoff || !g.rel_h_active || !have_imu) return;
    g.rel_h_cm += g.imu_vz_est * dt * 100.0f;
    g.rel_h_cm = clampf(g.rel_h_cm, 0.0f, kRelHMaxCm);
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
    g.mode_confirm_start_ms = 0;
    g.mode_request_ms = 0;
    g.mode_lost_ms = 0;
    ESP_LOGW(TAG,
             "Attitude baseline R/P/Y=%.1f/%.1f/%.1f (STABILIZE — no XY origin)",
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

bool check_instability(bool visual_on)
{
    fc_mav_attitude_t att = {};
    if (!get_fresh_attitude(&att)) {
        // Stale/missing/repeated attitude during flight → fail safe after persist.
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
    // Attitude drift vs recorded start attitude reference (not world XY).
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

    // H2: only gyro/accel/attitude/AHRS bits — not GPS etc.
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

// M2: freeze if no new seq for >600 ms, or no summary / age >1000 ms.
bool camera_frozen(bool have_det, uint32_t age_ms, uint32_t seq, uint32_t t_ms)
{
    if (!have_det) return true;
    if (age_ms > 1000) return true;
    if (seq != g.last_seen_frame_seq) {
        g.last_seen_frame_seq = seq;
        g.last_seen_frame_ms = t_ms;
        return false;
    }
    // Same seq as last accepted frame — stale if held too long.
    return (t_ms - g.last_seen_frame_ms) > 600u;
}

// H3: ON_GROUND alone is insufficient.
bool touchdown_confirmed(bool laser_ok, float h_cm)
{
    const uint32_t t = now_ms();
    const bool thr_low = g.thr_pct <= 5;
    const bool h_low = laser_ok && h_cm <= kLandHeightNearCm;
    // If laser missing, do not invent height — require AP landed_state path.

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

    // Path A: persistent ON_GROUND + thr low (+ height if laser trusted).
    if (on_ground_persist && thr_low && att_level) {
        if (laser_ok && !h_low) {
            // Still reading high AGL — do not trust ON_GROUND alone.
        } else {
            if (!g.touchdown_ms) g.touchdown_ms = t;
            if ((t - g.touchdown_ms) >= kTouchdownHoldMs) return true;
            return false;
        }
    }

    // Path B: no/unreliable landed_state — thr + laser low + level + persist.
    if (thr_low && h_low && att_level) {
        if (!g.touchdown_ms) g.touchdown_ms = t;
        return (t - g.touchdown_ms) >= kTouchdownHoldMs;
    }

    g.touchdown_ms = 0;
    return false;
}

void request_auto_telemetry()
{
    (void)fc_mavlink_request_attitude(100000);
    (void)fc_mavlink_request_scaled_imu(50000);
    (void)fc_mavlink_request_extended_sys_state(200000);
    (void)fc_mavlink_request_sys_status(500000);
    (void)fc_mavlink_request_servo_output_raw(100000);
}

} // namespace

extern "C" const char *auto_flight_state_name(auto_flight_state_t s)
{
    switch (s) {
        case AUTO_STATE_IDLE: return "IDLE";
        case AUTO_STATE_PREFLIGHT: return "PREFLIGHT";
        case AUTO_STATE_ARMING: return "ARMING";
        case AUTO_STATE_GENTLE_LIFTOFF_IMU: return "GENTLE_LIFTOFF_IMU";
        case AUTO_STATE_HOVER_SETTLE: return "HOVER_SETTLE";
        case AUTO_STATE_EXPOSURE_WAIT_5S: return "EXPOSURE_WAIT_5S";
        case AUTO_STATE_SENSOR_ACQUISITION: return "SENSOR_ACQUISITION";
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

extern "C" void auto_flight_init(void)
{
    if (!g_mtx) {
        g_mtx = xSemaphoreCreateMutex();
    }
    memset(&g, 0, sizeof(g));
    g.state = AUTO_STATE_IDLE;
    g.roll_pwm = FC_RC_PWM_TRIM;
    g.pitch_pwm = FC_RC_PWM_TRIM;
    g.yaw_pwm = FC_RC_PWM_TRIM;
    g.pid_roll = {kVisKp, kVisKi, kVisKd, 0, 0, kVisILimit, false};
    g.pid_pitch = {kVisKp, kVisKi, kVisKd, 0, 0, kVisILimit, false};
    g.pid_height = {kHKp, kHKi, kHKd, 0, 0, kHILimit, false};
    set_status("AUTO idle");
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
    out->session_active = g.session_active;
    out->emergency_latched = g.emergency_latched;
    out->link_loss_latched = g.link_loss_latched;
    out->visual_enabled = kEnableVisualCorrections &&
                          (g.state == AUTO_STATE_ACTIVE_VISUAL_TRACKING);
    out->laser_trusted = g.laser_ok_streak >= kLaserReliableFrames;
    out->green_trusted = g.green_ok_streak >= kGreenReliableFrames;
    out->imu_liftoff_detected = g.imu_liftoff;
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
    out->climb_est_m_s = g.imu_vz_est;
    snprintf(out->status, sizeof(out->status), "%s", g.status);
    unlock();
}

extern "C" void auto_flight_on_link_lost(void)
{
    // C3: called from mark_link_lost. Do NOT disarm. Do NOT block on MAVLink.
    if (!lock_ms(50)) {
        // Best-effort without lock if contended with E-Stop.
        g.link_loss_latched = true;
        g.session_active = false;
        g.streaming = false;
        g.thr_pct = 0;
        g.state = AUTO_STATE_LINK_LOSS_ABORT;
        return;
    }
    if (!g.session_active && g.state != AUTO_STATE_LANDING_UNCONFIRMED &&
        g.state != AUTO_STATE_CONTROLLED_LANDING &&
        g.state != AUTO_STATE_GENTLE_LIFTOFF_IMU &&
        g.state != AUTO_STATE_HOVER_SETTLE &&
        g.state != AUTO_STATE_EXPOSURE_WAIT_5S &&
        g.state != AUTO_STATE_SENSOR_ACQUISITION &&
        g.state != AUTO_STATE_ACTIVE_VISUAL_TRACKING &&
        g.state != AUTO_STATE_TARGET_RECOVERY_20S &&
        g.state != AUTO_STATE_ARMING &&
        g.state != AUTO_STATE_PREFLIGHT) {
        unlock();
        return;
    }
    ESP_LOGE(TAG, "LINK LOSS during AUTO — abort session (no ESP disarm; no resume)");
    g.link_loss_latched = true;
    g.session_active = false;
    clear_control_outputs();
    enter_state(AUTO_STATE_LINK_LOSS_ABORT,
                "Link lost — AUTO aborted; clear latch + Start to retry");
    unlock();
}

extern "C" bool auto_flight_clear_emergency_latch(char *err, size_t err_len)
{
    if (!lock_ms(100)) {
        if (err && err_len) snprintf(err, err_len, "lock busy");
        return false;
    }
    if (!g.emergency_latched && !g.link_loss_latched) {
        unlock();
        if (err && err_len) snprintf(err, err_len, "No safety latch set");
        return false;
    }
    if (g.session_active) {
        unlock();
        if (err && err_len) snprintf(err, err_len, "Stop session before clearing latch");
        return false;
    }
    g.emergency_latched = false;
    g.link_loss_latched = false;
    enter_state(AUTO_STATE_IDLE, "Safety latch cleared");
    unlock();
    return true;
}

extern "C" bool auto_flight_start(char *err, size_t err_len)
{
    if (!lock_ms(200)) {
        if (err && err_len) snprintf(err, err_len, "lock busy");
        return false;
    }
    if (g.emergency_latched || g.link_loss_latched) {
        unlock();
        if (err && err_len) {
            snprintf(err, err_len, "Safety latched — clear latch before restart");
        }
        return false;
    }
    if (g.session_active) {
        unlock();
        if (err && err_len) snprintf(err, err_len, "AUTO already active");
        return false;
    }
    unlock();

    fc_command_status_t st = {};
    fc_command_centre_get_status(&st);
    if (!st.fc_connected) {
        if (err && err_len) snprintf(err, err_len, "FC offline");
        return false;
    }
    if (st.flight_enabled) {
        if (err && err_len) snprintf(err, err_len, "Revoke manual flight first");
        return false;
    }
    if (st.motor_test_enabled) {
        if (err && err_len) snprintf(err, err_len, "Revoke motor test first");
        return false;
    }

    if (!fc_command_centre_set_auto(true)) {
        if (err && err_len) snprintf(err, err_len, "Could not claim AUTO RC session");
        return false;
    }

    if (!lock_ms(200)) {
        (void)fc_command_centre_set_auto(false);
        if (err && err_len) snprintf(err, err_len, "lock busy after claim");
        return false;
    }
    g.session_active = true;
    g.streaming = true;
    g.thr_pct = 0;
    neutral_attitude();
    g.hover_thr_pct = 0;
    g.hover_learned = false;
    g.hover_stable_ms = 0;
    g.height_filt_valid = false;
    g.green_ok_streak = 0;
    g.green_miss_streak = 0;
    g.laser_ok_streak = 0;
    g.imu_liftoff = false;
    g.hover_settling = false;
    g.arm_sent = false;
    g.disarm_sent = false;
    g.liftoff_score_streak = 0;
    g.last_seen_frame_seq = 0;
    g.last_seen_frame_ms = 0;
    g.rel_h_active = false;
    g.rel_h_cm = 0;
    g.origin_drift_ms = 0;
    g.origin_att_valid = false;
    g.att_watch_init = false;
    g.att_boot_ms = 0;
    g.att_change_wall_ms = 0;
    g.imu_stale_ms = 0;
    g.liftoff_cap_ms = 0;
    g.rapid_up_accel_ms = 0;
    g.imu_up_accel_lp = 0.0f;
    g.imu_up_accel_lp_init = false;
    pid_reset(&g.pid_roll);
    pid_reset(&g.pid_pitch);
    pid_reset(&g.pid_height);
    request_auto_telemetry();
    // Capture attitude baseline at Start; PREFLIGHT retries if attitude stale.
    (void)capture_attitude_baseline();
    enter_state(AUTO_STATE_PREFLIGHT,
                g.origin_att_valid
                    ? "Start — attitude baseline OK (STABILIZE, no GPS/XY hold)"
                    : "Start — waiting fresh attitude baseline");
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
        if (err && err_len) snprintf(err, err_len, "AUTO not active");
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
    // H4: latch under lock quickly; do slow MAVLink outside the lock.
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
        return; // skip one 20 Hz tick rather than block the service loop
    }

    // Non-producing terminal / latch states.
    if (g.emergency_latched && g.state == AUTO_STATE_EMERGENCY_STOP) {
        clear_control_outputs();
        unlock();
        return;
    }
    if (g.link_loss_latched && g.state == AUTO_STATE_LINK_LOSS_ABORT) {
        clear_control_outputs();
        unlock();
        return;
    }
    if (!g.session_active && g.state != AUTO_STATE_LANDING_UNCONFIRMED) {
        unlock();
        return;
    }

    const float dt = 0.05f;
    camera_detection_summary_t det = {};
    uint32_t age_ms = 0;
    uint32_t seq = 0;
    const bool have_det = custom_detection_get_last_summary(&det, &age_ms, &seq);

    float h_cm = 0;
    const bool laser_ok =
        have_det && laser_measurement_trusted(det, age_ms, &h_cm);
    const bool laser_allowed =
        g.state == AUTO_STATE_SENSOR_ACQUISITION ||
        g.state == AUTO_STATE_ACTIVE_VISUAL_TRACKING ||
        g.state == AUTO_STATE_TARGET_RECOVERY_20S ||
        g.state == AUTO_STATE_CONTROLLED_LANDING ||
        g.state == AUTO_STATE_LANDING_UNCONFIRMED;

    if (laser_allowed) {
        if (laser_ok) {
            update_height_filter(true, h_cm);
            g.laser_ok_streak++;
        } else {
            update_height_filter(false, 0); // M1
            g.laser_ok_streak = 0;
        }
    }

    const bool green_ok = have_det && green_measurement_trusted(det, age_ms);
    if (green_ok) {
        g.green_ok_streak++;
        g.green_miss_streak = 0;
    } else {
        g.green_ok_streak = 0;
        g.green_miss_streak++;
    }

    const bool visual_active =
        (g.state == AUTO_STATE_ACTIVE_VISUAL_TRACKING) &&
        kEnableVisualCorrections;

    if (g.session_active &&
        g.state >= AUTO_STATE_GENTLE_LIFTOFF_IMU &&
        g.state <= AUTO_STATE_TARGET_RECOVERY_20S) {
        if (camera_frozen(have_det, age_ms, seq, t_ms)) {
            enter_state(AUTO_STATE_CONTROLLED_LANDING, "Camera freeze");
        } else if (check_instability(visual_active)) {
            enter_state(AUTO_STATE_CONTROLLED_LANDING, "Instability");
        }
    }

    // During flight, keep the FC in its attitude-stabilizing mode. If the mode
    // changes, pause attitude/vision setpoints, request STABILIZE, and let the
    // existing controlled-landing path take over if the FC does not confirm it.
    bool hold_for_mode_recovery = false;
    if (g.session_active &&
        g.state >= AUTO_STATE_GENTLE_LIFTOFF_IMU &&
        g.state <= AUTO_STATE_CONTROLLED_LANDING) {
        fc_command_status_t st = {};
        unlock();
        fc_command_centre_get_status(&st);
        if (!lock_ms(30)) return;
        if (!g.session_active) {
            unlock();
            return;
        }

        if (fc_mode_is_stabilize(st)) {
            g.mode_lost_ms = 0;
            g.mode_request_ms = 0;
        } else {
            if (!g.mode_lost_ms) g.mode_lost_ms = t_ms;
            set_status("FC left STABILIZE — requesting mode recovery");
            request_stabilize_if_due(t_ms);
            const bool recovery_expired =
                (uint32_t)(t_ms - g.mode_lost_ms) >= kModeRecoveryTimeoutMs;
            if (recovery_expired &&
                g.state != AUTO_STATE_CONTROLLED_LANDING) {
                enter_state(AUTO_STATE_CONTROLLED_LANDING,
                            "STABILIZE not restored — controlled landing");
            }
            hold_for_mode_recovery =
                g.state != AUTO_STATE_CONTROLLED_LANDING;
            if (hold_for_mode_recovery) neutral_attitude();
        }
    }
    if (hold_for_mode_recovery) {
        // Keep the current collective while mode recovery is attempted; do not
        // advance the climb, visual PID, or height controller without STABILIZE.
        unlock();
        return;
    }

    // Read/transform IMU once per active flight tick. Upward acceleration is
    // the overshoot safety trigger; the relative-height estimates below remain
    // target cues only and do not impose a height ceiling.
    float az_d = 0.0f;
    float vib = 0.0f;
    float up_accel_mps2 = 0.0f;
    bool have_imu = false;
    if (g.state >= AUTO_STATE_GENTLE_LIFTOFF_IMU &&
        g.state <= AUTO_STATE_TARGET_RECOVERY_20S) {
        have_imu = update_imu_liftoff_cues(dt, &az_d, &vib,
                                            &up_accel_mps2);
        if (have_imu && up_accel_mps2 >= kRapidUpAccelMps2) {
            if (!g.rapid_up_accel_ms) g.rapid_up_accel_ms = t_ms;
            if ((uint32_t)(t_ms - g.rapid_up_accel_ms) >=
                kRapidUpAccelPersistMs) {
                ESP_LOGE(TAG,
                         "Rapid upward acceleration %.2f m/s^2 persists — controlled landing",
                         (double)up_accel_mps2);
                enter_state(AUTO_STATE_CONTROLLED_LANDING,
                            "Rapid upward acceleration — controlled landing");
            }
        } else {
            g.rapid_up_accel_ms = 0;
        }
    }

    switch (g.state) {
    case AUTO_STATE_PREFLIGHT: {
        g.streaming = true;
        g.thr_pct = 0;
        neutral_attitude();
        request_auto_telemetry();
        // GPS-free: require fresh attitude baseline only (no NED/EKF/LOITER).
        if (!g.origin_att_valid) {
            if (!capture_attitude_baseline()) {
                set_status("Waiting fresh attitude baseline");
                if ((t_ms - g.state_enter_ms) > 5000) {
                    enter_state(AUTO_STATE_IDLE,
                                "No fresh attitude — cannot start AUTO");
                    g.session_active = false;
                    g.streaming = false;
                    unlock();
                    (void)fc_command_centre_set_auto(false);
                    return;
                }
                break;
            }
        }
        fc_command_status_t st = {};
        unlock();
        fc_command_centre_get_status(&st);
        if (!lock_ms(30)) return;
        if (!g.session_active || g.state != AUTO_STATE_PREFLIGHT) break;

        if (fc_mode_is_stabilize(st)) {
            g.mode_confirm_start_ms = 0;
            g.mode_request_ms = 0;
            enter_state(AUTO_STATE_ARMING,
                        "FC confirmed STABILIZE — arming");
            break;
        }

        if (!g.mode_confirm_start_ms) g.mode_confirm_start_ms = t_ms;
        set_status("Waiting for FC STABILIZE confirmation");
        request_stabilize_if_due(t_ms);
        if ((uint32_t)(t_ms - g.mode_confirm_start_ms) >=
            kModeConfirmTimeoutMs) {
            ESP_LOGE(TAG, "STABILIZE was not confirmed before arming");
            g.session_active = false;
            g.streaming = false;
            g.thr_pct = 0;
            enter_state(AUTO_STATE_IDLE,
                        "STABILIZE not confirmed — AUTO aborted, no arm");
            unlock();
            (void)fc_command_centre_set_auto(false);
            return;
        }
        break;
    }
    case AUTO_STATE_ARMING: {
        g.thr_pct = 0;
        neutral_attitude();

        fc_command_status_t st = {};
        unlock();
        fc_command_centre_get_status(&st);
        if (!lock_ms(30)) return;
        if (!g.session_active || g.state != AUTO_STATE_ARMING) break;

        if (!fc_mode_is_stabilize(st)) {
            if (!g.mode_confirm_start_ms) g.mode_confirm_start_ms = t_ms;
            set_status("Armed state blocked — waiting for STABILIZE");
            request_stabilize_if_due(t_ms);
            if ((uint32_t)(t_ms - g.mode_confirm_start_ms) >=
                kModeConfirmTimeoutMs) {
                const bool was_armed = st.fc_armed;
                g.session_active = false;
                g.streaming = false;
                g.thr_pct = 0;
                enter_state(AUTO_STATE_IDLE,
                            "STABILIZE not confirmed — AUTO aborted");
                unlock();
                if (was_armed) (void)fc_mavlink_disarm();
                (void)fc_command_centre_set_auto(false);
                return;
            }
            break;
        }
        g.mode_confirm_start_ms = 0;
        g.mode_request_ms = 0;

        if (!g.arm_sent) {
            if (!fc_mavlink_arm(true)) {
                if ((t_ms - g.state_enter_ms) > 4000) {
                    enter_state(AUTO_STATE_IDLE, "Arm send failed");
                    g.session_active = false;
                    g.streaming = false;
                    unlock();
                    (void)fc_command_centre_set_auto(false);
                    return;
                }
                break;
            }
            g.arm_sent = true;
            g.arm_sent_ms = t_ms;
            set_status("Arm command sent");
        }
        if (st.fc_armed && fc_mode_is_stabilize(st)) {
            // Both mode and arming are heartbeat-confirmed before throttle can rise.
            enter_state(AUTO_STATE_GENTLE_LIFTOFF_IMU,
                        "STABILIZE confirmed + armed — IMU climb est. ~25 cm");
        } else if ((t_ms - g.state_enter_ms) > 5000) {
            enter_state(AUTO_STATE_IDLE, "Arm timeout");
            g.session_active = false;
            g.streaming = false;
            unlock();
            (void)fc_command_centre_set_auto(false);
            return;
        }
        break;
    }
    case AUTO_STATE_GENTLE_LIFTOFF_IMU: {
        // Initial phase: ignore laser height and green X/Y for control.
        // Neutral R/P/Y — ArduPilot STABILIZE holds attitude; IMU guides ascent.
        neutral_attitude();

        if (!have_imu) {
            if (!g.imu_stale_ms) g.imu_stale_ms = t_ms;
            if ((t_ms - g.imu_stale_ms) >= kRequiredTelemPersistMs) {
                enter_state(AUTO_STATE_CONTROLLED_LANDING,
                            "IMU telemetry stale — landing");
                break;
            }
        } else {
            g.imu_stale_ms = 0;
        }

        // Short-horizon climb estimate after liftoff (IMU vz∫dt).
        // Estimate only — not measured/guaranteed AGL; laser unused until post-hold.
        // No VFR/baro/GPS height substitution.
        update_initial_height_estimate(dt, have_imu);
        const bool near_25cm_est =
            g.imu_liftoff &&
            g.rel_h_cm >= (kInitialHoverCm - kInitialHoverTolCm);

        // Extremely slow bounded ramp until ~25 cm estimate cue, then freeze thr.
        if (!near_25cm_est && g.thr_pct < kLiftoffThrMaxPct &&
            (t_ms - g.liftoff_ramp_ms) >= kLiftoffThrRampPeriodMs) {
            g.liftoff_ramp_ms = t_ms;
            g.thr_pct = (uint16_t)(g.thr_pct + kLiftoffThrRampStep);
            if (g.thr_pct > kLiftoffThrMaxPct) g.thr_pct = kLiftoffThrMaxPct;
        }

        if (g.thr_pct >= kLiftoffThrMaxPct && !g.imu_liftoff) {
            if (!g.liftoff_cap_ms) g.liftoff_cap_ms = t_ms;
            if ((uint32_t)(t_ms - g.liftoff_cap_ms) >=
                kLiftoffCapConfirmMs) {
                enter_state(AUTO_STATE_CONTROLLED_LANDING,
                            "Throttle cap reached without liftoff — landing");
                break;
            }
        } else {
            g.liftoff_cap_ms = 0;
        }

        if (!g.imu_liftoff) {
            // C2: vibration is logged only — never sufficient for liftoff.
            // Secondary cue is IMU az delta only (no VFR climb).
            const bool thr_ready = g.thr_pct >= kLiftoffThrMinDetectPct;
            const bool primary = have_imu && (g.imu_vz_est > kImuVzLiftMps);
            const bool secondary = have_imu && (az_d > kLiftoffAzDeltaMg);
            bool score = thr_ready && primary && secondary;

            fc_mav_extended_sys_state_t ext = {};
            if (fc_mavlink_get_extended_sys_state(&ext)) {
                if (ext.landed_state == MAV_LANDED_STATE_ON_GROUND) {
                    score = false; // still reported on ground — do not confirm
                }
            }

            if (score) {
                g.liftoff_score_streak++;
            } else {
                g.liftoff_score_streak = 0;
            }

            if (g.liftoff_score_streak >= kLiftoffConfirmTicks) {
                g.imu_liftoff = true;
                g.liftoff_detect_ms = t_ms;
                g.rel_h_active = true;
                g.rel_h_cm = 0;
                ESP_LOGW(TAG,
                         "Liftoff CONFIRMED thr=%u vz=%.2f az_d=%.0f "
                         "vib=%.0f(ignored_alone) → IMU est. climb toward %.0f cm",
                         (unsigned)g.thr_pct,
                         (double)g.imu_vz_est, (double)az_d,
                         (double)vib, (double)kInitialHoverCm);
                set_status("Liftoff — slow IMU climb est. toward ~25 cm");
            }
        } else {
            // Continue slow climb until short-horizon estimate ~25 cm + IMU |vz| quiet.
            // Do not use laser/green/VFR here. Estimate is not guaranteed AGL.
            const bool imu_vz_quiet = have_imu &&
                                     fabsf(g.imu_vz_est) <= kHoverVzStableMps;
            if (near_25cm_est && imu_vz_quiet) {
                ESP_LOGW(TAG,
                         "Initial hover cue (IMU est) rel_h=%.1f cm thr=%u → HOVER_SETTLE",
                         (double)g.rel_h_cm, (unsigned)g.thr_pct);
                enter_state(AUTO_STATE_HOVER_SETTLE,
                            "IMU est. ~25 cm cue — settling (not measured AGL)");
                break;
            }
            set_status(near_25cm_est
                           ? "Near IMU est. ~25 cm — waiting IMU vz quiet"
                           : "IMU climb estimate toward ~25 cm");
        }

        if ((t_ms - g.state_enter_ms) > kLiftoffMaxMs) {
            enter_state(AUTO_STATE_CONTROLLED_LANDING,
                        g.imu_liftoff ? "Ascent estimate timeout — landing"
                                      : "Liftoff undetected timeout");
        }
        break;
    }
    case AUTO_STATE_HOVER_SETTLE: {
        // Hold thr + neutral R/P; no laser/green/VFR control.
        // Learn hover when short-horizon IMU |vz| stays quiet (estimate, not AGL).
        neutral_attitude();
        g.streaming = true;

        (void)az_d;
        (void)vib;
        if (!have_imu) {
            if (!g.imu_stale_ms) g.imu_stale_ms = t_ms;
            if ((t_ms - g.imu_stale_ms) >= kRequiredTelemPersistMs) {
                enter_state(AUTO_STATE_CONTROLLED_LANDING,
                            "IMU telemetry stale during settle — landing");
                break;
            }
            g.hover_stable_ms = 0;
            set_status("Hover settle — waiting fresh IMU");
        } else {
            g.imu_stale_ms = 0;
            // Keep integrating short-horizon estimate while settling (still not AGL).
            update_initial_height_estimate(dt, have_imu);
            const uint32_t dt_ms =
                (dt > 0.0f) ? (uint32_t)(dt * 1000.0f + 0.5f) : 50u;
            const bool imu_vz_quiet = fabsf(g.imu_vz_est) <= kHoverVzStableMps;
            if (imu_vz_quiet) {
                g.hover_stable_ms += dt_ms;
            } else {
                g.hover_stable_ms = 0;
            }
            set_status(imu_vz_quiet
                           ? "Hover settle (IMU est.) — vz quiet"
                           : "Hover settle — waiting IMU vz quiet");
        }

        if (have_imu && g.hover_stable_ms >= kHoverStableMs) {
            g.hover_thr_pct = clampf((float)g.thr_pct, 0.0f, (float)kLiftoffThrMaxPct);
            g.hover_learned = true;
            g.hover_settling = false;
            ESP_LOGW(TAG,
                     "Hover LEARNED thr=%u est_rel_h=%.1f cm imu_vz=%.3f stable_ms=%u",
                     (unsigned)g.thr_pct, (double)g.rel_h_cm, (double)g.imu_vz_est,
                     (unsigned)g.hover_stable_ms);
            enter_state(AUTO_STATE_EXPOSURE_WAIT_5S,
                        "Hover learned — exposure hold 5s (no laser/vision)");
            break;
        }

        if ((t_ms - g.state_enter_ms) > kHoverSettleMaxMs) {
            ESP_LOGE(TAG,
                     "Hover settle timeout (imu=%d stable_ms=%u) — landing",
                     (int)have_imu, (unsigned)g.hover_stable_ms);
            enter_state(AUTO_STATE_CONTROLLED_LANDING,
                        "Hover unsettled timeout — IMU vz not quiet");
        }
        break;
    }
    case AUTO_STATE_EXPOSURE_WAIT_5S: {
        // 5 s exposure hold: ignore laser and green X/Y for control.
        // Keep learned hover throttle steady (no VFR/baro AGL trim); the IMU
        // acceleration guard runs once before this state handler each tick.
        neutral_attitude();
        g.streaming = true;
        if (!g.hover_learned) {
            enter_state(AUTO_STATE_CONTROLLED_LANDING,
                        "Exposure without learned hover");
            break;
        }
        g.thr_pct =
            (uint16_t)clampf(g.hover_thr_pct, 0.0f, (float)kLiftoffThrMaxPct);
        (void)az_d;
        (void)vib;
        if (!have_imu) {
            if (!g.imu_stale_ms) g.imu_stale_ms = t_ms;
            if ((t_ms - g.imu_stale_ms) >= kRequiredTelemPersistMs) {
                enter_state(AUTO_STATE_CONTROLLED_LANDING,
                            "IMU telemetry stale during exposure — landing");
                break;
            }
        } else {
            g.imu_stale_ms = 0;
            update_initial_height_estimate(dt, true);
        }
        {
            const uint32_t elapsed = t_ms - g.exposure_start_ms;
            const uint32_t left =
                (elapsed < kExposureWaitMs) ? (kExposureWaitMs - elapsed) : 0;
            char buf[96];
            snprintf(buf, sizeof(buf),
                     "Exposure hold %u.%us left (no laser/vision control)",
                     (unsigned)(left / 1000u),
                     (unsigned)((left % 1000u) / 100u));
            set_status(buf);
        }
        if ((t_ms - g.exposure_start_ms) >= kExposureWaitMs) {
            g.rel_h_active = false; // laser height takes over after this
            enter_state(AUTO_STATE_SENSOR_ACQUISITION,
                        "Hold done — laser 350 mm + green centre track");
        }
        break;
    }
    case AUTO_STATE_SENSOR_ACQUISITION: {
        // Post-hold: engage trusted laser height + look for green (visual track).
        neutral_attitude();
        set_status("Acquiring trusted laser + green (relative track, STABILIZE)");
        if (laser_ok) {
            g.thr_pct = (uint16_t)clampf(height_pid_thr(dt, true), 0, kHeightThrMaxPct);
        } else {
            g.thr_pct = (uint16_t)clampf(g.hover_thr_pct, 0, kLiftoffThrMaxPct);
            pid_reset(&g.pid_height);
        }
        if (g.laser_ok_streak >= kLaserReliableFrames &&
            g.green_ok_streak >= kGreenReliableFrames) {
            enter_state(AUTO_STATE_ACTIVE_VISUAL_TRACKING,
                        "Laser+green OK — relative object-centre track (STABILIZE)");
        } else if ((t_ms - g.state_enter_ms) > kSensorAcquireMs) {
            if (g.laser_ok_streak >= kLaserReliableFrames) {
                enter_state(AUTO_STATE_TARGET_RECOVERY_20S,
                            "Laser OK, green missing — 20s recovery");
            } else {
                enter_state(AUTO_STATE_CONTROLLED_LANDING, "Laser acquisition failed");
            }
        }
        break;
    }
    case AUTO_STATE_ACTIVE_VISUAL_TRACKING: {
        // Relative visual tracking + laser height under STABILIZE (not world XY hold).
        set_status("Object-centre track + laser 350 mm (STABILIZE lean)");
        if (!laser_ok) {
            pid_reset(&g.pid_height);
            // hold thr — no increase; freshness already gated by laser_ok
        } else {
            g.thr_pct = (uint16_t)clampf(height_pid_thr(dt, true), 0, kHeightThrMaxPct);
            g.hover_thr_pct = 0.98f * g.hover_thr_pct + 0.02f * (float)g.thr_pct;
        }
        // H5: require consecutive misses before recovery.
        if (g.green_miss_streak >= kGreenMissFrames) {
            enter_state(AUTO_STATE_TARGET_RECOVERY_20S, "Green lost — recovery hold");
            break;
        }
        if (green_ok) {
            visual_pid_update((float)det.green_x - kDesX,
                              (float)det.green_y - kDesY, dt, true);
        } else {
            // Brief miss: neutralize visual sticks; keep height path above.
            pid_reset(&g.pid_roll);
            pid_reset(&g.pid_pitch);
            neutral_attitude();
        }
        break;
    }
    case AUTO_STATE_TARGET_RECOVERY_20S: {
        // Level/neutral sticks + trusted laser height under STABILIZE (no XY hold).
        // No visual R/P; no accel XY integration.
        neutral_attitude();
        {
            const uint32_t elapsed = t_ms - g.state_enter_ms;
            const uint32_t left =
                (elapsed < kGreenRecoverMs) ? (kGreenRecoverMs - elapsed) : 0;
            char buf[96];
            snprintf(buf, sizeof(buf),
                     "Green recovery %us — level+laser (track paused)",
                     (unsigned)((left + 999u) / 1000u));
            set_status(buf);
        }
        if (laser_ok) {
            g.thr_pct = (uint16_t)clampf(height_pid_thr(dt, true), 0, kHeightThrMaxPct);
        } else {
            // Laser stale/untrusted — hold thr, do not invent height.
            pid_reset(&g.pid_height);
        }
        if (g.green_ok_streak >= kGreenReliableFrames && laser_ok) {
            enter_state(AUTO_STATE_ACTIVE_VISUAL_TRACKING, "Green reacquired");
            break;
        }
        if ((t_ms - g.state_enter_ms) >= kGreenRecoverMs) {
            enter_state(AUTO_STATE_CONTROLLED_LANDING,
                        "Green recovery 20s timeout — landing");
        }
        break;
    }
    case AUTO_STATE_CONTROLLED_LANDING: {
        neutral_attitude();
        // M6: use trusted laser to shape descent; never increase thr; bounded step.
        if (laser_ok && g.height_filt_valid) {
            // Soft target thr decreases with height; always step toward it or lower.
            const float soft = clampf(g.height_filt_cm * 3.0f, 0.0f,
                                      (float)kHeightThrMaxPct);
            uint16_t want = (uint16_t)soft;
            if (g.thr_pct > want) {
                const uint16_t step = kLandThrStepPerTick;
                g.thr_pct = (g.thr_pct > want + step) ? (uint16_t)(g.thr_pct - step) : want;
            } else if (g.thr_pct > 0) {
                // Already at/below soft target — continue gentle reduce.
                if (g.thr_pct > kLandThrStepPerTick) {
                    g.thr_pct = (uint16_t)(g.thr_pct - kLandThrStepPerTick);
                } else {
                    g.thr_pct = 0;
                }
            }
        } else {
            if (g.thr_pct > kLandThrStepPerTick) {
                g.thr_pct = (uint16_t)(g.thr_pct - kLandThrStepPerTick);
            } else {
                g.thr_pct = 0;
            }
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
        // Use a fresh clock read: this state may have been entered earlier in
        // this same tick, after t_ms was sampled. Subtracting that older tick
        // from the newer state_enter_ms underflows uint32_t and expires at once.
        if ((uint32_t)(now_ms() - g.state_enter_ms) > kLandMaxMs) {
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
        clear_control_outputs();
        g.session_active = false;
        unlock();
        (void)fc_command_centre_set_auto(false);
        if (!lock_ms(30)) return;
        enter_state(AUTO_STATE_IDLE, "AUTO complete");
        break;
    }
    case AUTO_STATE_LINK_LOSS_ABORT:
    case AUTO_STATE_EMERGENCY_STOP:
    case AUTO_STATE_IDLE:
    default:
        break;
    }

    unlock();
}
