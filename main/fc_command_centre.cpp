#include "fc_command_centre.h"

#include <stdio.h>
#include <string.h>

#include "auto_flight.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "fc_mavlink.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

namespace {

constexpr char TAG[] = "FcCmd";
constexpr int kLinkLostMs = 2500;
constexpr int kHeartbeatPeriodMs = 1000;
constexpr int kMotorRefreshMs = 500;
constexpr int kRcOverridePeriodMs = 50;   // 20 Hz — keep below RC_OVERRIDE_TIME
constexpr int kAttitudeReqPeriodMs = 5000;
constexpr float kMotorTestTimeoutSec = 3.0f;
constexpr float kRadToDeg = 57.2957795f;

SemaphoreHandle_t state_mutex;
fc_command_status_t state;
uint16_t commanded_motors[FC_MOTOR_COUNT];
// Identical unity motor-test scaling for all four motors.
uint16_t motor_scale_permille[FC_MOTOR_COUNT] = {
    FC_MOTOR_SCALE_UNITY, FC_MOTOR_SCALE_UNITY,
    FC_MOTOR_SCALE_UNITY, FC_MOTOR_SCALE_UNITY};
uint16_t motors_sent_pwm[FC_MOTOR_COUNT] = {
    FC_MOTOR_MIN, FC_MOTOR_MIN, FC_MOTOR_MIN, FC_MOTOR_MIN};
uint16_t commanded_throttle_pct = 0;  // 0..1000 (0.1% units)
uint16_t slewed_throttle_pwm = FC_RC_THR_ZERO;
int last_changed_motor = 0;
int cycle_motor = 0;

// When false, ESP32 stops TX heartbeats so ArduPilot FS_GCS_* can engage.
// Never auto-DISARM from link loss while (last-known) armed / airborne.
bool gcs_heartbeat_tx_enabled = true;
// Separate inhibit for armed pilot USB/browser controller loss while UART telemetry stays up.
// Cleared when the user explicitly clears the link-loss safety latch.
bool pilot_link_loss_hb_inhibit = false;

// Keep PreArm / arm-failure text visible instead of overwriting with idle hints.
uint32_t status_pin_until_ms = 0;

uint16_t clamp_pwm(uint16_t value)
{
    if (value < FC_MOTOR_MIN) return FC_MOTOR_MIN;
    if (value > FC_MOTOR_MAX) return FC_MOTOR_MAX;
    return value;
}

uint16_t clamp_motor_scale(uint16_t scale)
{
    if (scale < FC_MOTOR_SCALE_MIN) return FC_MOTOR_SCALE_MIN;
    if (scale > FC_MOTOR_SCALE_MAX) return FC_MOTOR_SCALE_MAX;
    return scale;
}

// Map logical motor-test command → ESC PWM with per-motor scale (1000 = identity).
uint16_t apply_motor_scale(uint16_t logical_pwm, uint16_t scale)
{
    if (logical_pwm <= FC_MOTOR_MIN) return FC_MOTOR_MIN;
    scale = clamp_motor_scale(scale);
    const uint32_t span = (uint32_t)(logical_pwm - FC_MOTOR_MIN);
    const uint32_t scaled = (span * (uint32_t)scale) / (uint32_t)FC_MOTOR_SCALE_UNITY;
    return clamp_pwm((uint16_t)(FC_MOTOR_MIN + scaled));
}

void set_status_text(const char *text)
{
    snprintf(state.status_text, sizeof(state.status_text), "%s", text ? text : "");
}

void fill_value(uint16_t *dst, size_t count, uint16_t value)
{
    for (size_t i = 0; i < count; ++i) dst[i] = value;
}

uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

// Drop live ESC RPM display (stop/revoke/disarm/link-loss).
// Caller must hold state_mutex when touching state, or call the locked wrapper below.
void clear_esc_telem_unlocked(void)
{
    state.esc_telem_valid = false;
    for (int i = 0; i < FC_MOTOR_COUNT; ++i) {
        state.esc_rpm[i] = 0;
        state.esc_count[i] = 0;
    }
    fc_mavlink_invalidate_esc_telemetry();
}


void pin_status_text(const char *text, uint32_t hold_ms)
{
    set_status_text(text);
    status_pin_until_ms = now_ms() + hold_ms;
}

uint8_t ui_index_to_seq(int ui_index)
{
    if (ui_index < 0) ui_index = 0;
    if (ui_index >= FC_MOTOR_COUNT) ui_index = FC_MOTOR_COUNT - 1;
    return (uint8_t)(ui_index + 1);
}

bool any_motor_active(void)
{
    for (int i = 0; i < FC_MOTOR_COUNT; ++i) {
        if (commanded_motors[i] > FC_MOTOR_MIN) return true;
    }
    return false;
}

int pick_active_motor_index(void)
{
    int active[FC_MOTOR_COUNT];
    int n = 0;
    for (int i = 0; i < FC_MOTOR_COUNT; ++i) {
        if (commanded_motors[i] > FC_MOTOR_MIN) active[n++] = i;
    }
    if (n == 0) return -1;
    if (n == 1) return active[0];

    bool all_equal = true;
    for (int i = 1; i < n; ++i) {
        if (commanded_motors[active[i]] != commanded_motors[active[0]]) {
            all_equal = false;
            break;
        }
    }
    if (all_equal) {
        if (cycle_motor < 0 || cycle_motor >= n) cycle_motor = 0;
        const int idx = active[cycle_motor];
        cycle_motor = (cycle_motor + 1) % n;
        return idx;
    }

    for (int i = 0; i < n; ++i) {
        if (active[i] == last_changed_motor) return last_changed_motor;
    }
    return active[0];
}

bool send_stop_test(void)
{
    return fc_mavlink_motor_test_stop();
}

const char *ack_result_name(uint8_t result)
{
    switch (result) {
    case MAV_RESULT_ACCEPTED: return "ACCEPTED";
    case MAV_RESULT_TEMPORARILY_REJECTED: return "REJECTED";
    case MAV_RESULT_DENIED: return "DENIED";
    case MAV_RESULT_UNSUPPORTED: return "UNSUPPORTED";
    case MAV_RESULT_FAILED: return "FAILED";
    default: return "ACK?";
    }
}

const char *copter_mode_name(uint32_t custom_mode)
{
    switch (custom_mode) {
    case COPTER_MODE_STABILIZE: return "STABILIZE";
    case 1: return "ACRO";
    case 2: return "ALT_HOLD";
    case 3: return "AUTO";
    case 4: return "GUIDED";
    case 5: return "LOITER";
    case 6: return "RTL";
    case 7: return "CIRCLE";
    case 9: return "LAND";
    default: return "MODE?";
    }
}

// Map 0–1000 (0.1% units) → RC3 collective (before slew).
// 0 → RC3_MIN (true zero / GROUND_IDLE).
// 1–1000 → linear ACTIVE..FLIGHT_MAX (skips RC3_DZ).
// Linear (not t²): quadratic collapsed low end into ~1 µs and felt "stuck".
// Wider FLIGHT_MAX + 0.1% steps ≈ Motor Test–like gradual RC changes.
uint16_t throttle_pct_to_pwm(uint16_t pct, bool armed)
{
    if (!armed || pct == 0) return FC_RC_THR_ZERO;
    if (pct > FC_THR_PERMILLE_MAX) pct = FC_THR_PERMILLE_MAX;

    static_assert(FC_RC_THR_ACTIVE > FC_RC_THR_ZERO, "ACTIVE must clear RC3_DZ");
    static_assert(FC_RC_THR_FLIGHT_MAX > FC_RC_THR_ACTIVE, "FLIGHT_MAX above ACTIVE");
    static_assert(FC_RC_THR_FLIGHT_MAX <= FC_RC3_MAX, "cap must be <= RC3_MAX");

    const uint32_t span = (uint32_t)(FC_RC_THR_FLIGHT_MAX - FC_RC_THR_ACTIVE);
    const uint16_t pwm =
        (uint16_t)(FC_RC_THR_ACTIVE + (span * (uint32_t)(pct - 1)) / 999u);
    if (pwm < FC_RC_THR_ACTIVE) return FC_RC_THR_ACTIVE;
    if (pwm > FC_RC_THR_FLIGHT_MAX) return FC_RC_THR_FLIGHT_MAX;
    return pwm;
}

uint16_t slew_throttle_pwm(uint16_t target)
{
    if (target <= FC_RC_THR_ZERO) {
        slewed_throttle_pwm = FC_RC_THR_ZERO;
        return slewed_throttle_pwm;
    }
    // Leaving zero: snap through RC3_DZ in one step. Dwelling inside 1100..1130
    // still means control_in=0; only the first PWM above DZ changes spool state.
    if (slewed_throttle_pwm <= FC_RC_THR_ZERO && target >= FC_RC_THR_ACTIVE) {
        slewed_throttle_pwm = FC_RC_THR_ACTIVE;
        if (target <= FC_RC_THR_ACTIVE) {
            return slewed_throttle_pwm;
        }
    }
    const int cur = (int)slewed_throttle_pwm;
    const int tgt = (int)target;
    int delta = tgt - cur;
    const int lim_up = (int)FC_RC_THR_SLEW_UP_US;
    const int lim_dn = (int)FC_RC_THR_SLEW_DOWN_US;
    if (delta > lim_up) delta = lim_up;
    if (delta < -lim_dn) delta = -lim_dn;
    int next = cur + delta;
    if (next < (int)FC_RC_THR_ZERO) next = (int)FC_RC_THR_ZERO;
    if (next > (int)FC_RC_THR_FLIGHT_MAX) next = (int)FC_RC_THR_FLIGHT_MAX;
    slewed_throttle_pwm = (uint16_t)next;
    return slewed_throttle_pwm;
}

void apply_fc_message_to_status(void)
{
    char text[64] = {};
    if (fc_mavlink_get_statustext(text, sizeof(text))) {
        set_status_text(text);
    }
}

bool send_active_motor_test(void)
{
    const int idx = pick_active_motor_index();
    if (idx < 0) {
        fill_value(motors_sent_pwm, FC_MOTOR_COUNT, FC_MOTOR_MIN);
        return send_stop_test();
    }

    const uint8_t seq = ui_index_to_seq(idx);
    const uint16_t logical = commanded_motors[idx];
    const uint16_t scale = motor_scale_permille[idx];
    const uint16_t pwm = apply_motor_scale(logical, scale);
    motors_sent_pwm[idx] = pwm;
    if (!fc_mavlink_motor_test(seq, MOTOR_TEST_THROTTLE_PWM, (float)pwm, kMotorTestTimeoutSec)) {
        return false;
    }

    uint8_t result = 0xFF;
    if (fc_mavlink_wait_ack(MAV_CMD_DO_MOTOR_TEST, &result, 500)) {
        if (xSemaphoreTake(state_mutex, pdMS_TO_TICKS(40)) == pdTRUE) {
            if (result != MAV_RESULT_ACCEPTED) {
                snprintf(state.status_text, sizeof(state.status_text),
                         "DO_MOTOR_TEST %s", ack_result_name(result));
                apply_fc_message_to_status();
            } else {
                snprintf(state.status_text, sizeof(state.status_text),
                         "M%u logical=%u scale=%u→sent=%u",
                         (unsigned)seq, (unsigned)logical, (unsigned)scale, (unsigned)pwm);
            }
            xSemaphoreGive(state_mutex);
        }
        return result == MAV_RESULT_ACCEPTED;
    }

    if (xSemaphoreTake(state_mutex, pdMS_TO_TICKS(40)) == pdTRUE) {
        apply_fc_message_to_status();
        if (state.status_text[0] == '\0' ||
            strstr(state.status_text, "Motor test") == state.status_text) {
            set_status_text("Motor test sent (no ACK yet)");
        }
        xSemaphoreGive(state_mutex);
    }
    return true;
}

// Apply one slew step and send RC override. Only the service loop should call this
// on a timer — HTTP handlers must not, or slew runs twice and feels jumpy.
bool send_rc_override_now(bool armed, uint16_t thr_pct)
{
    const uint16_t target = throttle_pct_to_pwm(thr_pct, armed);
    const uint16_t thr = slew_throttle_pwm(target);
    static uint16_t last_logged_pct = 0xFFFF;
    static uint16_t last_logged_thr = 0;
    if (thr_pct != last_logged_pct || thr != last_logged_thr) {
        ESP_LOGI(TAG, "RC3 map pct=%u/10%% armed=%d target=%u slewed=%u (ZERO=%u ACTIVE=%u MAX=%u)",
                 (unsigned)thr_pct, (int)armed, (unsigned)target, (unsigned)thr,
                 (unsigned)FC_RC_THR_ZERO, (unsigned)FC_RC_THR_ACTIVE,
                 (unsigned)FC_RC_THR_FLIGHT_MAX);
        last_logged_pct = thr_pct;
        last_logged_thr = thr;
    }
    // Neutral sticks — ArduPilot attitude controller holds level in STABILIZE.
    return fc_mavlink_rc_override(FC_RC_PWM_TRIM, FC_RC_PWM_TRIM, thr, FC_RC_PWM_TRIM);
}

bool send_auto_rc_override_now(bool armed, uint16_t roll, uint16_t pitch,
                               uint16_t thr_pct, uint16_t yaw)
{
    const uint16_t target = throttle_pct_to_pwm(thr_pct, armed);
    const uint16_t thr = slew_throttle_pwm(target);
    if (roll < FC_RC_PWM_MIN) roll = FC_RC_PWM_MIN;
    if (roll > FC_RC_PWM_MAX) roll = FC_RC_PWM_MAX;
    if (pitch < FC_RC_PWM_MIN) pitch = FC_RC_PWM_MIN;
    if (pitch > FC_RC_PWM_MAX) pitch = FC_RC_PWM_MAX;
    if (yaw < FC_RC_PWM_MIN) yaw = FC_RC_PWM_MIN;
    if (yaw > FC_RC_PWM_MAX) yaw = FC_RC_PWM_MAX;
    static uint16_t last_r = 0, last_p = 0, last_thr = 0, last_pct = 0xFFFF;
    if (roll != last_r || pitch != last_p || thr != last_thr || thr_pct != last_pct) {
        ESP_LOGI(TAG, "AUTO RC roll=%u pitch=%u yaw=%u pct=%u/10%% thr=%u armed=%d",
                 (unsigned)roll, (unsigned)pitch, (unsigned)yaw,
                 (unsigned)thr_pct, (unsigned)thr, (int)armed);
        last_r = roll;
        last_p = pitch;
        last_thr = thr;
        last_pct = thr_pct;
    }
    return fc_mavlink_rc_override(roll, pitch, thr, yaw);
}

void cut_flight_inputs(void)
{
    commanded_throttle_pct = 0;
    slewed_throttle_pwm = FC_RC_THR_ZERO;
    // Zero stick = RC3_MIN (not 1000). Sending < RC3_MIN can look like invalid/FS throttle.
    for (int i = 0; i < 5; ++i) {
        (void)fc_mavlink_rc_override(FC_RC_PWM_TRIM, FC_RC_PWM_TRIM, FC_RC_THR_ZERO, FC_RC_PWM_TRIM);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

// FC telemetry lost. Do NOT send COMPONENT_ARM_DISARM for airborne craft.
// Stop refreshing RC overrides so RC_OVERRIDE_TIME expires (no stale thr).
// If last-known armed: also stop GCS heartbeats so FS_GCS_* can run on the FC.
void mark_link_lost(void)
{
    bool was_motor = false;
    bool was_flight = false;
    bool was_auto = false;
    bool was_armed = false;
    uint16_t last_thr = 0;

    if (xSemaphoreTake(state_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        was_motor = state.motor_test_enabled;
        was_flight = state.flight_enabled;
        was_auto = state.auto_enabled;
        was_armed = state.fc_armed;  // last known — do not invent "disarmed"
        last_thr = commanded_throttle_pct;

        state.fc_connected = false;
        state.motor_test_enabled = false;
        state.msp_arming_allowed = false;
        state.motors_allowed = false;
        // C3: clear AUTO ownership immediately so reconnect cannot resume RC.
        // Manual flight_enabled kept as last-known for UI (existing behavior).
        if (was_auto) {
            state.auto_enabled = false;
        }
        commanded_throttle_pct = 0;
        state.throttle_pct = 0;
        slewed_throttle_pwm = FC_RC_THR_ZERO;
        fill_value(state.motors, FC_MOTOR_COUNT, FC_MOTOR_MIN);
        fill_value(commanded_motors, FC_MOTOR_COUNT, FC_MOTOR_MIN);
        clear_esc_telem_unlocked();

        if ((was_flight || was_auto) && was_armed) {
            set_status_text(was_auto
                ? "Link lost (AUTO) — RC stop, AUTO aborted, GCS HB stop; no ESP disarm"
                : "Link lost (armed) — RC stop, GCS HB stop; no auto-disarm");
        } else if (was_flight || was_auto) {
            set_status_text(was_auto
                ? "Link lost — AUTO aborted (clear latch to restart)"
                : "Link lost (disarmed) — RC overrides stopped");
        } else if (was_motor) {
            set_status_text("Link lost — motor test stopped");
        } else {
            set_status_text("No FC heartbeat");
        }
        xSemaphoreGive(state_mutex);
    }

    if (was_motor) {
        // Ground / props-off path only: stop DO_MOTOR_TEST. No disarm.
        send_stop_test();
        ESP_LOGW(TAG, "Link lost — motor test stopped (no disarm)");
    }

    // C3: terminate AUTO session/FSM; do not disarm; do not leave thr setpoints live.
    if (was_auto) {
        auto_flight_on_link_lost();
    }

    if (was_flight || was_auto) {
        // Intentionally do NOT send a final thr=0 override while armed:
        // that can make STABILIZE+min-throttle look "landed" and invite a disarm.
        // Cease override stream; ArduPilot ages out via RC_OVERRIDE_TIME.
        if (was_armed) {
            gcs_heartbeat_tx_enabled = false;
            ESP_LOGW(TAG,
                     "Link lost while armed (thr was %u/10%% auto=%d) — stopped RC overrides + GCS HB; "
                     "ArduPilot FS_GCS handles airborne failsafe; no ESP disarm",
                     (unsigned)last_thr, (int)was_auto);
        } else {
            // Disarmed on ground: safe to publish min throttle once, keep HB for reconnect.
            cut_flight_inputs();
            gcs_heartbeat_tx_enabled = true;
            ESP_LOGW(TAG, "Link lost while disarmed — RC overrides cleared; HB continues");
        }
    }
}

void service_task(void *)
{
    uint32_t last_hb_tx = 0;
    uint32_t last_motor_tx = 0;
    uint32_t last_rc_tx = 0;
    uint32_t last_att_req = 0;
    uint32_t failures = 0;
    bool attitude_requested = false;

    while (true) {
        fc_mavlink_poll();

        const uint32_t t = now_ms();
        const bool want_hb_inhibit = auto_flight_hb_inhibit_requested();
        if (want_hb_inhibit && !pilot_link_loss_hb_inhibit) {
            pilot_link_loss_hb_inhibit = true;
            ESP_LOGE(TAG,
                     "Pilot link-loss LAND fallback active — GCS heartbeat TX stopped "
                     "(UART telemetry kept up; FC failsafe depends on FC FS_GCS params)");
        } else if (!want_hb_inhibit && pilot_link_loss_hb_inhibit) {
            pilot_link_loss_hb_inhibit = false;
            ESP_LOGW(TAG, "Pilot link-loss HB inhibit cleared — GCS heartbeat TX resumed");
        }
        if (gcs_heartbeat_tx_enabled && !pilot_link_loss_hb_inhibit &&
            (t - last_hb_tx >= (uint32_t)kHeartbeatPeriodMs)) {
            fc_mavlink_send_heartbeat();
            last_hb_tx = t;
        }

        fc_mav_heartbeat_t hb = {};
        const bool got_hb = fc_mavlink_get_heartbeat(&hb);
        const uint32_t hb_ms = fc_mavlink_last_heartbeat_ms();
        const bool fresh = got_hb && hb_ms && (t - hb_ms) < (uint32_t)kLinkLostMs;

        if (fresh) {
            failures = 0;
            // Telemetry restored: resume GCS heartbeats (FS_GCS clears on FC side).
            gcs_heartbeat_tx_enabled = true;
            if (xSemaphoreTake(state_mutex, pdMS_TO_TICKS(40)) == pdTRUE) {
                state.fc_connected = true;
                state.fc_armed = (hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
                state.last_ok_ms = hb_ms;
                memcpy(state.fc_variant, "AP", 3);
                snprintf(state.flight_mode, sizeof(state.flight_mode), "%s",
                         copter_mode_name(hb.custom_mode));
                state.motors_allowed = state.motor_test_enabled && state.fc_connected;

                fc_mav_attitude_t att = {};
                if (fc_mavlink_get_attitude(&att)) {
                    state.roll_deg = att.roll_rad * kRadToDeg;
                    state.pitch_deg = att.pitch_rad * kRadToDeg;
                    state.yaw_deg = att.yaw_rad * kRadToDeg;
                }
                fc_mav_servo_output_t servo = {};
                if (fc_mavlink_get_servo_output(&servo)) {
                    for (int i = 0; i < FC_MOTOR_COUNT; ++i) {
                        state.motor_out[i] = servo.servo[i];
                    }
                }
                fc_mav_esc_telemetry_t esc = {};
                if (fc_mavlink_get_esc_telemetry(&esc)) {
                    state.esc_telem_valid = true;
                    for (int i = 0; i < FC_MOTOR_COUNT; ++i) {
                        // esc.rpm[i] = AP ESC(i+1) / SERVO(i+1) channel — not test order.
                        state.esc_rpm[i] = esc.rpm[i];
                        state.esc_count[i] = esc.count[i];
                    }
                } else {
                    state.esc_telem_valid = false;
                    for (int i = 0; i < FC_MOTOR_COUNT; ++i) {
                        state.esc_rpm[i] = 0;
                        state.esc_count[i] = 0;
                    }
                }
                state.throttle_pct = commanded_throttle_pct;
                state.rc_thr_pwm = slewed_throttle_pwm;
                for (int i = 0; i < FC_MOTOR_COUNT; ++i) {
                    state.motor_scale[i] = motor_scale_permille[i];
                    state.motors_sent[i] = motors_sent_pwm[i];
                }

                char st[64] = {};
                const bool have_fc_msg = fc_mavlink_get_statustext(st, sizeof(st));
                const bool pinned = (int32_t)(status_pin_until_ms - t) > 0;
                if (have_fc_msg && (strstr(st, "Motor Test") || strstr(st, "motor test") ||
                                    strstr(st, "Safety") || strstr(st, "RC not") ||
                                    strstr(st, "Arm:") || strstr(st, "PreArm") ||
                                    strstr(st, "Emergency") || strstr(st, "cancelled") ||
                                    strstr(st, "compass") || strstr(st, "Compass") ||
                                    strstr(st, "Gyro") || strstr(st, "Accels") ||
                                    strstr(st, "AHRS") || strstr(st, "EKF") ||
                                    strstr(st, "Battery") || strstr(st, "Throt"))) {
                    pin_status_text(st, 20000);
                } else if (!pinned && state.motor_test_enabled) {
                    if (any_motor_active()) {
                        set_status_text("Motor test (AP: one motor at a time)");
                    } else {
                        set_status_text("Motor test authorized (props off)");
                    }
                } else if (!pinned && state.auto_enabled) {
                    auto_flight_status_t as = {};
                    auto_flight_get_status(&as);
                    // Bound each %s so "AUTO " + name + " | " + status fits in 96.
                    snprintf(state.status_text, sizeof(state.status_text),
                             "AUTO %.28s | %.55s",
                             auto_flight_state_name(as.state),
                             as.status[0] ? as.status : "running");
                } else if (!pinned && state.flight_enabled) {
                    if (state.fc_armed) {
                        snprintf(state.status_text, sizeof(state.status_text),
                                 "RC thr %u.%u%%=%u | motors %u/%u/%u/%u",
                                 (unsigned)(commanded_throttle_pct / 10u),
                                 (unsigned)(commanded_throttle_pct % 10u),
                                 (unsigned)slewed_throttle_pwm,
                                 (unsigned)state.motor_out[0],
                                 (unsigned)state.motor_out[1],
                                 (unsigned)state.motor_out[2],
                                 (unsigned)state.motor_out[3]);
                    } else {
                        set_status_text("Flight authorized — arm when ready");
                    }
                } else if (!pinned && !state.fc_armed) {
                    set_status_text("Linked (ArduPilot)");
                } else if (!pinned) {
                    set_status_text("Linked (FC ARMED)");
                }
                xSemaphoreGive(state_mutex);
            }

            if (!attitude_requested || (t - last_att_req >= (uint32_t)kAttitudeReqPeriodMs)) {
                // 10 Hz attitude + real motor outputs (mixer/ESC), not RC collective
                (void)fc_mavlink_request_attitude(100000);
                (void)fc_mavlink_request_servo_output_raw(100000);
                // ESC eRPM if FC has bidirectional DShot / ESC telem configured
                (void)fc_mavlink_request_esc_telemetry(100000);
                bool auto_on_req = false;
                if (xSemaphoreTake(state_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                    auto_on_req = state.auto_enabled;
                    xSemaphoreGive(state_mutex);
                }
                if (auto_on_req) {
                    (void)fc_mavlink_request_scaled_imu(50000);
                    (void)fc_mavlink_request_extended_sys_state(200000);
                    (void)fc_mavlink_request_sys_status(500000);
                }
                attitude_requested = true;
                last_att_req = t;
            }
        } else {
            if (failures < 5) {
                ++failures;
                if (failures >= 5) mark_link_lost();
            }
        }

        bool test_on = false;
        bool flight_on = false;
        bool auto_on = false;
        bool armed = false;
        uint16_t thr = 0;
        if (xSemaphoreTake(state_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
            test_on = state.motor_test_enabled && state.fc_connected;
            flight_on = state.flight_enabled && state.fc_connected;
            auto_on = state.auto_enabled && state.fc_connected;
            armed = state.fc_armed;
            thr = commanded_throttle_pct;
            xSemaphoreGive(state_mutex);
        }

        if (test_on && (t - last_motor_tx >= (uint32_t)kMotorRefreshMs)) {
            if (any_motor_active()) {
                send_active_motor_test();
            }
            last_motor_tx = t;
        }

        // Mutual exclusion: AUTO and manual never both stream RC overrides.
        if (auto_on && (t - last_rc_tx >= (uint32_t)kRcOverridePeriodMs)) {
            auto_flight_tick(t);
            auto_flight_rc_t rc = {};
            auto_flight_get_rc(&rc);
            if (rc.streaming) {
                const uint16_t send_thr = armed ? rc.thr_pct : 0;
                send_auto_rc_override_now(armed, rc.roll_pwm, rc.pitch_pwm,
                                          send_thr, rc.yaw_pwm);
                if (xSemaphoreTake(state_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                    state.throttle_pct = send_thr;
                    state.rc_thr_pwm = slewed_throttle_pwm;
                    xSemaphoreGive(state_mutex);
                }
            }
            last_rc_tx = t;
        } else if (flight_on && (t - last_rc_tx >= (uint32_t)kRcOverridePeriodMs)) {
            // Refresh RC overrides only while linked. On link loss the stream stops so
            // ArduPilot RC_OVERRIDE_TIME expires (no indefinite stale throttle).
            // Throttle forced low if disarmed.
            const uint16_t send_thr = armed ? thr : 0;
            send_rc_override_now(armed, send_thr);
            last_rc_tx = t;
        } else if (!auto_on && !flight_on) {
            // Keep live green/laser readiness and latch states fresh without sending RC overrides.
            if (auto_flight_session_active() &&
                !auto_flight_emergency_latched() &&
                !auto_flight_link_loss_latched()) {
                // Session flagged active but no link/auto_enabled — force abort.
                auto_flight_on_link_lost();
            }
            if ((t - last_rc_tx) >= (uint32_t)kRcOverridePeriodMs) {
                auto_flight_tick(t);
                last_rc_tx = t;
            }
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

} // namespace

extern "C" bool fc_command_centre_start(void)
{
    if (state_mutex) return true;

    state_mutex = xSemaphoreCreateMutex();
    if (!state_mutex) return false;

    memset(&state, 0, sizeof(state));
    fill_value(state.motors, FC_MOTOR_COUNT, FC_MOTOR_MIN);
    fill_value(commanded_motors, FC_MOTOR_COUNT, FC_MOTOR_MIN);
    fill_value(motors_sent_pwm, FC_MOTOR_COUNT, FC_MOTOR_MIN);
    for (int i = 0; i < FC_MOTOR_COUNT; ++i) {
        motor_scale_permille[i] = FC_MOTOR_SCALE_UNITY;
        state.motor_scale[i] = FC_MOTOR_SCALE_UNITY;
    }
    commanded_throttle_pct = 0;
    slewed_throttle_pwm = FC_RC_THR_ZERO;
    snprintf(state.flight_mode, sizeof(state.flight_mode), "—");
    set_status_text("Starting UART");

    ESP_LOGI(TAG, "MAVLink2 UART TX=GPIO%d RX=GPIO%d", FC_UART_TX_GPIO, FC_UART_RX_GPIO);

    if (!fc_mavlink_init(FC_UART_TX_GPIO, FC_UART_RX_GPIO, FC_UART_BAUD)) {
        set_status_text("UART init failed");
        return false;
    }
    state.uart_ready = true;
    set_status_text("Waiting for ArduPilot");

    fc_mavlink_send_heartbeat();

    auto_flight_init();

    if (xTaskCreatePinnedToCore(service_task, "fc_mav", 6144, nullptr, 3, nullptr, 0) != pdPASS) {
        ESP_LOGE(TAG, "Could not start FC service task");
        set_status_text("FC task failed");
        return false;
    }
    return true;
}

extern "C" void fc_command_centre_get_status(fc_command_status_t *out)
{
    if (!out) return;
    if (!state_mutex || xSemaphoreTake(state_mutex, pdMS_TO_TICKS(50)) != pdTRUE) {
        memset(out, 0, sizeof(*out));
        snprintf(out->status_text, sizeof(out->status_text), "Unavailable");
        return;
    }
    *out = state;
    out->throttle_pct = commanded_throttle_pct;
    for (int i = 0; i < FC_MOTOR_COUNT; ++i) {
        out->motor_scale[i] = motor_scale_permille[i];
        out->motors_sent[i] = motors_sent_pwm[i];
    }
    const uint32_t t = now_ms();
    if (out->fc_connected && out->last_ok_ms && (t - out->last_ok_ms) > (uint32_t)kLinkLostMs) {
        out->fc_connected = false;
        out->motors_allowed = false;
        snprintf(out->status_text, sizeof(out->status_text), "Link stale");
    }
    xSemaphoreGive(state_mutex);
}

extern "C" bool fc_command_centre_set_motor_test(bool enable)
{
    if (!state_mutex) return false;

    if (enable) {
        if (xSemaphoreTake(state_mutex, pdMS_TO_TICKS(100)) != pdTRUE) return false;
        if (!state.fc_connected) {
            set_status_text("Cannot enable — FC offline");
            xSemaphoreGive(state_mutex);
            return false;
        }
        if (state.flight_enabled) {
            set_status_text("Disable flight mode first");
            xSemaphoreGive(state_mutex);
            return false;
        }
        if (state.auto_enabled) {
            set_status_text("Stop autonomous flight first");
            xSemaphoreGive(state_mutex);
            return false;
        }
        state.motor_test_enabled = true;
        state.msp_arming_allowed = true;
        state.motors_allowed = true;
        fill_value(state.motors, FC_MOTOR_COUNT, FC_MOTOR_MIN);
        fill_value(commanded_motors, FC_MOTOR_COUNT, FC_MOTOR_MIN);
        set_status_text("Motor test authorized (props off)");
        xSemaphoreGive(state_mutex);
        ESP_LOGW(TAG, "Motor test authorized — ArduPilot DO_MOTOR_TEST");
        return true;
    }

    fill_value(commanded_motors, FC_MOTOR_COUNT, FC_MOTOR_MIN);
    send_stop_test();
    fc_mavlink_disarm();

    if (xSemaphoreTake(state_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        state.motor_test_enabled = false;
        state.msp_arming_allowed = false;
        state.motors_allowed = false;
        fill_value(state.motors, FC_MOTOR_COUNT, FC_MOTOR_MIN);
        clear_esc_telem_unlocked();
        set_status_text("Motor test locked");
        xSemaphoreGive(state_mutex);
    }
    return true;
}

extern "C" bool fc_command_centre_set_motor_scales(const uint16_t scales[FC_MOTOR_COUNT])
{
    if (!scales || !state_mutex) return false;
    if (xSemaphoreTake(state_mutex, pdMS_TO_TICKS(100)) != pdTRUE) return false;
    for (int i = 0; i < FC_MOTOR_COUNT; ++i) {
        motor_scale_permille[i] = clamp_motor_scale(scales[i]);
        state.motor_scale[i] = motor_scale_permille[i];
    }
    const bool reapply = state.motor_test_enabled && any_motor_active();
    set_status_text("Motor scales updated (motor-test only)");
    xSemaphoreGive(state_mutex);
    ESP_LOGI(TAG, "motor scales %u/%u/%u/%u (permille)",
             (unsigned)motor_scale_permille[0], (unsigned)motor_scale_permille[1],
             (unsigned)motor_scale_permille[2], (unsigned)motor_scale_permille[3]);
    if (reapply) {
        send_active_motor_test();
    }
    return true;
}

extern "C" bool fc_command_centre_set_motors(const uint16_t motors[FC_MOTOR_COUNT])
{
    if (!motors || !state_mutex) return false;
    if (xSemaphoreTake(state_mutex, pdMS_TO_TICKS(100)) != pdTRUE) return false;
    if (!state.motor_test_enabled || !state.fc_connected) {
        set_status_text("Motors blocked — authorize motor test");
        xSemaphoreGive(state_mutex);
        return false;
    }

    for (int i = 0; i < FC_MOTOR_COUNT; ++i) {
        const uint16_t v = clamp_pwm(motors[i]);
        if (v != commanded_motors[i]) last_changed_motor = i;
        commanded_motors[i] = v;
        state.motors[i] = v;
    }
    xSemaphoreGive(state_mutex);

    if (any_motor_active()) {
        send_active_motor_test();
    } else {
        send_stop_test();
    }
    return true;
}

extern "C" bool fc_command_centre_stop_motors(void)
{
    fill_value(commanded_motors, FC_MOTOR_COUNT, FC_MOTOR_MIN);
    fill_value(motors_sent_pwm, FC_MOTOR_COUNT, FC_MOTOR_MIN);
    if (state_mutex && xSemaphoreTake(state_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        fill_value(state.motors, FC_MOTOR_COUNT, FC_MOTOR_MIN);
        fill_value(state.motors_sent, FC_MOTOR_COUNT, FC_MOTOR_MIN);
        clear_esc_telem_unlocked();
        xSemaphoreGive(state_mutex);
    } else {
        fc_mavlink_invalidate_esc_telemetry();
    }
    return send_stop_test();
}

extern "C" bool fc_command_centre_set_flight(bool enable)
{
    if (!state_mutex) return false;

    if (enable) {
        if (xSemaphoreTake(state_mutex, pdMS_TO_TICKS(100)) != pdTRUE) return false;
        if (!state.fc_connected) {
            set_status_text("Cannot enable flight — FC offline");
            xSemaphoreGive(state_mutex);
            return false;
        }
        if (state.motor_test_enabled) {
            set_status_text("Revoke motor test first");
            xSemaphoreGive(state_mutex);
            return false;
        }
        if (state.auto_enabled) {
            set_status_text("Stop autonomous flight first");
            xSemaphoreGive(state_mutex);
            return false;
        }
        state.flight_enabled = true;
        commanded_throttle_pct = 0;
        state.throttle_pct = 0;
        slewed_throttle_pwm = FC_RC_THR_ZERO;  // never restore a prior thr on re-auth
        set_status_text("Requesting STABILIZE…");
        xSemaphoreGive(state_mutex);

        // Neutral sticks + zero throttle before mode change / arm.
        cut_flight_inputs();
        if (!fc_mavlink_set_mode_stabilize()) {
            if (xSemaphoreTake(state_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                state.flight_enabled = false;
                set_status_text("STABILIZE mode send failed");
                xSemaphoreGive(state_mutex);
            }
            return false;
        }

        uint8_t result = 0xFF;
        if (fc_mavlink_wait_ack(MAV_CMD_DO_SET_MODE, &result, 800)) {
            if (result != MAV_RESULT_ACCEPTED) {
                if (xSemaphoreTake(state_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                    state.flight_enabled = false;
                    snprintf(state.status_text, sizeof(state.status_text),
                             "STABILIZE %s", ack_result_name(result));
                    apply_fc_message_to_status();
                    xSemaphoreGive(state_mutex);
                }
                return false;
            }
        }

        (void)fc_mavlink_request_attitude(100000);
        (void)fc_mavlink_request_servo_output_raw(100000);

        if (xSemaphoreTake(state_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
            set_status_text("Flight authorized — STABILIZE (arm when ready)");
            xSemaphoreGive(state_mutex);
        }
        ESP_LOGW(TAG, "Flight session ON — RC_CHANNELS_OVERRIDE @ 20Hz, STABILIZE");
        return true;
    }

    // Emergency revoke: stop RC thrust stream immediately, then FORCE-disarm.
    // Normal disarm is rejected while airborne; param2=21196 cuts motors anyway.
    // Never silently fall back to ordinary disarm if force-disarm fails.
    if (xSemaphoreTake(state_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        state.flight_enabled = false;  // service loop stops RC_CHANNELS_OVERRIDE
        commanded_throttle_pct = 0;
        state.throttle_pct = 0;
        slewed_throttle_pwm = FC_RC_THR_ZERO;
        clear_esc_telem_unlocked();
        set_status_text("Revoking — FORCE DISARM…");
        xSemaphoreGive(state_mutex);
    } else {
        // Mutex contended: still revoke thr stream (bool write is best-effort safe).
        state.flight_enabled = false;
        commanded_throttle_pct = 0;
        slewed_throttle_pwm = FC_RC_THR_ZERO;
        fc_mavlink_invalidate_esc_telemetry();
        ESP_LOGW(TAG, "Revoke: mutex busy — forced flight_enabled=false");
    }

    // One thr=0 packet, then force disarm without waiting for land/throttle ramp.
    (void)fc_mavlink_rc_override(FC_RC_PWM_TRIM, FC_RC_PWM_TRIM, FC_RC_THR_ZERO, FC_RC_PWM_TRIM);
    if (!fc_mavlink_force_disarm()) {
        if (xSemaphoreTake(state_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
            state.flight_enabled = false;
            commanded_throttle_pct = 0;
            slewed_throttle_pwm = FC_RC_THR_ZERO;
            pin_status_text("FORCE DISARM send failed — FC may still be ARMED", 15000);
            xSemaphoreGive(state_mutex);
        }
        ESP_LOGE(TAG, "FORCE DISARM UART send failed (no ordinary-disarm fallback)");
        return false;
    }

    // Keep MAVLink RX alive (wait_ack polls) long enough for COMMAND_ACK.
    uint8_t result = 0xFF;
    const bool got_ack = fc_mavlink_wait_ack(MAV_CMD_COMPONENT_ARM_DISARM, &result, 1500);
    (void)fc_mavlink_rc_override(FC_RC_PWM_TRIM, FC_RC_PWM_TRIM, FC_RC_THR_ZERO, FC_RC_PWM_TRIM);

    if (xSemaphoreTake(state_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        state.flight_enabled = false;
        commanded_throttle_pct = 0;
        state.throttle_pct = 0;
        slewed_throttle_pwm = FC_RC_THR_ZERO;
        if (!got_ack) {
            // Do NOT claim disarmed — heartbeat/pollFc must reflect true FC state.
            pin_status_text("FORCE DISARM: no ACK — check FC ARM", 15000);
        } else if (result != MAV_RESULT_ACCEPTED) {
            char buf[80];
            snprintf(buf, sizeof(buf), "FORCE DISARM %s — FC may still be ARMED",
                     ack_result_name(result));
            pin_status_text(buf, 15000);
        } else {
            state.fc_armed = false;
            set_status_text("Flight locked — motors FORCE DISARMED");
        }
        xSemaphoreGive(state_mutex);
    }

    ESP_LOGW(TAG, "Flight revoke: force disarm ack=%d result=%u (success=%d)",
             (int)got_ack, (unsigned)result,
             (int)(got_ack && result == MAV_RESULT_ACCEPTED));
    // Missing/rejected ACK = failure (HTTP 409). No silent ordinary-disarm fallback.
    return got_ack && result == MAV_RESULT_ACCEPTED;
}

extern "C" bool fc_command_centre_set_auto(bool enable)
{
    if (!state_mutex) return false;

    if (enable) {
        if (xSemaphoreTake(state_mutex, pdMS_TO_TICKS(100)) != pdTRUE) return false;
        if (!state.fc_connected) {
            set_status_text("Cannot enable AUTO — FC offline");
            xSemaphoreGive(state_mutex);
            return false;
        }
        if (state.flight_enabled) {
            set_status_text("Revoke manual flight first");
            xSemaphoreGive(state_mutex);
            return false;
        }
        if (state.motor_test_enabled) {
            set_status_text("Revoke motor test first");
            xSemaphoreGive(state_mutex);
            return false;
        }
        if (strcmp(state.flight_mode, "STABILIZE") != 0) {
            set_status_text("FC must report STABILIZE");
            xSemaphoreGive(state_mutex);
            return false;
        }
        const bool was_armed = state.fc_armed;
        state.auto_enabled = true;
        if (!was_armed) {
            commanded_throttle_pct = 0;
            state.throttle_pct = 0;
            slewed_throttle_pwm = FC_RC_THR_ZERO;
        }
        set_status_text("Tracking / Pilot RC — STABILIZE");
        xSemaphoreGive(state_mutex);

        if (!was_armed) {
            cut_flight_inputs();
        }
        (void)fc_mavlink_request_attitude(100000);
        (void)fc_mavlink_request_scaled_imu(50000);
        (void)fc_mavlink_request_extended_sys_state(200000);
        (void)fc_mavlink_request_sys_status(500000);
        (void)fc_mavlink_request_servo_output_raw(100000);
        ESP_LOGW(TAG, "AUTO/PILOT session ON (verified STABILIZE) — single RC_CHANNELS_OVERRIDE path");
        return true;
    }

    const bool link_loss_abort = auto_flight_link_loss_latched();
    const bool hb_inhibit = auto_flight_hb_inhibit_requested();
    bool release_override = false;
    bool was_armed = false;
    if (xSemaphoreTake(state_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        state.auto_enabled = false;
        commanded_throttle_pct = 0;
        state.throttle_pct = 0;
        slewed_throttle_pwm = FC_RC_THR_ZERO;
        // A lost PILOT stream must always release its RC override, even if a
        // stale legacy flight flag remains set. Otherwise the FC can keep
        // applying the last pilot command while the LAND request is in flight.
        release_override = state.fc_connected && (link_loss_abort || !state.flight_enabled);
        was_armed = state.fc_armed;
        if (link_loss_abort && was_armed) {
            if (hb_inhibit) {
                pilot_link_loss_hb_inhibit = true;
                set_status_text("Pilot link lost — LAND fallback: RC released, GCS HB stopped");
            } else {
                set_status_text("Pilot link lost while armed — RC released, requesting FC LAND");
            }
        } else {
            set_status_text("AUTO session ended");
        }
        xSemaphoreGive(state_mutex);
    } else {
        state.auto_enabled = false;
        if (hb_inhibit) {
            pilot_link_loss_hb_inhibit = true;
        }
    }
    if (release_override) {
        (void)fc_mavlink_rc_override(0, 0, 0, 0);
    }
    if (link_loss_abort && was_armed) {
        ESP_LOGW(TAG,
                 "Armed pilot controller loss — RC overrides released (hb_inhibit=%d; FC LAND requested)",
                 (int)hb_inhibit);
    } else {
        ESP_LOGW(TAG, "AUTO session OFF (RC override released; GCS HB continues)");
    }
    return true;
}

extern "C" bool fc_command_centre_auto_enabled(void)
{
    if (!state_mutex) return false;
    bool on = false;
    if (xSemaphoreTake(state_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
        on = state.auto_enabled;
        xSemaphoreGive(state_mutex);
    }
    return on;
}

extern "C" bool fc_command_centre_set_throttle(uint16_t pct)
{
    if (!state_mutex) return false;
    if (pct > FC_THR_PERMILLE_MAX) pct = FC_THR_PERMILLE_MAX;

    if (xSemaphoreTake(state_mutex, pdMS_TO_TICKS(100)) != pdTRUE) return false;
    if (!state.flight_enabled || !state.fc_connected) {
        set_status_text("Throttle blocked — authorize flight");
        xSemaphoreGive(state_mutex);
        return false;
    }
    if (!state.fc_armed && pct > 0) {
        // Refuse positive thrust while disarmed; keep override at min.
        commanded_throttle_pct = 0;
        state.throttle_pct = 0;
        set_status_text("Arm before applying throttle");
        xSemaphoreGive(state_mutex);
        cut_flight_inputs();
        return false;
    }
    commanded_throttle_pct = pct;
    state.throttle_pct = pct;
    const uint16_t mapped = throttle_pct_to_pwm(pct, state.fc_armed);
    ESP_LOGI(TAG, "set_throttle pct=%u/10%% → target RC3=%u (slewed later @20Hz)",
             (unsigned)pct, (unsigned)mapped);
    // Do not TX here — service_task slews/sends at 20 Hz only (avoids double-step).
    xSemaphoreGive(state_mutex);
    return true;
}

extern "C" bool fc_command_centre_arm(bool arm)
{
    if (!state_mutex) return false;

    if (arm) {
        if (xSemaphoreTake(state_mutex, pdMS_TO_TICKS(100)) != pdTRUE) return false;
        if (!state.fc_connected) {
            set_status_text("Cannot arm — FC offline");
            xSemaphoreGive(state_mutex);
            return false;
        }
        if (!state.flight_enabled && !state.auto_enabled) {
            set_status_text("Authorize flight or AUTO first");
            xSemaphoreGive(state_mutex);
            return false;
        }
        if (state.motor_test_enabled) {
            set_status_text("Cannot arm — motor test active");
            xSemaphoreGive(state_mutex);
            return false;
        }
        // Require throttle at zero before arm.
        commanded_throttle_pct = 0;
        state.throttle_pct = 0;
        set_status_text("Arming…");
        xSemaphoreGive(state_mutex);

        cut_flight_inputs();
        // Ensure STABILIZE before arm.
        (void)fc_mavlink_set_mode_stabilize();
        vTaskDelay(pdMS_TO_TICKS(50));

        if (!fc_mavlink_arm(true)) {
            if (xSemaphoreTake(state_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                set_status_text("Arm send failed");
                xSemaphoreGive(state_mutex);
            }
            return false;
        }

        uint8_t result = 0xFF;
        if (fc_mavlink_wait_ack(MAV_CMD_COMPONENT_ARM_DISARM, &result, 1500)) {
            if (result != MAV_RESULT_ACCEPTED) {
                // Drain a bit longer — PreArm STATUSTEXT often arrives just after the ACK.
                for (int i = 0; i < 15; ++i) {
                    fc_mavlink_poll();
                    vTaskDelay(pdMS_TO_TICKS(40));
                }
                if (xSemaphoreTake(state_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                    char st[64] = {};
                    if (fc_mavlink_get_statustext(st, sizeof(st)) && st[0]) {
                        pin_status_text(st, 20000);
                    } else {
                        char buf[80];
                        snprintf(buf, sizeof(buf), "Arm %s (no PreArm text)", ack_result_name(result));
                        pin_status_text(buf, 20000);
                    }
                    xSemaphoreGive(state_mutex);
                }
                return false;
            }
        } else {
            for (int i = 0; i < 10; ++i) {
                fc_mavlink_poll();
                vTaskDelay(pdMS_TO_TICKS(40));
            }
            if (xSemaphoreTake(state_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                char st[64] = {};
                if (fc_mavlink_get_statustext(st, sizeof(st)) && st[0]) {
                    pin_status_text(st, 20000);
                } else {
                    pin_status_text("Arm: no ACK — check FC Messages", 20000);
                }
                xSemaphoreGive(state_mutex);
            }
            return false;
        }
        return true;
    }

    commanded_throttle_pct = 0;
    cut_flight_inputs();  // min throttle several times first
    vTaskDelay(pdMS_TO_TICKS(50));
    const bool ok = fc_mavlink_disarm();
    cut_flight_inputs();  // keep thr low while disarm processes
    if (xSemaphoreTake(state_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        state.throttle_pct = 0;
        clear_esc_telem_unlocked();
        set_status_text(ok ? "Disarm requested" : "Disarm send failed");
        xSemaphoreGive(state_mutex);
    } else {
        fc_mavlink_invalidate_esc_telemetry();
    }
    return ok;
}

extern "C" bool fc_command_centre_disarm(void)
{
    fill_value(commanded_motors, FC_MOTOR_COUNT, FC_MOTOR_MIN);
    commanded_throttle_pct = 0;
    send_stop_test();
    cut_flight_inputs();
    const bool ok = fc_mavlink_disarm();

    if (state_mutex && xSemaphoreTake(state_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        state.motor_test_enabled = false;
        state.flight_enabled = false;
        state.auto_enabled = false;
        state.msp_arming_allowed = false;
        state.motors_allowed = false;
        state.throttle_pct = 0;
        fill_value(state.motors, FC_MOTOR_COUNT, FC_MOTOR_MIN);
        clear_esc_telem_unlocked();
        set_status_text(ok ? "Disarmed / locked" : "Disarm send failed");
        xSemaphoreGive(state_mutex);
    } else {
        fc_mavlink_invalidate_esc_telemetry();
    }
    return ok;
}

