#ifndef AUTO_FLIGHT_H
#define AUTO_FLIGHT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    AUTO_STATE_IDLE = 0,
    AUTO_STATE_PREFLIGHT,
    AUTO_STATE_ARMING,
    AUTO_STATE_GENTLE_LIFTOFF_IMU,
    AUTO_STATE_HOVER_SETTLE,
    AUTO_STATE_EXPOSURE_WAIT_5S,
    AUTO_STATE_SENSOR_ACQUISITION,
    AUTO_STATE_ACTIVE_VISUAL_TRACKING,
    AUTO_STATE_TARGET_RECOVERY_20S,
    AUTO_STATE_CONTROLLED_LANDING,
    AUTO_STATE_LANDING_UNCONFIRMED,
    AUTO_STATE_DISARMED,
    AUTO_STATE_EMERGENCY_STOP,
    AUTO_STATE_LINK_LOSS_ABORT
} auto_flight_state_t;

typedef struct {
    uint16_t roll_pwm;     // 1000..2000; 1500 = neutral
    uint16_t pitch_pwm;
    uint16_t yaw_pwm;
    uint16_t thr_pct;      // 0..1000 permille (same units as manual)
    bool streaming;        // true while AUTO owns RC_CHANNELS_OVERRIDE
} auto_flight_rc_t;

typedef struct {
    auto_flight_state_t state;
    bool session_active;
    bool emergency_latched;
    bool link_loss_latched;
    bool visual_enabled;
    bool laser_trusted;
    bool green_trusted;
    bool imu_liftoff_detected;
    bool landed_state_available;
    uint8_t landed_state;
    uint32_t state_ms;
    uint32_t exposure_ms_left;
    uint32_t recovery_ms_left;
    float height_cm;
    float error_x_px;
    float error_y_px;
    float roll_cmd_deg;
    float pitch_cmd_deg;
    float thr_pct_cmd;
    float hover_thr_pct;
    float climb_est_m_s;   // IMU short-horizon vz estimate — not altitude/AGL
    char status[96];
} auto_flight_status_t;

void auto_flight_init(void);

// UI buttons
bool auto_flight_start(char *err, size_t err_len);
bool auto_flight_land(char *err, size_t err_len);
bool auto_flight_emergency_stop(char *err, size_t err_len);
// Clears emergency and/or link-loss latches when no session is active.
bool auto_flight_clear_emergency_latch(char *err, size_t err_len);

// Called from mark_link_lost when an AUTO session was active. No disarm.
// Stops streaming, invalidates session, latches LINK_LOSS_ABORT.
void auto_flight_on_link_lost(void);

// Called at ~20 Hz from fc_command_centre service_task while linked (or for
// non-producing abort/estop status ticks only).
void auto_flight_tick(uint32_t now_ms);

void auto_flight_get_rc(auto_flight_rc_t *out);
void auto_flight_get_status(auto_flight_status_t *out);
bool auto_flight_session_active(void);
bool auto_flight_emergency_latched(void);
bool auto_flight_link_loss_latched(void);
bool auto_flight_start_blocked(void);

const char *auto_flight_state_name(auto_flight_state_t s);

#ifdef __cplusplus
}
#endif

#endif
