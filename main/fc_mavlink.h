#ifndef FC_MAVLINK_H
#define FC_MAVLINK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MAVLINK_MSG_ID_HEARTBEAT            0
#define MAVLINK_MSG_ID_SYS_STATUS           1
#define MAVLINK_MSG_ID_SET_MODE             11
#define MAVLINK_MSG_ID_SCALED_IMU           26
#define MAVLINK_MSG_ID_ATTITUDE             30
#define MAVLINK_MSG_ID_LOCAL_POSITION_NED   32
#define MAVLINK_MSG_ID_SERVO_OUTPUT_RAW     36
#define MAVLINK_MSG_ID_VFR_HUD              74
#define MAVLINK_MSG_ID_RC_CHANNELS_OVERRIDE 70
#define MAVLINK_MSG_ID_COMMAND_LONG         76
#define MAVLINK_MSG_ID_COMMAND_ACK          77
#define MAVLINK_MSG_ID_EKF_STATUS_REPORT    193
#define MAVLINK_MSG_ID_EXTENDED_SYS_STATE   245
#define MAVLINK_MSG_ID_STATUSTEXT           253
#define MAVLINK_MSG_ID_ESC_TELEMETRY_1_TO_4 11030

// EKF_STATUS_FLAGS (ardupilotmega EKF_STATUS_REPORT.flags)
#define EKF_ATTITUDE            (1u << 0)
#define EKF_VELOCITY_HORIZ      (1u << 1)
#define EKF_VELOCITY_VERT       (1u << 2)
#define EKF_POS_HORIZ_REL       (1u << 3)
#define EKF_POS_HORIZ_ABS       (1u << 4)
#define EKF_POS_VERT_ABS        (1u << 5)
#define EKF_CONST_POS_MODE      (1u << 7)
#define EKF_UNINITIALIZED       (1u << 10)
#define EKF_GPS_GLITCHING       (1u << 15)

// MAV_LANDED_STATE (EXTENDED_SYS_STATE.landed_state)
#define MAV_LANDED_STATE_UNDEFINED 0
#define MAV_LANDED_STATE_ON_GROUND 1
#define MAV_LANDED_STATE_IN_AIR    2
#define MAV_LANDED_STATE_TAKEOFF   3
#define MAV_LANDED_STATE_LANDING   4

#define MAV_CMD_DO_SET_MODE                 176
#define MAV_CMD_DO_MOTOR_TEST               209
#define MAV_CMD_COMPONENT_ARM_DISARM        400
#define MAV_CMD_SET_MESSAGE_INTERVAL         511

#define MOTOR_TEST_THROTTLE_PERCENT  0
#define MOTOR_TEST_THROTTLE_PWM      1

#define MAV_RESULT_ACCEPTED              0
#define MAV_RESULT_TEMPORARILY_REJECTED  1
#define MAV_RESULT_DENIED                2
#define MAV_RESULT_UNSUPPORTED           3
#define MAV_RESULT_FAILED                4

#define MAV_TYPE_GCS                6
#define MAV_AUTOPILOT_ARDUPILOTMEGA 3
#define MAV_AUTOPILOT_INVALID       8
#define MAV_STATE_ACTIVE            4

#define MAV_MODE_FLAG_CUSTOM_MODE_ENABLED 1
#define MAV_MODE_FLAG_SAFETY_ARMED        128

// ArduCopter custom_mode values (flightmode.h)
#define COPTER_MODE_STABILIZE  0
#define COPTER_MODE_LOITER     5
#define COPTER_MODE_LAND       9

#define FC_MAV_GCS_SYSID   255
#define FC_MAV_GCS_COMPID  190
#define FC_MAV_FC_SYSID    1
#define FC_MAV_FC_COMPID   1

typedef struct {
    uint8_t sysid;
    uint8_t compid;
    uint8_t type;
    uint8_t autopilot;
    uint8_t base_mode;
    uint32_t custom_mode;
    uint8_t system_status;
} fc_mav_heartbeat_t;

typedef struct {
    uint16_t command;
    uint8_t result;
} fc_mav_command_ack_t;

typedef struct {
    float roll_rad;
    float pitch_rad;
    float yaw_rad;
    float rollspeed_rad_s;
    float pitchspeed_rad_s;
    float yawspeed_rad_s;
    uint32_t time_boot_ms;
    bool rates_valid;
} fc_mav_attitude_t;

// SCALED_IMU — body-frame accel (mG) and gyro (mrad/s). Not a precision altimeter.
typedef struct {
    int16_t xacc_mG;
    int16_t yacc_mG;
    int16_t zacc_mG;
    int16_t xgyro_mrad_s;
    int16_t ygyro_mrad_s;
    int16_t zgyro_mrad_s;
    uint32_t time_boot_ms;
    uint32_t last_ms;
    bool valid;
} fc_mav_scaled_imu_t;

// VFR_HUD — coarse barometric altitude (m) and climb rate (m/s) when FC provides them.
typedef struct {
    float airspeed_m_s;
    float groundspeed_m_s;
    int16_t heading_deg;
    uint16_t throttle_pct;
    float alt_m;
    float climb_m_s;
    uint32_t last_ms;
    bool valid;
} fc_mav_vfr_hud_t;

// LOCAL_POSITION_NED — EKF local NED position (m). Not required by GPS-free AUTO.
typedef struct {
    uint32_t time_boot_ms;
    float x_m;   // North
    float y_m;   // East
    float z_m;   // Down
    float vx_m_s;
    float vy_m_s;
    float vz_m_s;
    uint32_t last_ms;
    bool valid;
} fc_mav_local_position_ned_t;

// EKF_STATUS_REPORT — EKF flags/variances. Not required by GPS-free AUTO.
typedef struct {
    uint16_t flags;
    float velocity_variance;
    float pos_horiz_variance;  // m^2 (ArduPilot)
    float pos_vert_variance;
    float compass_variance;
    float terrain_alt_variance;
    uint32_t last_ms;
    bool valid;
} fc_mav_ekf_status_t;

typedef struct {
    uint8_t vtol_state;
    uint8_t landed_state;  // MAV_LANDED_STATE_*
    uint32_t last_ms;
    bool valid;
} fc_mav_extended_sys_state_t;

typedef struct {
    uint32_t sensors_present;
    uint32_t sensors_enabled;
    uint32_t sensors_health;
    uint16_t load_pct;
    uint16_t voltage_battery_mV;
    int16_t current_battery_cA;
    int8_t battery_remaining;
    uint32_t last_ms;
    bool valid;
} fc_mav_sys_status_t;

// Actual mixer → ESC outputs (NOT the same as RC override throttle).
typedef struct {
    uint16_t servo[8];
    bool valid;
} fc_mav_servo_output_t;

// ArduPilot ESC_TELEMETRY_1_TO_4 (needs bidirectional DShot / ESC telem enabled).
// Index i = AP ESC (i+1), which is the servo/motor output channel index (0→SERVO1),
// NOT DO_MOTOR_TEST sequence / frame testing_order.
// rpm[] is eRPM from the ESC (not mechanical RPM); divide by pole_pairs for mech RPM.
typedef struct {
    uint16_t rpm[4];
    uint16_t voltage_cV[4];
    uint16_t current_cA[4];
    uint16_t count[4];   // ESC telem packet counters from FC (0 if truncated/absent)
    bool valid;
    uint32_t last_ms;
} fc_mav_esc_telemetry_t;

// Temporary ESC telem pipeline diagnostics (serial + /api/fc/status).
typedef struct {
    uint32_t rx_frames;          // msgid 11030 frames seen (CRC ok)
    uint32_t rx_accepted;        // frames applied to cache
    uint32_t rx_crc_fail;        // msgid 11030 CRC mismatch
    uint32_t rx_short;           // CRC ok but payload too short for RPM
    uint32_t expire_count;       // times cache invalidated by 1s timeout
    uint32_t last_payload_len;   // last observed wire payload length
    uint32_t last_rx_ms;         // last CRC-ok ESC frame time
    uint16_t last_rpm[4];
    uint16_t last_count[4];
} fc_mav_esc_telem_diag_t;

bool fc_mavlink_init(int tx_gpio, int rx_gpio, int baud_rate);
void fc_mavlink_deinit(void);
bool fc_mavlink_is_ready(void);
void fc_mavlink_poll(void);

bool fc_mavlink_send_heartbeat(void);
bool fc_mavlink_send_command_long(uint16_t command,
                                  float p1, float p2, float p3, float p4,
                                  float p5, float p6, float p7);

bool fc_mavlink_motor_test(uint8_t motor_seq,
                           uint8_t throttle_type,
                           float throttle_value,
                           float timeout_sec);
bool fc_mavlink_motor_test_stop(void);

// Pilot inputs via RC override (RCMAP default: 1=roll 2=pitch 3=thr 4=yaw).
// chan value 0 = ignore that channel on ArduPilot.
bool fc_mavlink_rc_override(uint16_t roll, uint16_t pitch,
                            uint16_t throttle, uint16_t yaw);

bool fc_mavlink_set_mode_stabilize(void);
bool fc_mavlink_set_mode_loiter(void);
bool fc_mavlink_set_mode_land(void);
bool fc_mavlink_arm(bool arm);
bool fc_mavlink_disarm(void);
// MAV_CMD_COMPONENT_ARM_DISARM param2=21196 — force disarm even if airborne (motors cut).
bool fc_mavlink_force_disarm(void);
bool fc_mavlink_request_attitude(uint32_t interval_us);
bool fc_mavlink_request_servo_output_raw(uint32_t interval_us);
bool fc_mavlink_request_esc_telemetry(uint32_t interval_us);
bool fc_mavlink_request_scaled_imu(uint32_t interval_us);
bool fc_mavlink_request_vfr_hud(uint32_t interval_us);
bool fc_mavlink_request_extended_sys_state(uint32_t interval_us);
bool fc_mavlink_request_sys_status(uint32_t interval_us);
bool fc_mavlink_request_local_position_ned(uint32_t interval_us);
bool fc_mavlink_request_ekf_status_report(uint32_t interval_us);

bool fc_mavlink_get_heartbeat(fc_mav_heartbeat_t *out);
bool fc_mavlink_get_last_ack(fc_mav_command_ack_t *out);
bool fc_mavlink_get_attitude(fc_mav_attitude_t *out);
bool fc_mavlink_get_scaled_imu(fc_mav_scaled_imu_t *out);
bool fc_mavlink_get_vfr_hud(fc_mav_vfr_hud_t *out);
bool fc_mavlink_get_local_position_ned(fc_mav_local_position_ned_t *out);
bool fc_mavlink_get_ekf_status(fc_mav_ekf_status_t *out);
bool fc_mavlink_get_extended_sys_state(fc_mav_extended_sys_state_t *out);
bool fc_mavlink_get_sys_status(fc_mav_sys_status_t *out);
bool fc_mavlink_get_servo_output(fc_mav_servo_output_t *out);
// Returns false if no packet or last packet older than 1 second (also clears cache).
bool fc_mavlink_get_esc_telemetry(fc_mav_esc_telemetry_t *out);
// Force-clear cached ESC telem (stop / revoke / disarm / link-loss).
void fc_mavlink_invalidate_esc_telemetry(void);
void fc_mavlink_get_esc_telem_diag(fc_mav_esc_telem_diag_t *out);
uint32_t fc_mavlink_last_heartbeat_ms(void);
bool fc_mavlink_get_statustext(char *out, size_t out_len);
bool fc_mavlink_wait_ack(uint16_t command, uint8_t *result_out, int timeout_ms);

#ifdef __cplusplus
}
#endif

#endif
