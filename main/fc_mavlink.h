#ifndef FC_MAVLINK_H
#define FC_MAVLINK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MAVLINK_MSG_ID_HEARTBEAT            0
#define MAVLINK_MSG_ID_SET_MODE             11
#define MAVLINK_MSG_ID_ATTITUDE             30
#define MAVLINK_MSG_ID_SERVO_OUTPUT_RAW     36
#define MAVLINK_MSG_ID_RC_CHANNELS_OVERRIDE 70
#define MAVLINK_MSG_ID_COMMAND_LONG         76
#define MAVLINK_MSG_ID_COMMAND_ACK          77
#define MAVLINK_MSG_ID_STATUSTEXT           253
#define MAVLINK_MSG_ID_ESC_TELEMETRY_1_TO_4 11030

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
    uint32_t time_boot_ms;
} fc_mav_attitude_t;

// Actual mixer → ESC outputs (NOT the same as RC override throttle).
typedef struct {
    uint16_t servo[8];
    bool valid;
} fc_mav_servo_output_t;

// ArduPilot ESC_TELEMETRY_1_TO_4 (needs bidirectional DShot / ESC telem enabled).
// rpm[] is eRPM from the ESC (not mechanical RPM); divide by pole_pairs for mech RPM.
typedef struct {
    uint16_t rpm[4];
    uint16_t voltage_cV[4];
    uint16_t current_cA[4];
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
bool fc_mavlink_arm(bool arm);
bool fc_mavlink_disarm(void);
// MAV_CMD_COMPONENT_ARM_DISARM param2=21196 — force disarm even if airborne (motors cut).
bool fc_mavlink_force_disarm(void);
bool fc_mavlink_request_attitude(uint32_t interval_us);
bool fc_mavlink_request_servo_output_raw(uint32_t interval_us);
bool fc_mavlink_request_esc_telemetry(uint32_t interval_us);

bool fc_mavlink_get_heartbeat(fc_mav_heartbeat_t *out);
bool fc_mavlink_get_last_ack(fc_mav_command_ack_t *out);
bool fc_mavlink_get_attitude(fc_mav_attitude_t *out);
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
