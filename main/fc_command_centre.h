#ifndef FC_COMMAND_CENTRE_H
#define FC_COMMAND_CENTRE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FC_MOTOR_COUNT 4
#define FC_MOTOR_MIN   1000
#define FC_MOTOR_MAX   2000

// Freenove ESP32-S3-WROOM camera uses GPIO17/18 (Y8/Y7).
//   ESP32 GPIO1 (TX) → FC RX3
//   ESP32 GPIO2 (RX) → FC TX3
#define FC_UART_TX_GPIO 1
#define FC_UART_RX_GPIO 2
#define FC_UART_BAUD    115200

// RC PWM mapping for RC_CHANNELS_OVERRIDE (ArduPilot microseconds).
#define FC_RC_PWM_MIN       1000
#define FC_RC_PWM_TRIM      1500  // roll/pitch/yaw neutral (not throttle trim)
#define FC_RC_PWM_MAX       2000

// Live FC read (COM3 / ArduPilot USB) via tools/read_fc_thr_params.py:
//   RC3_MIN=1100  RC3_MAX=1900  RC3_TRIM=1500  RC3_DZ=30
//   RCMAP_THROTTLE=3  MOT_SPIN_MIN=0.15  MOT_SPIN_ARM=0.07  MOT_THST_EXPO=0.65
// Stick control_in stays 0 while PWM is within RC3_DZ of RC3_MIN (1100..1130).
// Throttle command uses 0.1% units (0..1000): Motor Test has ~1000 µs steps;
// the old 0–100%→1131–1280 map had only ~149 µs for 99 steps (~1.5 µs/%).
// Map 0 → RC3_MIN (GROUND_IDLE / MOT_SPIN_ARM).
// 1–1000 → linear ACTIVE..FLIGHT_MAX (= RC3_MAX): full configured stick range.
// Slider 100% = full RC3 stick, NOT "100% motor thrust" (AP thrust/mix still apply).
// Symmetric slew so raise/lower track similarly. ESP never writes MOT_*.
#define FC_RC3_MIN             1100
#define FC_RC3_MAX             1900
#define FC_RC3_TRIM            1500
#define FC_RC3_DZ              30
#define FC_RC_THR_ZERO         FC_RC3_MIN
#define FC_RC_THR_ACTIVE       (FC_RC3_MIN + FC_RC3_DZ + 1)  /* 1131: first non-zero stick */
#define FC_RC_THR_FLIGHT_MAX   FC_RC3_MAX  /* 1900: full verified RC3_MAX stick */
#define FC_RC_THR_SLEW_UP_US   15    /* @20 Hz ≈ 300 µs/s */
#define FC_RC_THR_SLEW_DOWN_US 15
#define FC_THR_PERMILLE_MAX    1000  /* 0.1% units: 1000 = 100% stick */

// Motor-test command scale (permille). 1000 = 1.0. Applied only to DO_MOTOR_TEST
// PWM: out = MIN + (cmd-MIN)*scale/1000. Does NOT affect STABILIZE RC mixing
// (ArduPilot mixer remains authoritative in flight — match RPM via ESC config).
// Defaults: M1–M3 = 1000 (1.00×), M4 = 600 (0.60×) for replacement-motor bench.
#define FC_MOTOR_SCALE_MIN     500   /* 0.50× */
#define FC_MOTOR_SCALE_MAX     1500  /* 1.50× */
#define FC_MOTOR_SCALE_UNITY   1000
#define FC_MOTOR_SCALE_M4_DEFAULT  600  /* 0.60× */

typedef struct {
    bool uart_ready;
    bool fc_connected;
    bool fc_armed;
    bool motor_test_enabled;
    bool flight_enabled;      // STABILIZE RC-override session authorized
    bool msp_arming_allowed;  // web JSON compat (= motor-test allowed)
    bool motors_allowed;
    char fc_variant[5];       // "AP" when ArduPilot heartbeat seen
    char flight_mode[16];     // e.g. "STABILIZE"
    uint16_t motors[FC_MOTOR_COUNT];       // logical motor-test commands (pre-scale)
    uint16_t motors_sent[FC_MOTOR_COUNT];  // PWM actually sent to DO_MOTOR_TEST
    uint16_t motor_scale[FC_MOTOR_COUNT];  // permille scales (1000 = unity)
    uint16_t motor_out[FC_MOTOR_COUNT];    // live SERVO_OUTPUT_RAW (mixer→ESC)
    uint16_t esc_rpm[FC_MOTOR_COUNT];      // live eRPM (0 if telem stale/missing)
    bool esc_telem_valid;                  // true only if ESC telem packet <1 s old
    // Calibration samples tagged with the logical cmd used when captured.
    // Cleared when live telem expires and on stop/revoke/disarm/link-loss.
    uint16_t rpm_sample_rpm[FC_MOTOR_COUNT];
    uint16_t rpm_sample_logical[FC_MOTOR_COUNT];
    bool rpm_sample_valid[FC_MOTOR_COUNT];
    uint16_t rc_thr_pwm;                   // RC collective we are sending
    uint16_t throttle_pct;    // 0–1000 commanded pilot throttle (0.1% units)
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    uint32_t last_ok_ms;
    char status_text[96];
} fc_command_status_t;

bool fc_command_centre_start(void);
void fc_command_centre_get_status(fc_command_status_t *out);

// Props-off motor test via ArduPilot MAV_CMD_DO_MOTOR_TEST.
bool fc_command_centre_set_motor_test(bool enable);
bool fc_command_centre_set_motors(const uint16_t motors[FC_MOTOR_COUNT]);
bool fc_command_centre_set_motor_scales(const uint16_t scales[FC_MOTOR_COUNT]);
bool fc_command_centre_stop_motors(void);

// Stabilized flight (STABILIZE + RC_CHANNELS_OVERRIDE). Mutual exclusion with motor test.
bool fc_command_centre_set_flight(bool enable);
// pct: 0–1000 in 0.1% units (1000 = 100%).
bool fc_command_centre_set_throttle(uint16_t pct);
bool fc_command_centre_arm(bool arm);

// Stop motor test / zero throttle and request disarm.
bool fc_command_centre_disarm(void);

#ifdef __cplusplus
}
#endif

#endif
