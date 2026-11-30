#include "fc_mavlink.h"

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include <cstring>

static const char *TAG = "fc_mav";

static constexpr uart_port_t kUartPort = UART_NUM_1;
static constexpr size_t kUartBufSize = 4096;
static constexpr size_t kMaxPayload = 255;
static constexpr uint8_t kMavlinkStxV2 = 0xFD;

// CRC_EXTRA values from common.xml / ardupilotmega.xml
static constexpr uint8_t kCrcExtraHeartbeat = 50;
static constexpr uint8_t kCrcExtraSysStatus = 124;
static constexpr uint8_t kCrcExtraSetMode = 89;
static constexpr uint8_t kCrcExtraScaledImu = 170;
static constexpr uint8_t kCrcExtraAttitude = 39;
static constexpr uint8_t kCrcExtraLocalPositionNed = 185;
static constexpr uint8_t kCrcExtraServoOutputRaw = 222;
static constexpr uint8_t kCrcExtraVfrHud = 20;
static constexpr uint8_t kCrcExtraRcOverride = 124;
static constexpr uint8_t kCrcExtraCommandLong = 152;
static constexpr uint8_t kCrcExtraCommandAck = 143;
static constexpr uint8_t kCrcExtraEkfStatusReport = 71;
static constexpr uint8_t kCrcExtraExtendedSysState = 130;
static constexpr uint8_t kCrcExtraStatustext = 83;
static constexpr uint8_t kCrcExtraEscTelemetry1To4 = 144;

static bool s_ready = false;
static uint8_t s_seq = 0;
static SemaphoreHandle_t s_mutex = nullptr;

static fc_mav_heartbeat_t s_hb = {};
static bool s_hb_valid = false;
static uint32_t s_last_hb_ms = 0;

static fc_mav_command_ack_t s_ack = {};
static bool s_ack_valid = false;

static fc_mav_attitude_t s_att = {};
static bool s_att_valid = false;

static fc_mav_scaled_imu_t s_imu = {};
static fc_mav_vfr_hud_t s_vfr = {};
static fc_mav_local_position_ned_t s_lpos = {};
static fc_mav_ekf_status_t s_ekf = {};
static fc_mav_extended_sys_state_t s_ext = {};
static fc_mav_sys_status_t s_sys = {};

static fc_mav_servo_output_t s_servo = {};

static fc_mav_esc_telemetry_t s_esc = {};
static fc_mav_esc_telem_diag_t s_esc_diag = {};
static uint32_t s_esc_diag_last_log_ms = 0;

static char s_statustext[64] = {};
static bool s_statustext_valid = false;

static uint8_t s_rx_buf[kUartBufSize];
static size_t s_rx_len = 0;

static uint32_t now_ms() {
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

static uint16_t crc_accumulate(uint8_t data, uint16_t crcAccum) {
    uint8_t tmp = data ^ (uint8_t)(crcAccum & 0xFF);
    tmp ^= (tmp << 4);
    return (crcAccum >> 8) ^ ((uint16_t)tmp << 8) ^ ((uint16_t)tmp << 3) ^ ((uint16_t)tmp >> 4);
}

static uint16_t crc_calculate(const uint8_t *buf, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        crc = crc_accumulate(buf[i], crc);
    }
    return crc;
}

static void put_u16_le(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
}

static void put_u32_le(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
    p[2] = (uint8_t)((v >> 16) & 0xFF);
    p[3] = (uint8_t)((v >> 24) & 0xFF);
}

static void put_f32_le(uint8_t *p, float v) {
    uint32_t u;
    std::memcpy(&u, &v, sizeof(u));
    put_u32_le(p, u);
}

static uint16_t get_u16_le(const uint8_t *p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static int16_t get_i16_le(const uint8_t *p) {
    return (int16_t)get_u16_le(p);
}

static uint32_t get_u32_le(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static float get_f32_le(const uint8_t *p) {
    uint32_t u = get_u32_le(p);
    float f;
    std::memcpy(&f, &u, sizeof(f));
    return f;
}

static bool send_mavlink2(uint32_t msgid, const uint8_t *payload, uint8_t payload_len, uint8_t crc_extra) {
    if (!s_ready || !s_mutex) {
        return false;
    }

    uint8_t frame[12 + kMaxPayload + 2];
    const uint8_t incompat = 0;
    const uint8_t compat = 0;

    frame[0] = kMavlinkStxV2;
    frame[1] = payload_len;
    frame[2] = incompat;
    frame[3] = compat;
    frame[4] = s_seq++;
    frame[5] = FC_MAV_GCS_SYSID;
    frame[6] = FC_MAV_GCS_COMPID;
    frame[7] = (uint8_t)(msgid & 0xFF);
    frame[8] = (uint8_t)((msgid >> 8) & 0xFF);
    frame[9] = (uint8_t)((msgid >> 16) & 0xFF);
    if (payload_len > 0 && payload) {
        std::memcpy(&frame[10], payload, payload_len);
    }

    // CRC over bytes after STX through end of payload, then CRC_EXTRA
    uint16_t crc = crc_calculate(&frame[1], (size_t)(9 + payload_len));
    crc = crc_accumulate(crc_extra, crc);
    frame[10 + payload_len] = (uint8_t)(crc & 0xFF);
    frame[11 + payload_len] = (uint8_t)((crc >> 8) & 0xFF);

    const int total = 12 + payload_len;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    const int written = uart_write_bytes(kUartPort, (const char *)frame, total);
    xSemaphoreGive(s_mutex);
    return written == total;
}

static uint8_t crc_extra_for(uint32_t msgid) {
    switch (msgid) {
        case MAVLINK_MSG_ID_HEARTBEAT: return kCrcExtraHeartbeat;
        case MAVLINK_MSG_ID_SYS_STATUS: return kCrcExtraSysStatus;
        case MAVLINK_MSG_ID_SET_MODE: return kCrcExtraSetMode;
        case MAVLINK_MSG_ID_SCALED_IMU: return kCrcExtraScaledImu;
        case MAVLINK_MSG_ID_ATTITUDE: return kCrcExtraAttitude;
        case MAVLINK_MSG_ID_LOCAL_POSITION_NED: return kCrcExtraLocalPositionNed;
        case MAVLINK_MSG_ID_SERVO_OUTPUT_RAW: return kCrcExtraServoOutputRaw;
        case MAVLINK_MSG_ID_VFR_HUD: return kCrcExtraVfrHud;
        case MAVLINK_MSG_ID_RC_CHANNELS_OVERRIDE: return kCrcExtraRcOverride;
        case MAVLINK_MSG_ID_COMMAND_LONG: return kCrcExtraCommandLong;
        case MAVLINK_MSG_ID_COMMAND_ACK: return kCrcExtraCommandAck;
        case MAVLINK_MSG_ID_EKF_STATUS_REPORT: return kCrcExtraEkfStatusReport;
        case MAVLINK_MSG_ID_EXTENDED_SYS_STATE: return kCrcExtraExtendedSysState;
        case MAVLINK_MSG_ID_STATUSTEXT: return kCrcExtraStatustext;
        case MAVLINK_MSG_ID_ESC_TELEMETRY_1_TO_4: return kCrcExtraEscTelemetry1To4;
        default: return 0;
    }
}

static void handle_payload(uint32_t msgid, const uint8_t *payload, uint8_t len) {
    if (msgid == MAVLINK_MSG_ID_HEARTBEAT && len >= 9) {
        s_hb.type = payload[4];
        s_hb.autopilot = payload[5];
        s_hb.base_mode = payload[6];
        s_hb.custom_mode = get_u32_le(payload);
        s_hb.system_status = payload[7];
        s_hb.sysid = FC_MAV_FC_SYSID;
        s_hb.compid = FC_MAV_FC_COMPID;
        // Prefer FC heartbeats (ArduPilot), ignore our own / GCS echoes
        if (s_hb.autopilot == MAV_AUTOPILOT_ARDUPILOTMEGA) {
            s_hb_valid = true;
            s_last_hb_ms = now_ms();
        }
    } else if (msgid == MAVLINK_MSG_ID_COMMAND_ACK && len >= 3) {
        s_ack.command = get_u16_le(payload);
        s_ack.result = payload[2];
        s_ack_valid = true;
        ESP_LOGI(TAG, "COMMAND_ACK cmd=%u result=%u", s_ack.command, s_ack.result);
    } else if (msgid == MAVLINK_MSG_ID_ATTITUDE && len >= 28) {
        s_att.time_boot_ms = get_u32_le(payload);
        s_att.roll_rad = get_f32_le(payload + 4);
        s_att.pitch_rad = get_f32_le(payload + 8);
        s_att.yaw_rad = get_f32_le(payload + 12);
        s_att.rates_valid = false;
        if (len >= 28) {
            // Official ATTITUDE length is 28: angles + rollspeed/pitchspeed/yawspeed.
            s_att.rollspeed_rad_s = get_f32_le(payload + 16);
            s_att.pitchspeed_rad_s = get_f32_le(payload + 20);
            s_att.yawspeed_rad_s = get_f32_le(payload + 24);
            s_att.rates_valid = true;
        }
        s_att_valid = true;
    } else if (msgid == MAVLINK_MSG_ID_SCALED_IMU && len >= 22) {
        s_imu.time_boot_ms = get_u32_le(payload);
        s_imu.xacc_mG = get_i16_le(payload + 4);
        s_imu.yacc_mG = get_i16_le(payload + 6);
        s_imu.zacc_mG = get_i16_le(payload + 8);
        s_imu.xgyro_mrad_s = get_i16_le(payload + 10);
        s_imu.ygyro_mrad_s = get_i16_le(payload + 12);
        s_imu.zgyro_mrad_s = get_i16_le(payload + 14);
        s_imu.last_ms = now_ms();
        s_imu.valid = true;
    } else if (msgid == MAVLINK_MSG_ID_VFR_HUD && len >= 20) {
        s_vfr.airspeed_m_s = get_f32_le(payload + 0);
        s_vfr.groundspeed_m_s = get_f32_le(payload + 4);
        s_vfr.heading_deg = get_i16_le(payload + 8);
        s_vfr.throttle_pct = get_u16_le(payload + 10);
        s_vfr.alt_m = get_f32_le(payload + 12);
        s_vfr.climb_m_s = get_f32_le(payload + 16);
        s_vfr.last_ms = now_ms();
        s_vfr.valid = true;
    } else if (msgid == MAVLINK_MSG_ID_LOCAL_POSITION_NED && len >= 28) {
        // time_boot_ms, x, y, z, vx, vy, vz (NED meters / m/s)
        s_lpos.time_boot_ms = get_u32_le(payload + 0);
        s_lpos.x_m = get_f32_le(payload + 4);
        s_lpos.y_m = get_f32_le(payload + 8);
        s_lpos.z_m = get_f32_le(payload + 12);
        s_lpos.vx_m_s = get_f32_le(payload + 16);
        s_lpos.vy_m_s = get_f32_le(payload + 20);
        s_lpos.vz_m_s = get_f32_le(payload + 24);
        s_lpos.last_ms = now_ms();
        s_lpos.valid = true;
    } else if (msgid == MAVLINK_MSG_ID_EKF_STATUS_REPORT && len >= 22) {
        // MAVLink2 size-sort: 5× float then flags u16 (+ optional airspeed_variance).
        s_ekf.velocity_variance = get_f32_le(payload + 0);
        s_ekf.pos_horiz_variance = get_f32_le(payload + 4);
        s_ekf.pos_vert_variance = get_f32_le(payload + 8);
        s_ekf.compass_variance = get_f32_le(payload + 12);
        s_ekf.terrain_alt_variance = get_f32_le(payload + 16);
        s_ekf.flags = get_u16_le(payload + 20);
        s_ekf.last_ms = now_ms();
        s_ekf.valid = true;
    } else if (msgid == MAVLINK_MSG_ID_EXTENDED_SYS_STATE && len >= 2) {
        s_ext.vtol_state = payload[0];
        s_ext.landed_state = payload[1];
        s_ext.last_ms = now_ms();
        s_ext.valid = true;
    } else if (msgid == MAVLINK_MSG_ID_SYS_STATUS && len >= 19) {
        s_sys.sensors_present = get_u32_le(payload + 0);
        s_sys.sensors_enabled = get_u32_le(payload + 4);
        s_sys.sensors_health = get_u32_le(payload + 8);
        s_sys.load_pct = get_u16_le(payload + 12);
        s_sys.voltage_battery_mV = get_u16_le(payload + 14);
        s_sys.current_battery_cA = get_i16_le(payload + 16);
        s_sys.battery_remaining = (int8_t)payload[18];
        s_sys.last_ms = now_ms();
        s_sys.valid = true;
    } else if (msgid == MAVLINK_MSG_ID_SERVO_OUTPUT_RAW) {
        // MAVLink wire (size-sorted): time_usec u32 @0, servo1..8 u16 @4..18,
        // port u8 @20, servo9..16 extensions @21+. MAVLink2 truncates trailing
        // zero bytes, so a quad with only SERVO1–4 live is often len==12.
        // Need time_usec + servo1..4 (offsets 0..11) before accepting.
        if (len < 12) {
            return;
        }
        // Clear so omitted trailing channels are not treated as live outputs.
        for (int i = 0; i < 8; ++i) {
            s_servo.servo[i] = 0;
        }
        // servo1..4 at offsets 4,6,8,10 → motor_out[0..3]
        for (int i = 0; i < 4; ++i) {
            s_servo.servo[i] = get_u16_le(payload + 4 + i * 2);
        }
        // servo5..8 at 12,14,16,18 — only if both bytes are present in len.
        for (int i = 4; i < 8; ++i) {
            const uint8_t off = (uint8_t)(4 + i * 2);
            if ((uint8_t)(off + 1) >= len) {
                break;
            }
            s_servo.servo[i] = get_u16_le(payload + off);
        }
        s_servo.valid = true;
    } else if (msgid == MAVLINK_MSG_ID_ESC_TELEMETRY_1_TO_4) {
        // MAVLink2 size-sorted wire (CRC_EXTRA 144):
        //   voltage[4] @0, current[4] @8, totalcurrent[4] @16,
        //   rpm[4] @24, count[4] @32, temperature[4] @40  (LEN=44)
        // Trailing zero bytes are truncated — zero-pad before indexing.
        // Index i = AP ESC (i+1) = servo/motor output channel i (SERVO1..4),
        // not DO_MOTOR_TEST testing_order.
        s_esc_diag.rx_frames++;
        s_esc_diag.last_payload_len = len;
        s_esc_diag.last_rx_ms = now_ms();
        if (len < 26) {
            // Need voltage[..] + current[..] + totalcurrent[..] + rpm[0].
            s_esc_diag.rx_short++;
            ESP_LOGD(TAG, "ESC_TELEM short len=%u (need >=26 for rpm0)", (unsigned)len);
            return;
        }
        uint8_t full[44] = {};
        const uint8_t copy_n = (len > 44) ? 44 : len;
        std::memcpy(full, payload, copy_n);
        for (int i = 0; i < 4; ++i) {
            s_esc.voltage_cV[i] = get_u16_le(full + i * 2);
            s_esc.current_cA[i] = get_u16_le(full + 8 + i * 2);
            // rpm[i] at 24+2i — present only if wire len covers both bytes;
            // zero-pad already cleared absent trailing ESCs (true FC zeros).
            s_esc.rpm[i] = get_u16_le(full + 24 + i * 2);
            s_esc.count[i] = (len >= (uint8_t)(34 + i * 2))
                                 ? get_u16_le(full + 32 + i * 2)
                                 : 0;
            s_esc_diag.last_rpm[i] = s_esc.rpm[i];
            s_esc_diag.last_count[i] = s_esc.count[i];
        }
        s_esc.valid = true;
        s_esc.last_ms = now_ms();
        s_esc_diag.rx_accepted++;
        // Rate-limit: high-rate INFO logging stalls WiFi/HTTP (Link: NetworkError).
        const uint32_t tlog = now_ms();
        if ((tlog - s_esc_diag_last_log_ms) >= 1000u) {
            s_esc_diag_last_log_ms = tlog;
            ESP_LOGI(TAG,
                     "ESC_TELEM len=%u rpm=%u/%u/%u/%u count=%u/%u/%u/%u",
                     (unsigned)len,
                     (unsigned)s_esc.rpm[0], (unsigned)s_esc.rpm[1],
                     (unsigned)s_esc.rpm[2], (unsigned)s_esc.rpm[3],
                     (unsigned)s_esc.count[0], (unsigned)s_esc.count[1],
                     (unsigned)s_esc.count[2], (unsigned)s_esc.count[3]);
        }
    } else if (msgid == MAVLINK_MSG_ID_STATUSTEXT && len >= 51) {
        const char *text = (const char *)(payload + 1);
        size_t n = 0;
        while (n < 50 && text[n] != '\0') {
            ++n;
        }
        if (n >= sizeof(s_statustext)) {
            n = sizeof(s_statustext) - 1;
        }
        std::memcpy(s_statustext, text, n);
        s_statustext[n] = '\0';
        s_statustext_valid = true;
        ESP_LOGW(TAG, "STATUSTEXT: %s", s_statustext);
    }
}

static void parse_rx_buffer() {
    size_t i = 0;
    while (i < s_rx_len) {
        if (s_rx_buf[i] != kMavlinkStxV2) {
            ++i;
            continue;
        }
        if (i + 10 > s_rx_len) {
            break;
        }
        const uint8_t payload_len = s_rx_buf[i + 1];
        const size_t frame_len = (size_t)12 + payload_len;
        if (i + frame_len > s_rx_len) {
            break;
        }

        const uint32_t msgid = (uint32_t)s_rx_buf[i + 7]
                             | ((uint32_t)s_rx_buf[i + 8] << 8)
                             | ((uint32_t)s_rx_buf[i + 9] << 16);
        const uint8_t extra = crc_extra_for(msgid);
        uint16_t crc = crc_calculate(&s_rx_buf[i + 1], (size_t)(9 + payload_len));
        if (extra != 0) {
            crc = crc_accumulate(extra, crc);
        }
        const uint16_t rx_crc = get_u16_le(&s_rx_buf[i + 10 + payload_len]);
        if (extra != 0 && crc == rx_crc) {
            handle_payload(msgid, &s_rx_buf[i + 10], payload_len);
        } else if (msgid == MAVLINK_MSG_ID_ESC_TELEMETRY_1_TO_4) {
            s_esc_diag.rx_crc_fail++;
            ESP_LOGW(TAG, "ESC_TELEM CRC fail len=%u calc=%u rx=%u extra=%u",
                     (unsigned)payload_len, (unsigned)crc, (unsigned)rx_crc,
                     (unsigned)extra);
        }
        i += frame_len;
    }

    if (i > 0) {
        if (i < s_rx_len) {
            std::memmove(s_rx_buf, s_rx_buf + i, s_rx_len - i);
            s_rx_len -= i;
        } else {
            s_rx_len = 0;
        }
    }

    // Only hard-reset if nearly full (was /2 — dropped long ESC frames under load).
    if (s_rx_len > (kUartBufSize * 3) / 4) {
        s_rx_len = 0;
    }
}

bool fc_mavlink_init(int tx_gpio, int rx_gpio, int baud_rate) {
    if (s_ready) {
        return true;
    }
    if (!s_mutex) {
        s_mutex = xSemaphoreCreateMutex();
        if (!s_mutex) {
            return false;
        }
    }

    uart_config_t cfg = {};
    cfg.baud_rate = baud_rate;
    cfg.data_bits = UART_DATA_8_BITS;
    cfg.parity = UART_PARITY_DISABLE;
    cfg.stop_bits = UART_STOP_BITS_1;
    cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    cfg.source_clk = UART_SCLK_DEFAULT;

    if (uart_driver_install(kUartPort, kUartBufSize * 2, kUartBufSize, 0, nullptr, 0) != ESP_OK) {
        ESP_LOGE(TAG, "uart_driver_install failed");
        return false;
    }
    if (uart_param_config(kUartPort, &cfg) != ESP_OK) {
        uart_driver_delete(kUartPort);
        return false;
    }
    if (uart_set_pin(kUartPort, tx_gpio, rx_gpio, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) {
        uart_driver_delete(kUartPort);
        return false;
    }

    s_ready = true;
    s_seq = 0;
    s_rx_len = 0;
    s_hb_valid = false;
    s_ack_valid = false;
    s_att_valid = false;
    ESP_LOGI(TAG, "MAVLink2 UART ready TX=%d RX=%d baud=%d", tx_gpio, rx_gpio, baud_rate);
    return true;
}

void fc_mavlink_deinit(void) {
    if (!s_ready) {
        return;
    }
    uart_driver_delete(kUartPort);
    s_ready = false;
}

bool fc_mavlink_is_ready(void) {
    return s_ready;
}

void fc_mavlink_poll(void) {
    if (!s_ready) {
        return;
    }
    uint8_t tmp[256];
    while (true) {
        const int n = uart_read_bytes(kUartPort, tmp, sizeof(tmp), 0);
        if (n <= 0) {
            break;
        }
        if (s_rx_len + (size_t)n > sizeof(s_rx_buf)) {
            s_rx_len = 0;
        }
        std::memcpy(s_rx_buf + s_rx_len, tmp, (size_t)n);
        s_rx_len += (size_t)n;
        parse_rx_buffer();
    }

    // Periodic ESC telem diagnostics (every 5 s) — visible on COM9 monitor.
    const uint32_t t = now_ms();
    if (t - s_esc_diag_last_log_ms >= 5000u) {
        s_esc_diag_last_log_ms = t;
        const uint32_t age = (s_esc_diag.last_rx_ms && t >= s_esc_diag.last_rx_ms)
                                 ? (t - s_esc_diag.last_rx_ms)
                                 : 0xFFFFFFFFu;
        ESP_LOGI(TAG,
                 "ESC_DIAG frames=%u ok=%u short=%u crc_fail=%u expire=%u "
                 "last_len=%u age_ms=%u rpm=%u/%u/%u/%u valid=%d",
                 (unsigned)s_esc_diag.rx_frames,
                 (unsigned)s_esc_diag.rx_accepted,
                 (unsigned)s_esc_diag.rx_short,
                 (unsigned)s_esc_diag.rx_crc_fail,
                 (unsigned)s_esc_diag.expire_count,
                 (unsigned)s_esc_diag.last_payload_len,
                 (unsigned)age,
                 (unsigned)s_esc_diag.last_rpm[0], (unsigned)s_esc_diag.last_rpm[1],
                 (unsigned)s_esc_diag.last_rpm[2], (unsigned)s_esc_diag.last_rpm[3],
                 (int)s_esc.valid);
    }
}

bool fc_mavlink_send_heartbeat(void) {
    uint8_t p[9] = {};
    // custom_mode u32 = 0
    p[4] = MAV_TYPE_GCS;
    p[5] = MAV_AUTOPILOT_INVALID;
    p[6] = 0; // base_mode
    p[7] = MAV_STATE_ACTIVE;
    p[8] = 3; // mavlink_version
    return send_mavlink2(MAVLINK_MSG_ID_HEARTBEAT, p, 9, kCrcExtraHeartbeat);
}

bool fc_mavlink_send_command_long(uint16_t command,
                                  float p1, float p2, float p3, float p4,
                                  float p5, float p6, float p7) {
    uint8_t p[33] = {};
    put_f32_le(p + 0, p1);
    put_f32_le(p + 4, p2);
    put_f32_le(p + 8, p3);
    put_f32_le(p + 12, p4);
    put_f32_le(p + 16, p5);
    put_f32_le(p + 20, p6);
    put_f32_le(p + 24, p7);
    put_u16_le(p + 28, command);
    p[30] = FC_MAV_FC_SYSID;
    p[31] = FC_MAV_FC_COMPID;
    p[32] = 0; // confirmation
    s_ack_valid = false;
    return send_mavlink2(MAVLINK_MSG_ID_COMMAND_LONG, p, 33, kCrcExtraCommandLong);
}

bool fc_mavlink_motor_test(uint8_t motor_seq,
                           uint8_t throttle_type,
                           float throttle_value,
                           float timeout_sec) {
    return fc_mavlink_send_command_long(
        MAV_CMD_DO_MOTOR_TEST,
        (float)motor_seq,
        (float)throttle_type,
        throttle_value,
        timeout_sec,
        0.0f, 0.0f, 0.0f);
}

bool fc_mavlink_motor_test_stop(void) {
    return fc_mavlink_motor_test(1, MOTOR_TEST_THROTTLE_PWM, 1000.0f, 0.0f);
}

bool fc_mavlink_rc_override(uint16_t roll, uint16_t pitch,
                            uint16_t throttle, uint16_t yaw) {
    // RCMAP default AETR: chan1=roll, chan2=pitch, chan3=throttle, chan4=yaw
    uint8_t p[18] = {};
    put_u16_le(p + 0, roll);
    put_u16_le(p + 2, pitch);
    put_u16_le(p + 4, throttle);
    put_u16_le(p + 6, yaw);
    put_u16_le(p + 8, 0);  // chan5 ignore
    put_u16_le(p + 10, 0); // chan6 ignore
    put_u16_le(p + 12, 0); // chan7 ignore
    put_u16_le(p + 14, 0); // chan8 ignore
    p[16] = FC_MAV_FC_SYSID;
    p[17] = FC_MAV_FC_COMPID;
    return send_mavlink2(MAVLINK_MSG_ID_RC_CHANNELS_OVERRIDE, p, 18, kCrcExtraRcOverride);
}

bool fc_mavlink_set_mode_stabilize(void) {
    // Prefer COMMAND_LONG DO_SET_MODE (widely ACKed); also send SET_MODE for compatibility.
    uint8_t p[6] = {};
    p[0] = FC_MAV_FC_SYSID;
    p[1] = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;
    put_u32_le(p + 2, COPTER_MODE_STABILIZE);
    (void)send_mavlink2(MAVLINK_MSG_ID_SET_MODE, p, 6, kCrcExtraSetMode);

    return fc_mavlink_send_command_long(
        MAV_CMD_DO_SET_MODE,
        (float)MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        (float)COPTER_MODE_STABILIZE,
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
}

bool fc_mavlink_set_mode_loiter(void) {
    // Native GPS/EKF position-hold mode. RC1/RC2 are velocity sticks (neutral = hold).
    uint8_t p[6] = {};
    p[0] = FC_MAV_FC_SYSID;
    p[1] = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;
    put_u32_le(p + 2, COPTER_MODE_LOITER);
    (void)send_mavlink2(MAVLINK_MSG_ID_SET_MODE, p, 6, kCrcExtraSetMode);

    return fc_mavlink_send_command_long(
        MAV_CMD_DO_SET_MODE,
        (float)MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        (float)COPTER_MODE_LOITER,
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
}

bool fc_mavlink_set_mode_land(void) {
    // Request ArduCopter LAND mode (custom_mode = 9) without disarming in flight.
    uint8_t p[6] = {};
    p[0] = FC_MAV_FC_SYSID;
    p[1] = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;
    put_u32_le(p + 2, COPTER_MODE_LAND);
    (void)send_mavlink2(MAVLINK_MSG_ID_SET_MODE, p, 6, kCrcExtraSetMode);

    return fc_mavlink_send_command_long(
        MAV_CMD_DO_SET_MODE,
        (float)MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        (float)COPTER_MODE_LAND,
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
}

bool fc_mavlink_arm(bool arm) {
    return fc_mavlink_send_command_long(
        MAV_CMD_COMPONENT_ARM_DISARM,
        arm ? 1.0f : 0.0f,
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
}

bool fc_mavlink_disarm(void) {
    return fc_mavlink_arm(false);
}

bool fc_mavlink_force_disarm(void) {
    // ArduCopter: param2=21196 bypasses "must be landed" check (emergency motor kill).
    return fc_mavlink_send_command_long(
        MAV_CMD_COMPONENT_ARM_DISARM,
        0.0f,
        21196.0f,
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
}

bool fc_mavlink_request_attitude(uint32_t interval_us) {
    return fc_mavlink_send_command_long(
        MAV_CMD_SET_MESSAGE_INTERVAL,
        (float)MAVLINK_MSG_ID_ATTITUDE,
        (float)interval_us,
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
}

bool fc_mavlink_request_servo_output_raw(uint32_t interval_us) {
    return fc_mavlink_send_command_long(
        MAV_CMD_SET_MESSAGE_INTERVAL,
        (float)MAVLINK_MSG_ID_SERVO_OUTPUT_RAW,
        (float)interval_us,
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
}

bool fc_mavlink_request_esc_telemetry(uint32_t interval_us) {
    return fc_mavlink_send_command_long(
        MAV_CMD_SET_MESSAGE_INTERVAL,
        (float)MAVLINK_MSG_ID_ESC_TELEMETRY_1_TO_4,
        (float)interval_us,
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
}

bool fc_mavlink_request_scaled_imu(uint32_t interval_us) {
    return fc_mavlink_send_command_long(
        MAV_CMD_SET_MESSAGE_INTERVAL,
        (float)MAVLINK_MSG_ID_SCALED_IMU,
        (float)interval_us,
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
}

bool fc_mavlink_request_vfr_hud(uint32_t interval_us) {
    return fc_mavlink_send_command_long(
        MAV_CMD_SET_MESSAGE_INTERVAL,
        (float)MAVLINK_MSG_ID_VFR_HUD,
        (float)interval_us,
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
}

bool fc_mavlink_request_extended_sys_state(uint32_t interval_us) {
    return fc_mavlink_send_command_long(
        MAV_CMD_SET_MESSAGE_INTERVAL,
        (float)MAVLINK_MSG_ID_EXTENDED_SYS_STATE,
        (float)interval_us,
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
}

bool fc_mavlink_request_sys_status(uint32_t interval_us) {
    return fc_mavlink_send_command_long(
        MAV_CMD_SET_MESSAGE_INTERVAL,
        (float)MAVLINK_MSG_ID_SYS_STATUS,
        (float)interval_us,
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
}

bool fc_mavlink_request_local_position_ned(uint32_t interval_us) {
    return fc_mavlink_send_command_long(
        MAV_CMD_SET_MESSAGE_INTERVAL,
        (float)MAVLINK_MSG_ID_LOCAL_POSITION_NED,
        (float)interval_us,
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
}

bool fc_mavlink_request_ekf_status_report(uint32_t interval_us) {
    return fc_mavlink_send_command_long(
        MAV_CMD_SET_MESSAGE_INTERVAL,
        (float)MAVLINK_MSG_ID_EKF_STATUS_REPORT,
        (float)interval_us,
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
}

bool fc_mavlink_get_heartbeat(fc_mav_heartbeat_t *out) {
    if (!out || !s_hb_valid) {
        return false;
    }
    *out = s_hb;
    return true;
}

bool fc_mavlink_get_last_ack(fc_mav_command_ack_t *out) {
    if (!out || !s_ack_valid) {
        return false;
    }
    *out = s_ack;
    return true;
}

bool fc_mavlink_get_attitude(fc_mav_attitude_t *out) {
    if (!out || !s_att_valid) {
        return false;
    }
    *out = s_att;
    return true;
}

bool fc_mavlink_get_scaled_imu(fc_mav_scaled_imu_t *out) {
    if (!out || !s_imu.valid) {
        return false;
    }
    if ((now_ms() - s_imu.last_ms) > 500u) {
        s_imu.valid = false;
        return false;
    }
    *out = s_imu;
    return true;
}

bool fc_mavlink_get_vfr_hud(fc_mav_vfr_hud_t *out) {
    if (!out || !s_vfr.valid) {
        return false;
    }
    if ((now_ms() - s_vfr.last_ms) > 1000u) {
        s_vfr.valid = false;
        return false;
    }
    *out = s_vfr;
    return true;
}

bool fc_mavlink_get_local_position_ned(fc_mav_local_position_ned_t *out) {
    if (!out || !s_lpos.valid) {
        return false;
    }
    if ((now_ms() - s_lpos.last_ms) > 500u) {
        s_lpos.valid = false;
        return false;
    }
    *out = s_lpos;
    return true;
}

bool fc_mavlink_get_ekf_status(fc_mav_ekf_status_t *out) {
    if (!out || !s_ekf.valid) {
        return false;
    }
    if ((now_ms() - s_ekf.last_ms) > 2000u) {
        s_ekf.valid = false;
        return false;
    }
    *out = s_ekf;
    return true;
}

bool fc_mavlink_get_extended_sys_state(fc_mav_extended_sys_state_t *out) {
    if (!out || !s_ext.valid) {
        return false;
    }
    if ((now_ms() - s_ext.last_ms) > 2000u) {
        s_ext.valid = false;
        return false;
    }
    *out = s_ext;
    return true;
}

bool fc_mavlink_get_sys_status(fc_mav_sys_status_t *out) {
    if (!out || !s_sys.valid) {
        return false;
    }
    if ((now_ms() - s_sys.last_ms) > 2000u) {
        s_sys.valid = false;
        return false;
    }
    *out = s_sys;
    return true;
}

bool fc_mavlink_get_servo_output(fc_mav_servo_output_t *out) {
    if (!out || !s_servo.valid) {
        return false;
    }
    *out = s_servo;
    return true;
}

bool fc_mavlink_get_esc_telemetry(fc_mav_esc_telemetry_t *out) {
    if (!out || !s_esc.valid) {
        return false;
    }
    // Freshness: drop cache after 1 s without a new ESC_TELEMETRY packet.
    if ((now_ms() - s_esc.last_ms) > 1000u) {
        s_esc.valid = false;
        s_esc_diag.expire_count++;
        for (int i = 0; i < 4; ++i) {
            s_esc.rpm[i] = 0;
            s_esc.voltage_cV[i] = 0;
            s_esc.current_cA[i] = 0;
        }
        return false;
    }
    *out = s_esc;
    return true;
}

void fc_mavlink_invalidate_esc_telemetry(void) {
    s_esc.valid = false;
    s_esc.last_ms = 0;
    for (int i = 0; i < 4; ++i) {
        s_esc.rpm[i] = 0;
        s_esc.voltage_cV[i] = 0;
        s_esc.current_cA[i] = 0;
        s_esc.count[i] = 0;
    }
}

void fc_mavlink_get_esc_telem_diag(fc_mav_esc_telem_diag_t *out) {
    if (!out) {
        return;
    }
    *out = s_esc_diag;
}

uint32_t fc_mavlink_last_heartbeat_ms(void) {
    return s_last_hb_ms;
}

bool fc_mavlink_get_statustext(char *out, size_t out_len) {
    if (!out || out_len == 0 || !s_statustext_valid) {
        return false;
    }
    std::strncpy(out, s_statustext, out_len - 1);
    out[out_len - 1] = '\0';
    return true;
}

bool fc_mavlink_wait_ack(uint16_t command, uint8_t *result_out, int timeout_ms) {
    const uint32_t start = now_ms();
    while ((int)(now_ms() - start) < timeout_ms) {
        fc_mavlink_poll();
        if (s_ack_valid && s_ack.command == command) {
            if (result_out) {
                *result_out = s_ack.result;
            }
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return false;
}
