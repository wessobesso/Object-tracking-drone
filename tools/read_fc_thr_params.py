#!/usr/bin/env python3
"""Read throttle-related ArduPilot params over MAVLink (USB)."""
from __future__ import annotations

import sys
import time

from pymavlink import mavutil

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM3"
BAUD = int(sys.argv[2]) if len(sys.argv) > 2 else 115200

NAMES = [
    "RC3_MIN",
    "RC3_MAX",
    "RC3_TRIM",
    "RC3_DZ",
    "RC1_MIN",
    "RC1_MAX",
    "RC1_TRIM",
    "RC2_MIN",
    "RC2_MAX",
    "RC2_TRIM",
    "RC4_MIN",
    "RC4_MAX",
    "RC4_TRIM",
    "RCMAP_ROLL",
    "RCMAP_PITCH",
    "RCMAP_THROTTLE",
    "RCMAP_YAW",
    "AHRS_ORIENTATION",
    "AHRS_TRIM_X",
    "AHRS_TRIM_Y",
    "AHRS_TRIM_Z",
    "FRAME_TYPE",
    "FRAME_CLASS",
    "MOT_SPIN_MIN",
    "MOT_SPIN_ARM",
    "MOT_SPIN_MAX",
    "MOT_THST_EXPO",
    "MOT_THST_HOVER",
    "MOT_PWM_MIN",
    "MOT_PWM_MAX",
    "FS_THR_ENABLE",
    "FS_THR_VALUE",
]


def norm_id(param_id) -> str:
    if isinstance(param_id, bytes):
        param_id = param_id.decode("ascii", errors="ignore")
    return param_id.split("\x00", 1)[0]


def main() -> int:
    print(f"Connecting {PORT} @ {BAUD}")
    m = mavutil.mavlink_connection(PORT, baud=BAUD)
    m.wait_heartbeat(timeout=15)
    print(f"Heartbeat sys={m.target_system} comp={m.target_component}")

    vals = {}
    for name in NAMES:
        m.mav.param_request_read_send(
            m.target_system, m.target_component, name.encode("ascii"), -1
        )
        deadline = time.time() + 4.0
        got = False
        while time.time() < deadline:
            msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
            if msg is None:
                continue
            pid = norm_id(msg.param_id)
            if pid == name:
                vals[name] = float(msg.param_value)
                print(f"{name} = {vals[name]}")
                got = True
                break
        if not got:
            print(f"{name} = TIMEOUT")

    # Derived guidance for ESP mapping
    rc_min = vals.get("RC3_MIN")
    rc_max = vals.get("RC3_MAX")
    rc_trim = vals.get("RC3_TRIM")
    spin_min = vals.get("MOT_SPIN_MIN")
    expo = vals.get("MOT_THST_EXPO")
    if rc_min is not None and rc_max is not None:
        span = rc_max - rc_min
        print("\n--- Derived ---")
        print(f"RC3 span = {span}")
        print(f"Suggested ESP 0% RC = {rc_min:.0f} (at/below RC3_MIN = zero stick)")
        # Stick fraction where thrust demand leaves zero is just above RC3_MIN.
        # Motor output floor from MOT_SPIN_MIN is on ESC side, not RC deadband.
        spin_arm = vals.get("MOT_SPIN_ARM")
        pwm_min = vals.get("MOT_PWM_MIN", 1000.0) or 1000.0
        pwm_max = vals.get("MOT_PWM_MAX", 2000.0) or 2000.0
        if spin_min is not None:
            esc_at_spin = pwm_min + spin_min * (pwm_max - pwm_min)
            print(f"Approx ESC µs at MOT_SPIN_MIN={spin_min}: {esc_at_spin:.0f}")
        if spin_arm is not None:
            esc_at_arm = pwm_min + spin_arm * (pwm_max - pwm_min)
            print(f"Approx ESC µs at MOT_SPIN_ARM={spin_arm}: {esc_at_arm:.0f}")
        if spin_min is not None and spin_arm is not None:
            gap = spin_min - spin_arm
            print(f"SPIN_ARM→SPIN_MIN gap={gap:.3f} (~{gap * (pwm_max - pwm_min):.0f} ESC µs)")
            if gap > 0.025:
                suggest = max(0.05, spin_min - 0.01)
                print(
                    f"WARNING: large idle→thrust jump. If desired, set MOT_SPIN_ARM≈{suggest:.2f} "
                    f"manually in Mission Planner (just below MOT_SPIN_MIN). "
                    f"ESP does not write this parameter."
                )
        if expo is not None:
            print(f"MOT_THST_EXPO={expo} (0=linear actuator map, ~0.65 default curved)")
        if rc_trim is not None:
            print(f"RC3_TRIM={rc_trim} (unused for RANGE throttle; mid is (min+max)/2)")
        print(f"No-dead-zone map: slider 0% -> {rc_min:.0f}, 100% -> choose <= {rc_max:.0f}")
        print(f"Stick% at 1280: {(1280 - rc_min) / span * 100:.1f}% of RC3 range")

    m.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
