#!/usr/bin/env python3
"""
LibreWolf / Firefox Native Messaging host for GreenLaserDetection.

- Communicates with the WebExtension over stdio using 4-byte LE length-prefixed JSON.
- Reads USB FrSky Taranis axes locally via pygame/SDL (headless, background-safe).
- Relays raw axes + host-computed RC1-4 preview back to the ESP UI for mapping/calibration.
- Never transmits to the ESP until explicit channel mapping and host-verified neutral R/P/Y
  + low-throttle calibration are confirmed.
- POSTs mapped controls directly to http://<ESP_IP>/api/auto/pilot at 20 Hz.
- No listening localhost port, no TLS/HTTPS, no auto-arm.
"""

from __future__ import annotations

import http.client
import ipaddress
import json
import math
import os
import queue
import struct
import sys
import threading
import time
from typing import Any, Dict, List, Optional, Tuple

# Ensure headless SDL joystick reading without focus/visibility gating.
os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
os.environ.setdefault("SDL_AUDIODRIVER", "dummy")
os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1")
os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")

import pygame  # noqa: E402

MAX_NATIVE_FRAME_BYTES = 65536
TICK_PERIOD_S = 0.05  # 20 Hz
# Keep one synchronous request attempt short enough that it cannot consume the
# ESP's 400 ms pilot-input freshness window. The next 20 Hz tick is the retry.
ESP_HTTP_TIMEOUT_S = 0.10
NEUTRAL_BAND_US = 40
THR_LOW_MAX_PERMILLE = 50  # 5.0% of 0..1000 full throttle range
PREFERRED_DEVICE_TOKENS = ("taranis", "frsky", "opentx", "edgetx", "radiomaster", "jumper")


def _parse_esp_ip() -> str:
    raw = os.environ.get("GLD_ESP_IP", "192.168.4.1").strip()
    if len(sys.argv) >= 2 and sys.argv[1].strip():
        raw = sys.argv[1].strip()
    try:
        ip = ipaddress.IPv4Address(raw)
        return str(ip)
    except ValueError:
        return "192.168.4.1"


def _is_strict_int(val: Any) -> bool:
    return isinstance(val, int) and not isinstance(val, bool)


def _clamp_axis(val: float) -> float:
    if not math.isfinite(val):
        return 0.0
    if val < -1.0:
        return -1.0
    if val > 1.0:
        return 1.0
    return val


def _axis_to_pwm(val: float, invert: bool) -> int:
    x = -_clamp_axis(val) if invert else _clamp_axis(val)
    pwm = int(round(1500.0 + x * 500.0))
    return max(1000, min(2000, pwm))


def _axis_to_thr(val: float, invert: bool) -> int:
    x = -_clamp_axis(val) if invert else _clamp_axis(val)
    thr = int(round((x + 1.0) * 500.0))
    return max(0, min(1000, thr))


class NativeMessenger:
    """Thread-safe Firefox Native Messaging stdio framing."""

    def __init__(self) -> None:
        self._stdout = sys.stdout.buffer
        self._stdin = sys.stdin.buffer
        self._write_lock = threading.Lock()

    def send(self, obj: Dict[str, Any]) -> bool:
        try:
            payload = json.dumps(obj, separators=(",", ":")).encode("utf-8")
            if len(payload) > MAX_NATIVE_FRAME_BYTES:
                return False
            header = struct.pack("<I", len(payload))
            with self._write_lock:
                self._stdout.write(header)
                self._stdout.write(payload)
                self._stdout.flush()
            return True
        except OSError:
            return False

    def read_one(self) -> Tuple[Optional[Dict[str, Any]], Optional[str]]:
        """Returns (msg, err). (None, None) indicates clean EOF."""
        raw_len = self._stdin.read(4)
        if not raw_len:
            return None, None
        if len(raw_len) < 4:
            return None, "Truncated native framing header"
        (length,) = struct.unpack("<I", raw_len)
        if length == 0 or length > MAX_NATIVE_FRAME_BYTES:
            return None, f"Invalid native frame length: {length}"
        body = self._stdin.read(length)
        if len(body) < length:
            return None, "Truncated native frame payload"
        try:
            parsed = json.loads(body.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError) as exc:
            return None, f"Invalid JSON frame: {exc}"
        if not isinstance(parsed, dict):
            return None, "Native message must be a JSON object"
        return parsed, None


class EspPilotClient:
    """Persistent HTTP client restricted strictly to http://<esp_ip>/api/auto/pilot."""

    def __init__(self, esp_ip: str) -> None:
        self._esp_ip = esp_ip
        self._conn: Optional[http.client.HTTPConnection] = None

    def _close(self) -> None:
        if self._conn is not None:
            try:
                self._conn.close()
            except Exception:
                pass
            self._conn = None

    def post_pilot(
        self, connected: bool, roll_pwm: int, pitch_pwm: int, yaw_pwm: int, thr_pct: int
    ) -> Tuple[bool, str]:
        body = json.dumps(
            {
                "connected": bool(connected),
                "roll_pwm": int(roll_pwm),
                "pitch_pwm": int(pitch_pwm),
                "yaw_pwm": int(yaw_pwm),
                "thr_pct": int(thr_pct),
            },
            separators=(",", ":"),
        ).encode("utf-8")
        headers = {
            "Content-Type": "application/json",
            "Content-Length": str(len(body)),
            "Connection": "keep-alive",
        }
        try:
            if self._conn is None:
                self._conn = http.client.HTTPConnection(
                    self._esp_ip, 80, timeout=ESP_HTTP_TIMEOUT_S
                )
            self._conn.request("POST", "/api/auto/pilot", body=body, headers=headers)
            resp = self._conn.getresponse()
            raw = resp.read(256)
            if 200 <= resp.status < 300:
                return True, "OK"
            err_txt = raw.decode("utf-8", errors="replace").strip()
            return False, f"HTTP {resp.status}: {err_txt[:80]}"
        except Exception as exc:
            self._close()
            # Control packets arrive continuously; retry on the next joystick
            # tick instead of blocking here and starving the ESP watchdog.
            return False, f"ESP unreachable: {exc}"

    def close(self) -> None:
        self._close()


class TaranisBridgeHost:
    def __init__(self, esp_ip: str) -> None:
        self._esp_ip = esp_ip
        self._messenger = NativeMessenger()
        self._esp = EspPilotClient(esp_ip)
        self._cmd_queue: "queue.Queue[Optional[Dict[str, Any]]]" = queue.Queue()
        self._running = True

        # Single-device binding state
        self._joy: Optional[pygame.joystick.Joystick] = None
        self._bound_guid: Optional[str] = None
        self._bound_name: str = ""
        self._preferred_index: Optional[int] = None
        self._axis_count: int = 0
        self._button_count: int = 0

        # Axis mapping & TX confirmation state
        self._map: Optional[Dict[str, Any]] = None
        self._tx_confirmed: bool = False
        self._was_tx: bool = False
        self._last_esp_ok: bool = False
        self._last_esp_msg: str = ""
        self._last_device_scan_s: float = 0.0

    def _stdin_reader_thread(self) -> None:
        while self._running:
            msg, err = self._messenger.read_one()
            if err is not None:
                self._messenger.send({"type": "error", "error": err})
                continue
            if msg is None:
                # Clean EOF: browser or extension closed port.
                self._cmd_queue.put(None)
                return
            self._cmd_queue.put(msg)

    def _send_esp_disconnect(self) -> None:
        if self._was_tx:
            self._was_tx = False
            self._esp.post_pilot(False, 1500, 1500, 1500, 0)

    def _lock_tx(self, reason: str) -> None:
        self._tx_confirmed = False
        self._send_esp_disconnect()
        self._messenger.send(
            {
                "type": "host_status",
                "host_connected": True,
                "tx_active": False,
                "message": reason,
            }
        )

    def _unbind_joystick(self, reason: str) -> None:
        if self._joy is not None:
            try:
                self._joy.quit()
            except Exception:
                pass
            self._joy = None
        self._axis_count = 0
        self._button_count = 0
        self._bound_guid = None
        self._bound_name = ""
        self._lock_tx(reason)

    def _list_and_bind_joystick(self) -> List[Dict[str, Any]]:
        count = pygame.joystick.get_count()
        devices: List[Dict[str, Any]] = []
        for idx in range(count):
            try:
                j = pygame.joystick.Joystick(idx)
                name = j.get_name() or f"Joystick {idx}"
                guid = j.get_guid() if hasattr(j, "get_guid") else f"idx:{idx}"
                axes = j.get_numaxes()
                buttons = j.get_numbuttons()
                devices.append({"index": idx, "name": name, "guid": guid, "axes": axes, "buttons": buttons})
            except Exception:
                continue

        # Verify currently bound joystick is still present & matches GUID.
        if self._joy is not None:
            still_present = False
            for d in devices:
                if d["guid"] == self._bound_guid and d["axes"] >= 4:
                    still_present = True
                    break
            if not still_present:
                self._unbind_joystick("Bound USB controller disconnected")
            else:
                return devices

        # Bind to the single expected device.
        target_idx: Optional[int] = None
        if self._preferred_index is not None:
            for d in devices:
                if d["index"] == self._preferred_index and d["axes"] >= 4:
                    target_idx = d["index"]
                    break
        if target_idx is None:
            # Prefer FrSky/Taranis/OpenTX/EdgeTX if present.
            for d in devices:
                low = d["name"].lower()
                if d["axes"] >= 4 and any(tok in low for tok in PREFERRED_DEVICE_TOKENS):
                    target_idx = d["index"]
                    break
        if target_idx is None:
            # Otherwise bind only if there is a single >=4-axis joystick connected.
            eligible = [d for d in devices if d["axes"] >= 4]
            if len(eligible) == 1:
                target_idx = eligible[0]["index"]

        if target_idx is not None:
            try:
                j = pygame.joystick.Joystick(target_idx)
                j.init()
                self._joy = j
                self._bound_name = j.get_name() or f"Joystick {target_idx}"
                self._bound_guid = j.get_guid() if hasattr(j, "get_guid") else f"idx:{target_idx}"
                self._axis_count = j.get_numaxes()
                self._button_count = j.get_numbuttons()
                self._tx_confirmed = False
                self._messenger.send(
                    {
                        "type": "host_status",
                        "host_connected": True,
                        "device_connected": True,
                        "device_name": self._bound_name,
                        "device_guid": self._bound_guid,
                        "axis_count": self._axis_count,
                        "button_count": self._button_count,
                        "devices": devices,
                        "tx_active": False,
                        "message": f"Bound to {self._bound_name} — map & confirm neutral + low thr",
                    }
                )
            except Exception as exc:
                self._unbind_joystick(f"Failed to open joystick: {exc}")

        return devices

    def _validate_map(self, m: Any) -> Tuple[Optional[Dict[str, Any]], Optional[str]]:
        if not isinstance(m, dict):
            return None, "Map must be an object"
        if self._joy is None or self._axis_count < 4:
            return None, "No >=4-axis USB controller bound"
        ch_keys = ("roll", "pitch", "throttle", "yaw")
        inv_keys = ("inv_roll", "inv_pitch", "inv_throttle", "inv_yaw")
        seen = set()
        clean: Dict[str, Any] = {}
        for k in ch_keys:
            v = m.get(k)
            if not _is_strict_int(v):
                return None, f"Map field '{k}' must be an integer"
            if v < 0 or v >= self._axis_count:
                return None, f"Map field '{k}'={v} out of range 0..{self._axis_count - 1}"
            if v in seen:
                return None, f"Duplicate axis index {v} in map"
            seen.add(v)
            clean[k] = v
        for k in inv_keys:
            v = m.get(k)
            if not isinstance(v, bool):
                return None, f"Map field '{k}' must be a boolean"
            clean[k] = v
        return clean, None

    def _read_raw_axes(self) -> List[float]:
        if self._joy is None:
            return []
        try:
            n = min(16, self._joy.get_numaxes())
            return [_clamp_axis(float(self._joy.get_axis(i))) for i in range(n)]
        except Exception:
            self._unbind_joystick("USB controller read error")
            return []

    def _read_buttons(self) -> List[bool]:
        if self._joy is None:
            return []
        try:
            n = min(32, self._joy.get_numbuttons())
            return [bool(self._joy.get_button(i)) for i in range(n)]
        except Exception:
            self._unbind_joystick("USB controller button read error")
            return []

    def _compute_channels(
        self, raw_axes: List[float]
    ) -> Optional[Tuple[int, int, int, int, bool, bool]]:
        if self._map is None or not raw_axes:
            return None
        r_idx = self._map["roll"]
        p_idx = self._map["pitch"]
        t_idx = self._map["throttle"]
        y_idx = self._map["yaw"]
        if max(r_idx, p_idx, t_idx, y_idx) >= len(raw_axes):
            return None
        r = _axis_to_pwm(raw_axes[r_idx], self._map["inv_roll"])
        p = _axis_to_pwm(raw_axes[p_idx], self._map["inv_pitch"])
        t = _axis_to_thr(raw_axes[t_idx], self._map["inv_throttle"])
        y = _axis_to_pwm(raw_axes[y_idx], self._map["inv_yaw"])
        neutral = (
            abs(r - 1500) <= NEUTRAL_BAND_US
            and abs(p - 1500) <= NEUTRAL_BAND_US
            and abs(y - 1500) <= NEUTRAL_BAND_US
        )
        thr_low = t <= THR_LOW_MAX_PERMILLE
        return r, p, t, y, neutral, thr_low

    def _handle_command(self, msg: Dict[str, Any], raw_axes: List[float]) -> bool:
        mtype = msg.get("type")
        if not isinstance(mtype, str):
            self._messenger.send({"type": "error", "error": "Missing message type"})
            return True

        if mtype == "disconnect":
            self._lock_tx("Disconnected by user")
            return False

        if mtype == "lock_tx":
            self._lock_tx("Control TX locked by user")
            return True

        if mtype == "select_device":
            idx = msg.get("device_index")
            if not _is_strict_int(idx) or idx < 0 or idx > 15:
                self._messenger.send({"type": "error", "error": "Invalid device_index"})
                return True
            self._preferred_index = idx
            self._unbind_joystick("Switching bound USB device")
            self._list_and_bind_joystick()
            return True

        if mtype == "set_map":
            clean, err = self._validate_map(msg.get("map"))
            if err is not None:
                self._map = None
                self._lock_tx(f"Invalid map: {err}")
                self._messenger.send({"type": "error", "error": err})
                return True
            self._map = clean
            self._lock_tx("Mapping updated — verify neutral R/P/Y & Thr <= 5%, then confirm")
            return True

        if mtype == "confirm_tx":
            if self._joy is None:
                self._messenger.send({"type": "error", "error": "No USB controller connected"})
                return True
            if self._map is None:
                self._messenger.send({"type": "error", "error": "Axis mapping not set"})
                return True
            ch = self._compute_channels(raw_axes)
            if ch is None:
                self._messenger.send({"type": "error", "error": "Cannot read mapped axes"})
                return True
            _, _, thr_pct, _, neutral, thr_low = ch
            if not neutral:
                self._lock_tx("Confirm rejected: center Roll/Pitch/Yaw sticks (1500 ± 40 µs)")
                self._messenger.send(
                    {"type": "error", "error": "Center Roll/Pitch/Yaw sticks before confirming"}
                )
                return True
            if not thr_low:
                self._lock_tx(
                    f"Confirm rejected: Throttle is {thr_pct / 10.0:.1f}% (must be <= 5.0%)"
                )
                self._messenger.send(
                    {
                        "type": "error",
                        "error": f"Lower throttle to <= 5.0% (currently {thr_pct / 10.0:.1f}%)",
                    }
                )
                return True
            self._tx_confirmed = True
            self._messenger.send(
                {
                    "type": "host_status",
                    "host_connected": True,
                    "device_connected": True,
                    "device_name": self._bound_name,
                    "tx_active": True,
                    "message": f"Control TX ACTIVE -> http://{self._esp_ip}/api/auto/pilot (20 Hz)",
                }
            )
            return True

        self._messenger.send({"type": "error", "error": f"Unknown command: {mtype}"})
        return True

    def run(self) -> None:
        pygame.init()
        pygame.joystick.init()

        reader = threading.Thread(target=self._stdin_reader_thread, daemon=True)
        reader.start()

        self._messenger.send(
            {
                "type": "host_status",
                "host_connected": True,
                "esp_ip": self._esp_ip,
                "tx_active": False,
                "message": f"Helper started (target http://{self._esp_ip}/api/auto/pilot)",
            }
        )

        try:
            while self._running:
                t0 = time.monotonic()
                pygame.event.pump()

                # Rescan devices periodically or when unbound.
                devices: List[Dict[str, Any]] = []
                if self._joy is None or (t0 - self._last_device_scan_s) >= 0.5:
                    devices = self._list_and_bind_joystick()
                    self._last_device_scan_s = t0

                raw_axes = self._read_raw_axes()
                buttons = self._read_buttons()

                # Drain pending extension commands.
                while True:
                    try:
                        cmd = self._cmd_queue.get_nowait()
                    except queue.Empty:
                        break
                    if cmd is None:
                        self._running = False
                        break
                    if not self._handle_command(cmd, raw_axes):
                        self._running = False
                        break

                if not self._running:
                    break

                ch = self._compute_channels(raw_axes)
                assigned = None
                neutral = False
                thr_low = False

                if ch is not None:
                    r, p, t, y, neutral, thr_low = ch
                    assigned = {
                        "roll_pwm": r,
                        "pitch_pwm": p,
                        "thr_pct": t,
                        "yaw_pwm": y,
                    }
                    if self._tx_confirmed:
                        self._was_tx = True
                        ok, esp_msg = self._esp.post_pilot(True, r, p, y, t)
                        self._last_esp_ok = ok
                        self._last_esp_msg = esp_msg

                # Relay raw axes + host-computed preview back to the page UI.
                payload: Dict[str, Any] = {
                    "type": "axes",
                    "device_connected": self._joy is not None,
                    "device_name": self._bound_name,
                    "device_guid": self._bound_guid or "",
                    "axis_count": self._axis_count,
                    "button_count": self._button_count,
                    "raw_axes": [round(a, 3) for a in raw_axes[:8]],
                    "buttons": buttons,
                    "assigned": assigned,
                    "neutral": neutral,
                    "thr_low": thr_low,
                    "tx_active": self._tx_confirmed,
                    "esp_tx_ok": self._last_esp_ok if self._tx_confirmed else False,
                    "esp_tx_msg": self._last_esp_msg if self._tx_confirmed else "",
                }
                if devices:
                    payload["devices"] = devices
                if not self._messenger.send(payload):
                    break

                dt = time.monotonic() - t0
                sleep_s = TICK_PERIOD_S - dt
                if sleep_s > 0:
                    time.sleep(sleep_s)
        finally:
            self._send_esp_disconnect()
            self._esp.close()
            try:
                pygame.joystick.quit()
                pygame.quit()
            except Exception:
                pass


def main() -> int:
    esp_ip = _parse_esp_ip()
    host = TaranisBridgeHost(esp_ip)
    host.run()
    return 0


if __name__ == "__main__":
    sys.exit(main())
