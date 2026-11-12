#!/usr/bin/env python3
import struct
import threading
import time
import serial

MSP_STATUS = 101
MSP_RC = 105
MSP_SET_RAW_RC = 200
MSP_SET_ARMING_DISABLED = 99
MSP_BOXNAMES = 116
MSP_BOXIDS = 119


def xor_checksum(size, cmd, payload: bytes) -> int:
    c = size ^ cmd
    for b in payload:
        c ^= b
    return c & 0xFF


def build_request(cmd: int, payload: bytes = b"") -> bytes:
    size = len(payload)
    return bytes([ord("$"), ord("M"), ord("<"), size, cmd]) + payload + bytes(
        [xor_checksum(size, cmd, payload)]
    )


def read_response(ser: serial.Serial, expect_cmd: int, timeout=1.0):
    deadline = time.time() + timeout
    state = 0
    size = cmd = checksum = 0
    payload = bytearray()
    while time.time() < deadline:
        b = ser.read(1)
        if not b:
            continue
        byte = b[0]
        if state == 0:
            state = 1 if byte == ord("$") else 0
        elif state == 1:
            state = 2 if byte == ord("M") else 0
        elif state == 2:
            if byte in (ord(">"), ord("!")):
                state = 3
            elif byte == ord("$"):
                state = 1
            else:
                state = 0
        elif state == 3:
            size = byte
            checksum = byte
            payload = bytearray()
            state = 4
        elif state == 4:
            cmd = byte
            checksum ^= byte
            state = 5 if size else 6
        elif state == 5:
            payload.append(byte)
            checksum ^= byte
            if len(payload) >= size:
                state = 6
        elif state == 6:
            if checksum == byte and cmd == expect_cmd:
                return bytes(payload)
            state = 0
    return None


def main():
    ser = serial.Serial("COM4", 115200, timeout=0.05)
    time.sleep(0.15)
    ser.write(b"exit\r\n")
    time.sleep(0.25)
    ser.reset_input_buffer()

    lock = threading.Lock()
    stop = False

    # Distinct values so map is unambiguous
    # Prefer AETR packing first
    ch_aetr = [1601, 1702, 1803, 1904, 1000, 2000, 1000, 1000]
    payload = struct.pack("<8H", *ch_aetr)

    def streamer():
        while not stop:
            with lock:
                ser.write(build_request(MSP_SET_RAW_RC, payload))
                ser.flush()
            time.sleep(0.015)

    t = threading.Thread(target=streamer, daemon=True)
    t.start()
    time.sleep(0.4)

    with lock:
        ser.reset_input_buffer()
        ser.write(build_request(MSP_RC))
        ser.flush()
        rc = read_response(ser, MSP_RC, 0.8)

    stop = True
    t.join(timeout=1)

    print("sent AETR-unique:", ch_aetr)
    if not rc:
        print("MSP_RC failed")
    else:
        vals = struct.unpack("<" + "H" * (len(rc) // 2), rc[: len(rc) - (len(rc) % 2)])
        print("flight RC R,P,T,Y,A1,A2:", vals[:6])
        # Identify which sent value landed in flight throttle (index 2)
        thr = vals[2]
        roll = vals[0]
        mapping = {
            1601: "RX0",
            1702: "RX1",
            1803: "RX2",
            1904: "RX3",
        }
        print("flight thr comes from", mapping.get(thr, thr), "flight roll from", mapping.get(roll, roll))

    # Also try CLI map again quickly
    ser.write(b"#\r\n")
    time.sleep(0.3)
    ser.reset_input_buffer()
    ser.write(b"map\r\n")
    time.sleep(0.4)
    print(ser.read(2048).decode(errors="replace"))
    ser.write(b"status\r\n")
    time.sleep(0.5)
    print(ser.read(4096).decode(errors="replace"))
    ser.write(b"exit\r\n")
    ser.close()


if __name__ == "__main__":
    main()
