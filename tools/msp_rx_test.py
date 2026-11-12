#!/usr/bin/env python3
"""Prove RX_MSP accepts SET_RAW_RC on this FC (via USB VCP MSP)."""
import struct
import time
import serial

MSP_STATUS = 101
MSP_RC = 105
MSP_SET_RAW_RC = 200
MSP_SET_ARMING_DISABLED = 99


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


def transact(ser, cmd, payload=b"", timeout=1.0):
    ser.reset_input_buffer()
    ser.write(build_request(cmd, payload))
    ser.flush()
    return read_response(ser, cmd, timeout)


def main():
    ser = serial.Serial("COM4", 115200, timeout=0.05)
    time.sleep(0.2)

    # Leave CLI if stuck there
    ser.write(b"exit\r\n")
    time.sleep(0.3)
    ser.reset_input_buffer()

    # Allow arming via MSP
    assert transact(ser, MSP_SET_ARMING_DISABLED, bytes([0, 1])) is not None
    print("arming_disabled cleared")

    # AETR: roll,pitch,thr,yaw,aux1,aux2,...
    ch = [1500, 1500, 1100, 1500, 1000, 2000, 1000, 1000]
    payload = struct.pack("<" + "H" * len(ch), *ch)

    for i in range(30):
        ser.write(build_request(MSP_SET_RAW_RC, payload))
        ser.flush()
        time.sleep(0.02)

    rc = transact(ser, MSP_RC)
    st = transact(ser, MSP_STATUS)
    print("MSP_RC raw:", rc.hex() if rc else None)
    if rc and len(rc) >= 12:
        vals = struct.unpack("<" + "H" * (len(rc) // 2), rc[: len(rc) - (len(rc) % 2)])
        print("channels:", vals[:8])

    if st and len(st) >= 11:
        flags = struct.unpack_from("<I", st, 6)[0]
        print("status flags:", hex(flags), "ARM", bool(flags & 1), "ANGLE", bool(flags & 2))

    # Keep streaming briefly and re-check via a second RC read
    for i in range(50):
        ser.write(build_request(MSP_SET_RAW_RC, payload))
        ser.flush()
        time.sleep(0.02)
    rc2 = transact(ser, MSP_RC)
    if rc2 and len(rc2) >= 12:
        vals = struct.unpack("<" + "H" * (len(rc2) // 2), rc2[: len(rc2) - (len(rc2) % 2)])
        print("channels after stream:", vals[:8])

    # Put arming disabled back
    transact(ser, MSP_SET_ARMING_DISABLED, bytes([1, 0]))
    ser.close()


if __name__ == "__main__":
    main()
