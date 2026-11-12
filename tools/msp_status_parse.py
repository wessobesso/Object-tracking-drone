#!/usr/bin/env python3
import struct
import time
import serial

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


def read_response(ser, expect_cmd, timeout=1.0):
    deadline = time.time() + timeout
    state = size = cmd = checksum = 0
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
            state = 3 if byte in (ord(">"), ord("!")) else (1 if byte == ord("$") else 0)
        elif state == 3:
            size, checksum, payload, state = byte, byte, bytearray(), 4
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


ser = serial.Serial("COM4", 115200, timeout=0.05)
time.sleep(0.1)
ser.write(b"exit\r\n")
time.sleep(0.2)
ser.reset_input_buffer()
ser.write(build_request(101))
resp = read_response(ser, 101)
print("len", len(resp) if resp else None)
if resp:
    print(resp.hex())
    extra = resp[15] & 0x0F
    flags_off = 17 + extra
    print("extra", extra, "flags_off", flags_off)
    if len(resp) >= flags_off + 4:
        flags = struct.unpack_from("<I", resp, flags_off)[0]
        print("arming_disable", hex(flags))
        names = []
        mapping = {
            2: "RXLOSS",
            7: "THROTTLE",
            13: "CLI",
            16: "MSP",
            29: "ARM_SW",
        }
        for bit, name in mapping.items():
            if flags & (1 << bit):
                names.append(name)
        print("blockers", names)
ser.close()
