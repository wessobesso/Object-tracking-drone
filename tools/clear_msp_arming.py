#!/usr/bin/env python3
"""Clear sticky MSP arming-disable latch left by USB/Configurator on VCP."""
import struct
import time
import serial


def xor_c(size, cmd, payload):
    c = size ^ cmd
    for b in payload:
        c ^= b
    return c & 0xFF


def req(cmd, payload=b""):
    return bytes([36, 77, 60, len(payload), cmd]) + payload + bytes(
        [xor_c(len(payload), cmd, payload)]
    )


def read_resp(ser, expect, timeout=0.8):
    deadline = time.time() + timeout
    state = size = cmd = checksum = 0
    payload = bytearray()
    while time.time() < deadline:
        b = ser.read(1)
        if not b:
            continue
        byte = b[0]
        if state == 0:
            state = 1 if byte == 36 else 0
        elif state == 1:
            state = 2 if byte == 77 else 0
        elif state == 2:
            state = 3 if byte in (62, 33) else (1 if byte == 36 else 0)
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
            if checksum == byte and cmd == expect:
                return bytes(payload)
            state = 0
    return None


def arm_flags(st):
    extra = st[15] & 0x0F
    off = 17 + extra
    return struct.unpack_from("<I", st, off)[0]


ser = serial.Serial("COM4", 115200, timeout=0.05)
time.sleep(0.1)
ser.write(b"exit\r\n")
time.sleep(0.3)
ser.reset_input_buffer()

for _ in range(5):
    ser.reset_input_buffer()
    ser.write(req(99, bytes([0, 1])))  # allow arming
    read_resp(ser, 99)
    time.sleep(0.05)

ser.reset_input_buffer()
ser.write(req(101))
st = read_resp(ser, 101)
if not st:
    print("status failed")
else:
    flags = arm_flags(st)
    print("arming_disable", hex(flags))
    for bit, name in [(2, "RXLOSS"), (13, "CLI"), (16, "MSP"), (29, "ARM_SW")]:
        if flags & (1 << bit):
            print(" ", name)
    print("MSP clear", "OK" if (flags & (1 << 16)) == 0 else "STILL SET — close Betaflight Configurator")
ser.close()
