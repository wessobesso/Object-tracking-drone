#!/usr/bin/env python3
import serial
import time

port = "COM4"
ser = serial.Serial(port, 115200, timeout=0.4)
time.sleep(0.2)
ser.reset_input_buffer()
ser.write(b"#\r\n")
time.sleep(0.5)
print("CLI_ENTER:", ser.read(4096).decode(errors="replace"))
for cmd in [b"map\r\n", b"status\r\n", b"feature\r\n", b"aux\r\n"]:
    ser.reset_input_buffer()
    ser.write(cmd)
    time.sleep(0.8)
    out = ser.read(8192).decode(errors="replace")
    print("====", cmd.decode().strip(), "====")
    print(out)
ser.write(b"exit\r\n")
time.sleep(0.2)
ser.close()
