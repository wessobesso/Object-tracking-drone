#!/usr/bin/env python3
import serial
import time

ser = serial.Serial("COM4", 115200, timeout=0.4)
time.sleep(0.2)
ser.reset_input_buffer()
ser.write(b"#\r\n")
time.sleep(0.4)
ser.read(4096)
cmds = [
    b"serial\r\n",
    b"rxrange\r\n",
    b"get rx_min_usec\r\n",
    b"get rx_max_usec\r\n",
    b"get msp_override_channels_mask\r\n",
    b"get serialrx_provider\r\n",
    b"get rx_spi_protocol\r\n",
    b"dump master\r\n",
]
for cmd in cmds:
    ser.reset_input_buffer()
    ser.write(cmd)
    time.sleep(1.0 if b"dump" not in cmd else 2.5)
    out = ser.read(65536).decode(errors="replace")
    print("====", cmd.decode().strip(), "====")
    # keep dump focused
    if b"dump" in cmd:
        for line in out.splitlines():
            low = line.lower()
            if any(k in low for k in ("rx", "msp", "serial", "feature", "map", "failsafe", "arm")):
                print(line)
    else:
        print(out)
ser.write(b"exit\r\n")
time.sleep(0.2)
ser.close()
