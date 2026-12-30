#!/usr/bin/env python3
"""Diagnostic script to detect and probe a connected Slamtec RPLIDAR."""

import sys
import time
import serial
import serial.tools.list_ports

BAUD_RATES = [115200, 256000, 460800, 1000000]
HEALTH_MAP = {0: "Good", 1: "Warning", 2: "Error"}


def find_ports():
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        print("No serial ports found.")
        return []
    print("Detected serial ports:")
    for p in ports:
        print(f"  - {p.device}: {p.description} (VID:PID={p.vid}:{p.pid})")
    return [p.device for p in ports]


def probe_port(port):
    for baud in BAUD_RATES:
        for dtr_state in (False, True):
            try:
                ser = serial.Serial(port, baudrate=baud, timeout=0.6)
                ser.dtr = dtr_state
                time.sleep(0.15)
                ser.reset_input_buffer()
                ser.write(b"\xA5\x25")  # STOP
                time.sleep(0.1)
                ser.reset_input_buffer()
                ser.write(b"\xA5\x50")  # GET_INFO
                resp = ser.read(27)
                if len(resp) == 27 and resp[:2] == b"\xA5\x5A":
                    info = resp[7:]
                    model = info[0]
                    fw_min, fw_maj, hw = info[1], info[2], info[3]
                    sn = info[4:].hex()
                    ser.write(b"\xA5\x52")  # GET_HEALTH
                    h = ser.read(10)
                    health_str = "Unknown"
                    if len(h) == 10 and h[:2] == b"\xA5\x5A":
                        st = h[7]
                        err = int.from_bytes(h[8:10], "little")
                        health_str = f"{HEALTH_MAP.get(st, st)} (err={err})"
                    ser.dtr = True
                    ser.close()
                    return {
                        "port": port, "baud": baud, "dtr": dtr_state,
                        "model": model, "fw": f"{fw_maj}.{fw_min}",
                        "hw": hw, "serial": sn, "health": health_str,
                    }
                ser.dtr = True
                ser.close()
            except Exception as exc:
                print(f"  [{port} @ {baud}] Error: {exc}")
    return None
