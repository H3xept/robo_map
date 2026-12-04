# /// script
# requires-python = ">=3.10"
# dependencies = ["pyserial"]
# ///
"""Log WiFi scans from the ESP32-S3 (MicroPython) to a CSV file with Mac clock times.

Usage:  uv run m1/tools/wifi_log.py walk-a
Stop:   Ctrl-C  (the board then restarts its own program)

The scan program runs from the board's memory. Nothing is written to the board.
"""
import csv
import glob
import os
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

import serial

BOARD_PROGRAM = r"""
import network, time
from machine import Pin
from neopixel import NeoPixel
np = NeoPixel(Pin(48, Pin.OUT), 1)
w = network.WLAN(network.STA_IF)
w.active(True)
n = 0
while True:
    np[0] = (0, 0, 20); np.write()
    t0 = time.ticks_ms()
    try:
        r = w.scan()
    except OSError as e:
        print('E,%d,%s' % (n, e)); time.sleep_ms(200); continue
    dt = time.ticks_diff(time.ticks_ms(), t0)
    np[0] = (0, 20, 0); np.write()
    for a in r:
        print('A,%d,%s,%d,%d,%s' % (n, ''.join('%02x' % b for b in a[1]), a[2], a[3], ''.join('%02x' % b for b in a[0])))
    print('S,%d,%d,%d' % (n, dt, len(r)))
    n += 1
"""


def open_board() -> serial.Serial:
    ports = glob.glob("/dev/cu.usbmodem*")
    if not ports:
        raise serial.SerialException("no ESP32-S3 serial port (/dev/cu.usbmodem*)")
    port = serial.Serial(ports[0], 115200, timeout=1)
    port.write(b"\x03\x03")          # stop the running program
    time.sleep(0.3)
    port.write(b"\x01")              # raw REPL: run code from memory
    time.sleep(0.3)
    port.reset_input_buffer()
    program = BOARD_PROGRAM.encode() + b"\x04"
    for start in range(0, len(program), 64):   # the board drops bytes when the program arrives in one piece
        port.write(program[start:start + 64])
        time.sleep(0.02)
    return port


def main() -> None:
    walk = sys.argv[1] if len(sys.argv) > 1 else "walk-a"
    folder = Path(__file__).resolve().parent.parent / walk
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / f"wifi-{datetime.now():%H%M%S}.csv"
    subprocess.Popen(["caffeinate", "-dims", "-w", str(os.getpid())])  # keep the Mac awake
    print(f"Saving to {path}\nStop with Ctrl-C.\n")

    port = None
    scans = 0
    with open(path, "w", newline="") as handle:
        out = csv.writer(handle)
        out.writerow(["scan", "t_epoch", "t_local", "bssid", "channel", "rssi", "ssid"])
        rows: list[list[str]] = []
        try:
            while True:
                try:
                    if port is None:
                        port = open_board()
                        rows = []
                    line = port.readline().decode(errors="replace").strip().removeprefix("OK")  # "OK" = the board accepted the program
                except (serial.SerialException, OSError) as error:
                    print(f"\a!!! BOARD LOST: {error}. Check the cable. Retrying...")
                    if port is not None:
                        try:
                            port.close()
                        except OSError:
                            pass
                    port = None
                    time.sleep(1)
                    continue
                kind, _, rest = line.partition(",")
                if kind == "A":
                    rows.append(rest.split(","))
                elif kind == "S":
                    _, scan_ms, _count = rest.split(",")
                    now = time.time()
                    middle = now - int(scan_ms) / 2000          # middle of the scan
                    stamp = datetime.fromtimestamp(middle).isoformat(timespec="milliseconds")
                    for _n, bssid, channel, rssi, ssid_hex in rows:
                        ssid = bytes.fromhex(ssid_hex).decode(errors="replace")
                        out.writerow([scans, f"{middle:.3f}", stamp, bssid, channel, rssi, ssid])
                    handle.flush()
                    best = max((int(r[3]) for r in rows), default=0)
                    print(f"{datetime.fromtimestamp(now):%H:%M:%S}   scan {scans:4d}   {len(rows):2d} access points   strongest {best} dBm")
                    scans += 1
                    rows = []
                elif kind == "E":
                    print(f"scan error on the board: {rest}")
        except KeyboardInterrupt:
            pass
        finally:
            if port is not None:
                port.write(b"\x03\x03\x02\x04")   # stop, leave raw REPL, restart the board's own program
                port.close()
    print(f"\nStopped. {scans} scans saved to {path}")


if __name__ == "__main__":
    main()
