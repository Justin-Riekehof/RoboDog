# /// script
# requires-python = ">=3.12"
# dependencies = ["pyserial>=3.5"]
# ///
"""Tell the robot, over USB, which Wi-Fi network to join.

uv run --script firmware/provision_wifi.py --ssid NAME     store and join
uv run --script firmware/provision_wifi.py --forget        back to its own AP
uv run --script firmware/provision_wifi.py                 report only

Needs firmware/wavego-robodog. The password is prompted for, never an argument,
so it stays out of the shell history. Sends no motion command -- but opening the
port can reset the ESP32, and the robot stands up by itself on every boot
(ASSUMPTIONS D7): legs free, robot on a stand.
"""

from __future__ import annotations

import argparse
import getpass
import json
import sys
import time

import serial

BOOT_SECONDS = 35.0  # setup() plus a full 15 s join timeout and serial's 3 s wait
REPLY_SECONDS = 25.0
ANSWERS = ("ROBODOG: wifi mode=", "ROBODOG: wifi refused", "ROBODOG: wifi storage")


def ask(port: serial.Serial, message: dict[str, object], seconds: float) -> str | None:
    """Send one command and return the firmware's wifi answer, if any."""
    port.reset_input_buffer()
    # No trailing newline: it would stall the firmware's parser for a second.
    port.write(json.dumps(message).encode())
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        line = port.readline().decode(errors="replace").strip()
        if line.startswith("ROBODOG: wifi"):
            print(line)
        if line.startswith(ANSWERS):
            return line
    return None


def main() -> int:
    parser = argparse.ArgumentParser(description="Set the robot's Wi-Fi network over USB.")
    parser.add_argument("--port", default="/dev/ttyUSB0")
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--ssid", help="network to join (must be 2.4 GHz)")
    group.add_argument("--forget", action="store_true", help="delete the stored network")
    args = parser.parse_args()
    password = getpass.getpass(f"Password for {args.ssid!r}: ") if args.ssid else ""

    port = serial.Serial(baudrate=115200, timeout=0.5)
    port.port = args.port
    port.dtr = port.rts = False  # ask the bridge not to reset the ESP32
    port.open()
    with port:
        deadline = time.monotonic() + BOOT_SECONDS
        while (reply := ask(port, {"var": "wifi", "val": 0}, 3.0)) is None:
            if time.monotonic() > deadline:
                print("No answer. Is firmware/wavego-robodog flashed?", file=sys.stderr)
                return 1
        # Questions asked during boot queue up and are all answered at once.
        # Let them drain, or a stale report passes for the answer to the join.
        quiet = time.monotonic() + 4.0
        while time.monotonic() < quiet:
            if port.readline():
                quiet = time.monotonic() + 4.0
        if args.ssid or args.forget:
            message = {"var": "wifi", "val": 1, "ssid": args.ssid or "", "pwd": password}
            reply = ask(port, message, REPLY_SECONDS)
    wanted = "mode=sta" if args.ssid else "mode="
    return 0 if reply is not None and wanted in reply else 1


if __name__ == "__main__":
    sys.exit(main())
