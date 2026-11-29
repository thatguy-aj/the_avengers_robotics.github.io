#!/usr/bin/env python3
"""Run the hover-only test inside the bf-gazebo Docker container.

Requires Betaflight SITL and Gazebo to be running, with the Betaflight App
disconnected for the test. Stop any other simulated receiver sender first.
SITL Modes: ARM on AUX 1, ANGLE on AUX 2, and ALTHOLD and POS HOLD on
AUX 3. Each active range must include 1900. Receiver channel order is AETR.

This reproduces the timed test. Check the SITL telemetry to confirm the
flight. The script sends commands and does not measure touchdown.
"""

import socket
import struct
import time

SITL_RECEIVER = ("127.0.0.1", 9004)
FRAME_INTERVAL_SECONDS = 0.02


def send_for(sock, label, seconds, throttle, *, armed=False, hold=False):
    """Send stationary-stick receiver frames for one phase."""
    print(label, flush=True)
    arm_channel = 1900 if armed else 1000
    hold_channel = 1900 if hold else 1000
    channels = [1500, 1500, throttle, 1500, arm_channel, 1900, hold_channel]
    channels.extend([1000] * 9)

    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        packet = struct.pack("<d16H", time.time(), *channels)
        sock.sendto(packet, SITL_RECEIVER)
        time.sleep(FRAME_INTERVAL_SECONDS)


def main():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        try:
            send_for(sock, "Ready", 2, 1000)
            send_for(sock, "Arm at low throttle", 2, 1000, armed=True)
            send_for(sock, "Lift off", 1.5, 1500, armed=True)
            send_for(sock, "Hold altitude and position", 10, 1000, armed=True, hold=True)
            send_for(sock, "Descend", 8, 1200, armed=True, hold=True)
        except KeyboardInterrupt:
            print("Hover test interrupted.", flush=True)
        finally:
            send_for(sock, "Disarm", 1, 1000)


if __name__ == "__main__":
    main()
