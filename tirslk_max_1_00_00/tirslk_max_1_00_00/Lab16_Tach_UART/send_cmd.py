#!/usr/bin/env python3
"""Send a single-character command (e.g., F or B) to the MSP432 over UART0
and print the odometry response. Uses Python stdlib only (no pyserial needed).
"""

import argparse
import glob
import os
import select
import sys
import termios
import time


def find_default_port():
    ports = sorted(glob.glob("/dev/cu.usbmodem*"))
    return ports[0] if ports else "/dev/cu.usbmodemM43210051"


def configure_port(fd, baud):
    baud_const = getattr(termios, f"B{baud}", None)
    if baud_const is None:
        raise ValueError(f"Unsupported baud rate: {baud}")

    attrs = termios.tcgetattr(fd)
    # Input flags: raw (no break, parity, strip, CR/NL translation, or XON/XOFF)
    attrs[0] &= ~(
        termios.IGNBRK
        | termios.BRKINT
        | termios.PARMRK
        | termios.ISTRIP
        | termios.INLCR
        | termios.IGNCR
        | termios.ICRNL
        | termios.IXON
    )
    # Output flags: raw
    attrs[1] &= ~termios.OPOST
    # Control flags: 8N1, local connection, enable receiver
    attrs[2] &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB | termios.CRTSCTS)
    attrs[2] |= termios.CS8 | termios.CLOCAL | termios.CREAD
    # Local flags: raw (no echo, canonical mode, or signals)
    attrs[3] &= ~(
        termios.ECHO
        | termios.ECHONL
        | termios.ICANON
        | termios.ISIG
        | termios.IEXTEN
    )
    # Speed
    attrs[4] = baud_const
    attrs[5] = baud_const
    # Non-blocking read thresholds
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0

    termios.tcsetattr(fd, termios.TCSANOW, attrs)


def read_available(fd, duration_s, idle_stop_s=None):
    chunks = []
    deadline = time.monotonic() + duration_s
    last_rx = None
    while True:
        now = time.monotonic()
        if now >= deadline:
            break
        remaining = deadline - now
        if idle_stop_s is not None and last_rx is not None:
            idle_rem = (last_rx + idle_stop_s) - now
            if idle_rem <= 0:
                break
            timeout = min(remaining, idle_rem)
        else:
            timeout = min(remaining, 0.1)

        rlist, _, _ = select.select([fd], [], [], max(0.0, timeout))
        if rlist:
            data = os.read(fd, 1024)
            if data:
                chunks.append(data)
                last_rx = time.monotonic()
    return b"".join(chunks)


def main():
    parser = argparse.ArgumentParser(description="Send a command to MSP432 over UART0.")
    parser.add_argument("cmd", nargs="?", default="F", help="Command character to send (e.g., F or B)")
    parser.add_argument("-p", "--port", default=find_default_port(), help="Serial port path")
    parser.add_argument("-b", "--baud", type=int, default=115200, help="Baud rate (default: 115200)")
    parser.add_argument("-w", "--wait", type=float, default=2.5, help="Max seconds to wait for response")
    args = parser.parse_args()

    print(f"Opening {args.port} at {args.baud} baud...")
    fd = os.open(args.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        configure_port(fd, args.baud)
        # Drain any pending bytes already in the buffer
        termios.tcflush(fd, termios.TCIOFLUSH)

        payload = args.cmd.encode("ascii")
        print(f"Sending: {args.cmd!r}")
        os.write(fd, payload)

        # Wait for the robot to finish moving and print odometry
        response = read_available(fd, duration_s=args.wait, idle_stop_s=1.5)
        if response:
            print("Received:")
            print(response.decode("ascii", errors="replace"), end="")
            if not response.endswith(b"\n"):
                print()
        else:
            print("No response received within timeout.")
    finally:
        os.close(fd)


if __name__ == "__main__":
    main()
