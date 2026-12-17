"""Relay wearable control panel commands and Uno telemetry over a Linux serial port."""

import argparse
import array
import fcntl
import os
import re
import select
import sys
import termios
import time
import tty

PANEL_COMMANDS = {b"align0", b"align1", b"pull0", b"pull1", b"release", b"contact", b"off"}
PANEL_TARGET_COMMAND = re.compile(rb"follow(?: [0-9]{1,4}){6}|target(?: [0-9]{1,4}){2}")


def check_status(fd: int) -> bool:
    os.write(fd, b"status\n")
    deadline = time.monotonic() + 5
    pending = b""
    while select.select([fd], [], [], max(0, deadline - time.monotonic()))[0]:
        chunk = os.read(fd, 4096)
        if not chunk:
            raise OSError("Uno serial port disconnected")
        *lines, pending = (pending + chunk).split(b"\n")
        for line in lines:
            reply = line.rstrip(b"\r")
            print(reply.decode("ascii", errors="replace"), flush=True)
            if reply == b"OK PCA9685 0x40 50HZ CH0_OFF CH1_OFF":
                return True
            if reply.startswith(b"ERR"):
                return False
        if len(pending) > 256 or time.monotonic() >= deadline:
            break
    print("ERR NO_REPLY TURN_SERVO_POWER_OFF", flush=True)
    return False


def run_panel(fd: int) -> int:
    os.write(fd, b"monitor\n")
    print("READY: align0, align1, pull0, pull1, release, off, quit", flush=True)
    stdin = sys.stdin.fileno()
    pending = {stdin: b"", fd: b""}
    stopping = False
    heartbeat_at = time.monotonic()
    received_at = heartbeat_at
    while True:
        watched = [fd] if stopping else [stdin, fd]
        now = time.monotonic()
        if now - received_at >= 5:
            print("ERR NO_REPLY", flush=True)
            return 1
        if not stopping and now >= heartbeat_at:
            os.write(fd, b"heartbeat\n")
            heartbeat_at = now + 0.5
        available, _, _ = select.select(watched, [], [], 0.25)
        for source in available:
            chunk = os.read(source, 4096)
            if not chunk and source == fd:
                raise OSError("Uno serial port disconnected")
            if not chunk:
                chunk = b"quit\n"
            *lines, pending[source] = (pending[source] + chunk).split(b"\n")
            if len(pending[source]) > 256:
                pending[source] = b""
            for line in lines:
                line = line.rstrip(b"\r")
                if source == fd:
                    received_at = time.monotonic()
                    print(line.decode("ascii", errors="replace"), flush=True)
                    if stopping and line == b"OK OFF":
                        return 0
                    if line.startswith(b"ERR OFF_UNCONFIRMED"):
                        return 1
                elif line == b"quit":
                    os.write(fd, b"off\n")
                    stopping = True
                    break
                elif line in PANEL_COMMANDS or PANEL_TARGET_COMMAND.fullmatch(line):
                    os.write(fd, line + b"\n")


def run(port: str) -> int:
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        tty.setraw(fd)
        attrs = termios.tcgetattr(fd)
        attrs[4] = attrs[5] = termios.B115200
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        fcntl.ioctl(fd, termios.TIOCMBIS, array.array("i", [termios.TIOCM_DTR]))
        time.sleep(2)
        if not check_status(fd):
            return 1
        return run_panel(fd)
    finally:
        os.close(fd)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--panel", action="store_true", required=True)
    args = parser.parse_args()
    try:
        raise SystemExit(run(args.port))
    except OSError as error:
        print(f"ERR SERIAL: {error} — turn servo power off.", file=sys.stderr, flush=True)
        raise SystemExit(1) from error
