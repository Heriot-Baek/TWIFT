"""Stream the two TSF-85 static sensor arrays through Robotiq's SDK."""

import argparse
from contextlib import suppress
import json
import signal
import sys
import time

import serial
from protocol import STATIC_TACTILE_SIZE, UsbPacketParser

PUBLISH_PERIOD = 1 / 60
EARLY_ALLOWANCE = 0.005
UNCHANGED_PERIOD = 0.05


class StaticFrames:
    """Forward each pad's latest static sample with bounded publication jitter."""

    def __init__(self, parser):
        self.parser = parser
        self.pending = {}
        self.sent = {}
        self.due = {}

    def feed(self, data, now):
        fingers = self.parser.sensor_data.fingers
        previous = tuple(finger.static_tactile for finger in fingers)
        for packet in self.parser.feed_bytes(data):
            self.parser.parse_sensor_packet(packet)
        for index, finger in enumerate(fingers):
            values = finger.static_tactile
            # The SDK replaces this list only for a static packet on this pad.
            if values is not previous[index] and len(values) == STATIC_TACTILE_SIZE:
                self.pending[index] = (now, values)

        outgoing = {}
        for index, (received, values) in tuple(self.pending.items()):
            # End a burst with the latest sample, but never replay stale data.
            if now - received > PUBLISH_PERIOD:
                del self.pending[index]
                continue
            last, published = self.sent.get(index, (0.0, None))
            if values == published and received - last < UNCHANGED_PERIOD:
                del self.pending[index]
                continue
            # Allow a slightly early frame without accumulating timing drift
            # or issuing catch-up bursts after idle time.
            due = self.due.get(index, now)
            if now + EARLY_ALLOWANCE < due:
                continue
            outgoing[index] = values
            self.sent[index] = (now, values)
            self.due[index] = max(now, due) + PUBLISH_PERIOD
            del self.pending[index]
        return outgoing


def stream(device):
    parser = UsbPacketParser()
    frames = StaticFrames(parser)
    with serial.Serial(device, 115200, timeout=0.004, write_timeout=0.5, exclusive=True) as port:
        port.dtr = True
        port.rts = False
        time.sleep(0.2)
        port.reset_input_buffer()
        port.write(parser.create_autosend_command(1))
        try:
            while True:
                data = port.read(port.in_waiting or 1)
                updates = frames.feed(data, time.monotonic())
                if updates:
                    print(json.dumps(updates, separators=(",", ":")), flush=True)
        finally:
            with suppress(serial.SerialException):
                port.write(parser.create_autosend_command(0))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("device")
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        stream(parser.parse_args().device)
    except KeyboardInterrupt:
        pass
    except serial.SerialException as error:
        print(f"TSF serial: {error}", file=sys.stderr)
        raise SystemExit(1) from None
