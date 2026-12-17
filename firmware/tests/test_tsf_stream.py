"""Exercise the project's Robotiq parser with synthetic USB bytes, no serial port."""

from pathlib import Path
import struct
import sys
import unittest

firmware = Path(__file__).resolve().parents[1]
toolchain = firmware.parent / ".toolchain"
sys.path[:0] = [
    str(firmware),
    str(toolchain / "robotiq-sdk/tsf/sensor_quickstart"),
    str(toolchain / "tsf-python"),
]

from tsf_stream import StaticFrames, UsbPacketParser


def pad(index, value):
    payload = bytes([0x10 | (index << 2)]) + struct.pack(">28H", *([value] * 28))
    return UsbPacketParser.create_command_packet(0x61, payload)


class StaticFramesTest(unittest.TestCase):
    def setUp(self):
        self.frames = StaticFrames(UsbPacketParser())

    def test_jitter_and_independent_pads(self):
        self.assertEqual(self.frames.feed(pad(0, 1), 0), {0: [1] * 28})
        self.assertEqual(self.frames.feed(pad(1, 2), 0.001), {1: [2] * 28})
        self.assertEqual(self.frames.feed(pad(0, 3), 0.015), {0: [3] * 28})
        self.assertEqual(self.frames.feed(pad(0, 4) + pad(1, 5), 0.034),
                         {0: [4] * 28, 1: [5] * 28})

    def test_only_fresh_static_packets_keep_each_pad_alive(self):
        both = pad(0, 1) + pad(1, 2)
        self.frames.feed(both, 0)
        self.assertFalse(self.frames.feed(both, 0.016))
        self.assertFalse(self.frames.feed(b"", 0.06))
        dynamic = UsbPacketParser.create_command_packet(0x61, bytes([0x24, 0, 1]))
        self.assertEqual(self.frames.feed(pad(0, 1) + dynamic, 0.07), {0: [1] * 28})
        self.assertFalse(self.frames.feed(b"", 0.57))

    def test_burst_ends_with_latest_sample(self):
        self.frames.feed(pad(0, 1), 0)
        self.assertFalse(self.frames.feed(pad(0, 2) + pad(0, 3), 0.006))
        self.assertEqual(self.frames.feed(b"", 0.013), {0: [3] * 28})
        self.assertFalse(self.frames.feed(pad(0, 4), 0.020))
        self.assertFalse(self.frames.feed(b"", 0.2))

    def test_noisy_input_still_fits_twelve_second_history(self):
        stamps = [ms for ms in range(12000) if self.frames.feed(pad(0, ms), ms / 1000)]
        self.assertTrue(710 <= len(stamps) <= 721)
        self.assertGreaterEqual(min(b - a for a, b in zip(stamps, stamps[1:])), 11)


if __name__ == "__main__":
    unittest.main()
