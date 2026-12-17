"""Offline tests for the panel/Uno boundary, without USB or Docker."""

import time
import unittest
from unittest.mock import patch

from firmware.servo_panel import ServoSession, TSF_FORCE_PER_COUNT


class FollowTest(unittest.TestCase):
    def test_tick_and_channel_order(self):
        panel = ServoSession(demo=True)
        panel.record_follow("FOLLOW,300,305,11,12,0,1024,98,247,274")
        self.assertEqual(panel.follow_pulses, [305, 300])
        self.assertEqual(panel.pressure_state()["samples"][-1][1:], [11, 12])
        self.assertEqual(panel.trace_state()["samples"], [(98, 11, 12, 0, 1024, 300, 305)])
        panel.record_follow("FOLLOW,304,304,1024,11,0,0,100,0,0")
        panel.record_follow("FOLLOW,411,205,130,11,0,0,102,0,0")
        panel.record_follow("FOLLOW,205,205,130,11,0,0")
        self.assertEqual(len(panel.pressure), 1)
        self.assertEqual(panel.follow_pulses, [305, 300])
        panel.record_follow("FOLLOW,302,308")
        self.assertEqual(panel.follow_pulses, [305, 300])
        self.assertEqual(panel.contact_pulses, [274, 247])
        self.assertEqual(len(panel.pressure), 1)

    def test_both_sources(self):
        for mode in ("mujoco", "tsf"):
            panel = ServoSession(demo=True, mode=mode)
            now = time.monotonic()
            for i in range(5):
                panel.pressure.append((now - i * 0.02, 10, 11))
            for finger, force in enumerate((3, 60)):
                if mode == "tsf":
                    panel.tsf_zero[finger] = [0] * 28
                    panel.record_tsf_frame(finger, now, [round(force / TSF_FORCE_PER_COUNT)] + [0] * 27)
                else:
                    panel.mujoco_history[finger].append((now, force))
            with patch.object(panel, "reset_mujoco_trial") as reset:
                panel.start_follow({0: (0, 1 / TSF_FORCE_PER_COUNT, 4.74),
                                    1: (1, 1 / TSF_FORCE_PER_COUNT, 13.75)}, wearable_scale=3)
            try:
                if mode == "mujoco":
                    reset.assert_called_once_with()
                else:
                    reset.assert_not_called()
                end = time.monotonic() + 0.25
                while panel.state()["follow_targets"][0] is None and time.monotonic() < end:
                    time.sleep(0.001)
                self.assertEqual(panel.state()["follow_targets"], [1.0, 13.75])
                self.assertEqual(panel.state()["follow_scale"], 3)
            finally:
                panel.stop_and_release()
            self.assertEqual(panel.state()["last"], [205, 205])
            self.assertFalse(panel.state()["following"])


if __name__ == "__main__":
    unittest.main()
