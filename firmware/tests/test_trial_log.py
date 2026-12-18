"""Exercise serial command routing, trial recording and chart deltas offline."""

from contextlib import nullcontext
import csv
from functools import partial
import json
from pathlib import Path
from queue import Queue
from tempfile import TemporaryDirectory
from threading import Thread
import time
import unittest
from unittest.mock import Mock, patch

from firmware import servo_panel
from firmware.trial_log import TrialLog


class FakeUno:
    """Feed the real serial reader without launching a subprocess or opening USB."""

    def __init__(self):
        self.lines = Queue()
        self.stdout = nullcontext(iter(self.lines.get, None))
        self.stdin = self
        self.commands = []
        self.release_reply = "OK RELEASED"
        self.lines.put("READY: fake Uno")
        for _ in range(4):
            self.lines.put("PRESSURE,11,17")

    def write(self, line):
        command = line.strip()
        self.commands.append(command)
        if command.startswith("follow "):
            self.lines.put("OK FOLLOW")
            # Uno transmits CH0,CH1. Include a millis() rollover and a
            # changed echo to distinguish the MCU's target from host state.
            t0, t1 = command.split()[1:3]
            self.lines.put(f"FOLLOW,301,267,60,38,{t0},{t1},4294967286,250,281")
            self.lines.put("FOLLOW,299,266,59,37,0,20,10,250,281")
        elif command == "off":
            self.lines.put("OK OFF")
        elif command == "release":
            self.lines.put("OK OFF")
            self.lines.put(self.release_reply)
        elif command == "quit":
            self.lines.put(None)

    def poll(self):
        return 0 if "quit" in self.commands else None

    def wait(self):
        return 0

    def flush(self):
        pass

    def close(self):
        pass


class TrialIntegrationTest(unittest.TestCase):
    def create_session(self, mode):
        scratch = TemporaryDirectory(dir=servo_panel.PROJECT)
        self.addCleanup(scratch.cleanup)
        uno = FakeUno()
        with patch.object(servo_panel.subprocess, "Popen", return_value=uno):
            session = servo_panel.ServoSession(demo=False, mode=mode)
        self.addCleanup(self.close_session, session)
        with session.changed:
            self.assertTrue(session.changed.wait_for(lambda: len(session.pressure) >= 4, timeout=2))
            session.contact_baselines = [11, 17]  # A0, A1
            session.contact_pulses = [275, 250]  # thumb, forefinger
            now = time.monotonic()
            if mode == "tsf":
                session.tsf_zero = [[100] * 28, [100] * 28]
                session.tsf_noise = [5, 7]
                for i, counts in enumerate((300, 5000)):
                    raw = [100 + counts + session.tsf_noise[i]] + [100] * 27
                    session.record_tsf_frame(i, now, raw)
            else:
                session.scene = (2.2, 0.085, "lifted")
                for history, value in zip(session.mujoco_history, (3.3, 55.0)):
                    history.append((now, value))
        return session, uno, Path(scratch.name)

    def start(self, mode):
        session, uno, root = self.create_session(mode)
        gain = 1 / servo_panel.TSF_FORCE_PER_COUNT
        with patch.object(servo_panel, "TrialLog", partial(TrialLog, root=root)), \
                patch.object(session, "reset_mujoco_trial") as reset:
            session.start_follow({0: (0, gain, 4.74), 1: (1, gain, 13.75)}, wearable_scale=3)
        if mode == "mujoco":
            reset.assert_called_once_with()
        else:
            reset.assert_not_called()
        with session.changed:
            self.assertTrue(session.changed.wait_for(lambda: len(session.follow_trace) == 2, timeout=2))
        self.assertEqual(uno.commands[0], "follow 385 46 11 17 250 275")
        self.assertEqual(session.state()["follow_targets"], [1.1, 13.75])
        self.assertFalse(session.trial.done.is_set())
        return session, uno

    def close_session(self, session):
        session.close()
        if session.trial is not None:
            session.trial.thread.join(timeout=2)
            self.assertFalse(session.trial.thread.is_alive())

    def read_trial(self, session, expected_status):
        trial = session.trial
        self.assertTrue(trial.done.is_set())
        trial.thread.join(timeout=2)
        self.assertFalse(trial.thread.is_alive())
        meta = json.loads((trial.directory / "metadata.json").read_text())
        self.assertEqual(meta["status"], expected_status)
        self.assertEqual(meta["rows"], 2)
        self.assertEqual(meta["dropped_rows"], 0)
        with (trial.directory / "samples.csv").open(newline="") as stream:
            rows = list(csv.DictReader(stream))
        self.assertEqual([row["elapsed_ms"] for row in rows], ["0", "20"])
        return meta, rows

    def test_logged_targets_measurements_and_release(self):
        for mode in ("tsf", "mujoco"):
            with self.subTest(mode=mode):
                session, uno = self.start(mode)
                status = session.stop_and_release()
                self.assertEqual(uno.commands[-2:], ["off", "release"])
                self.assertEqual(status["last"], [205, 205])
                meta, (first, second) = self.read_trial(session, "completed")
                self.assertEqual(meta["mode"], mode)
                self.assertEqual(meta["divisor"], 3)
                self.assertEqual(meta["baseline_adc"], [11, 17])
                self.assertEqual(meta["contact_pwm"], [275, 250])
                self.assertEqual(first["outcome"], "lifted" if mode == "mujoco" else "")
                self.assertEqual(first["cup_height_m"], "0.085" if mode == "mujoco" else "")
                unit = servo_panel.WEARABLE_FORCE_PER_COUNT
                for name, pin, source, target, measured, pwm, contact, capped in (
                    ("thumb", 1, 3.3, 29, 21, 267, 281, 0),
                    ("forefinger", 0, 55.0, 374, 49, 301, 250, 1),
                ):
                    self.assertEqual(meta["channels"][name]["pin"], pin)
                    self.assertAlmostEqual(float(first[name + "_source_n"]), source)
                    self.assertAlmostEqual(float(first[name + "_target_n"]), target * unit)
                    self.assertAlmostEqual(float(first[name + "_measured_n"]), measured * unit)
                    self.assertEqual(int(first[name + "_pwm"]), pwm)
                    self.assertEqual(int(first[name + "_contact_pwm"]), contact)
                    self.assertEqual(int(first[name + "_saturated"]), capped)
                    self.assertEqual(float(second[name + "_target_n"]), 0)
                self.assertEqual(second["thumb_target_adc"], "20")
                self.assertEqual(second["forefinger_target_adc"], "0")

    def test_release_error_cannot_complete_trial(self):
        session, uno = self.start("mujoco")
        uno.release_reply = "ERR PWM_WRITE"
        with self.assertRaises(RuntimeError):
            session.stop_and_release()
        self.assertEqual(session.state()["last"], [None, None])
        meta, _ = self.read_trial(session, "interrupted")
        self.assertTrue(meta["reason"])

    def test_interrupted_without_release(self):
        session, uno = self.start("tsf")
        session.stop_follow()
        self.assertEqual(uno.commands[-1], "off")
        meta, _ = self.read_trial(session, "interrupted")
        self.assertEqual(meta["reason"], "session_ended_without_release")

    def test_link_loss_interrupts_recording(self):
        session, uno = self.start("tsf")
        uno.lines.put("RESULT FOLLOW_LINK_LOST")
        with session.changed:
            self.assertTrue(session.changed.wait_for(lambda: session.follow_stop is None, timeout=2))
        self.assertEqual(uno.commands[-1], "off")
        meta, _ = self.read_trial(session, "interrupted")
        self.assertTrue(meta["reason"])

    def attach_simulator(self, session, root, replies):
        # Use the real mode file and reader. Only the external simulator is faked.
        lines = Queue()
        process = Mock(stdout=nullcontext(iter(lines.get, None)))
        process.poll.return_value = None
        process.wait.return_value = 0
        session.mujoco_control = TemporaryDirectory(dir=root)
        session.mujoco_process = process
        session.mujoco_active = True
        reader = Thread(target=session.read_mujoco, args=(process,), daemon=True)
        reader.start()
        self.addCleanup(reader.join, 1)
        self.addCleanup(lines.put, None)
        request = session.request_mujoco

        def respond(active, token):
            request(active, token)
            directory = Path(session.mujoco_control.name)
            self.assertEqual((directory / "mode").read_text(), f"active {token}\n")
            self.assertTrue(token)
            self.assertFalse((directory / "next-mode").exists())
            self.assertIsNone(session.trial)
            self.assertEqual(session.process.commands, [])
            for line in replies:
                lines.put(line.format(token=token) + "\n")

        return patch.object(session, "request_mujoco", side_effect=respond)

    def test_mujoco_reset_replaces_prior_scene_before_motion_and_recording(self):
        session, uno, root = self.create_session("mujoco")
        old_epoch = session.chart_epoch
        replies = ["FORCE,20,10,2.400000,0.090000,lifted", "SIM,reset,{token}",
                   "FORCE,0,0,0.500000,0.000000,running"]
        with self.attach_simulator(session, root, replies) as request, \
                patch.object(servo_panel, "TrialLog", partial(TrialLog, root=root)):
            session.start_follow({0: (0, 1, 4.74), 1: (1, 1, 13.75)})
        request.assert_called_once()
        with session.changed:
            self.assertTrue(session.changed.wait_for(lambda: len(session.follow_trace) == 2, timeout=2))
        self.assertEqual(uno.commands[0], "follow 0 0 11 17 250 275")
        self.assertEqual(session.scene, (0.5, 0.0, "running"))
        self.assertNotEqual(session.chart_epoch, old_epoch)
        self.assertEqual([[v for _, v in h] for h in session.mujoco_history], [[0], [0]])
        session.stop_and_release()
        _, (first, _) = self.read_trial(session, "completed")
        self.assertEqual(first["outcome"], "running")
        for column in ("thumb_source_n", "forefinger_source_n", "thumb_target_n", "forefinger_target_n"):
            self.assertEqual(float(first[column]), 0.0)

    def test_reset_failure_blocks_motion_and_recording(self):
        for scenario, replies in (
            ("no simulator", None),
            ("wrong token", ["SIM,reset,wrong", "FORCE,0,0,0.500000,0.000000,running"]),
            ("missing new sample", ["SIM,reset,{token}"]),
            ("unmanaged sample", ["SIM,reset,{token}", "FORCE,0,0"]),
            ("terminal scene", ["SIM,reset,{token}", "FORCE,0,0,1.000000,0.090000,lifted"]),
        ):
            with self.subTest(scenario=scenario):
                session, uno, root = self.create_session("mujoco")
                simulator = self.attach_simulator(session, root, replies) if replies else nullcontext()
                with simulator, patch.object(servo_panel, "MUJOCO_RESET_TIMEOUT", 0.05), \
                        patch.object(servo_panel, "TrialLog") as log:
                    with self.assertRaises(RuntimeError) as failure:
                        session.start_follow({0: (0, 1, 4.74), 1: (1, 1, 13.75)})
                    if scenario == "unmanaged sample":
                        self.assertEqual(str(failure.exception), servo_panel.MUJOCO_UNMANAGED)
                        self.assertFalse(session.device_status()["mujoco"]["stream"])
                log.assert_not_called()
                self.assertIsNone(session.trial)
                self.assertIsNone(session.follow_stop)
                self.assertFalse(uno.commands)

    def test_incremental_pressure_and_epoch_reset(self):
        session = servo_panel.ServoSession(demo=True, mode="tsf")
        session.pressure.extend([(1.0, 0, 0), (19.99, 10, 20)])
        session.tsf_history[0].append((19.99, 100))
        with patch.object(servo_panel.time, "monotonic", return_value=20.0):
            initial = session.pressure_state()
        self.assertFalse(initial["delta"])
        self.assertEqual(initial["samples"], [[10, 10, 20]])
        self.assertEqual(initial["cursor"], 20_000_000)
        session.pressure.append((20.01, 12, 22))
        session.tsf_history[1].append((20.01, 200))
        with patch.object(servo_panel.time, "monotonic", return_value=20.02):
            delta = session.pressure_state(initial["cursor"], initial["epoch"])
            self.assertTrue(delta["delta"])
            self.assertEqual(delta["samples"], [[10, 12, 22]])
            self.assertEqual(delta["source_forces"][0], [])
            self.assertEqual(len(delta["source_forces"][1]), 1)
            self.assertAlmostEqual(delta["source_forces"][1][0][1], 2.2)
            with session.changed:
                session.clear_source_data()
                session.mode = "mujoco"
                session.mujoco_history[0].append((20.01, 1.5))
            reset = session.pressure_state(delta["cursor"], delta["epoch"])
        self.assertFalse(reset["delta"])
        self.assertNotEqual(reset["epoch"], delta["epoch"])
        self.assertEqual(reset["samples"], [[30, 10, 20], [10, 12, 22]])
        self.assertEqual(reset["source_forces"], [[[10, 1.5]], []])


if __name__ == "__main__":
    unittest.main()
