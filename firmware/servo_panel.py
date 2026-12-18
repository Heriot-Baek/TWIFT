"""Local browser controls for the two wearable servo endpoints."""

import argparse
from collections import deque
import errno
from http.client import HTTPConnection, HTTPException
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
from pathlib import Path
import re
import secrets
import signal
import socket
import subprocess
import sys
from tempfile import TemporaryDirectory
from threading import Condition, Event, Lock, Thread
import time
if __package__:
    from .trial_log import TrialLog, FINGERS
else:
    from trial_log import TrialLog, FINGERS


FIRMWARE = Path(__file__).resolve().parent
PROJECT = FIRMWARE.parent
PRESSURE_WINDOW = 12.0
PRESSURE_LINE = re.compile(r"PRESSURE,([0-9]{1,4}),([0-9]{1,4})")
FOLLOW_LINE = re.compile(
    r"FOLLOW,([0-9]{3}),([0-9]{3}),([0-9]{1,4}),([0-9]{1,4}),([0-9]{1,4}),([0-9]{1,4}),"
    r"([0-9]{1,10}),([0-9]{1,3}),([0-9]{1,3})"
)
CONTACT_LINE = re.compile(r"CONTACT,([0-9]{1,3}),([0-9]{1,3}),([0-9]{1,4}),([0-9]{1,4})")
FOLLOW_ERROR = re.compile(r"(?:ERR |RESULT FOLLOW_)")
CONTROL_STOPPED = "Control stopped."
TSF_CONNECTING = "Connecting to the TSF-85…"
FOLLOW_ERRORS = {
    "RESULT FOLLOW_SENSOR_LOST": "Control stopped because the wearable force signal was lost.",
    "RESULT FOLLOW_SENSOR_LOST A0": "Control stopped because the forefinger sensor (A0) disconnected.",
    "RESULT FOLLOW_SENSOR_LOST A1": "Control stopped because the thumb sensor (A1) disconnected.",
    "RESULT FOLLOW_LINK_LOST": "Control stopped because the force targets did not reach the Uno.",
    "ERR PWM_WRITE": "The Uno could not write PWM values to the servo driver.",
}
GELLO_LINK = Path("/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_D5C0B6CC50304A46462E3120FF0D1335-if00")
UNO_LINK = Path("/dev/serial/by-id/usb-Arduino__www.arduino.cc__0043_75834353430351409111-if00")
TSF_LINK = Path("/dev/serial/by-id/usb-Robotiq_Robotiq_Tactile_Sensor_040102101D050474-if00")
SAMPLE_STALE = 0.45
MUJOCO_RESET_TIMEOUT = 2.0
MUJOCO_STARTING = "Starting MuJoCo…"
MUJOCO_UNMANAGED = "MuJoCo started without a reset channel. Restart the control panel."
FOLLOW_KEEPALIVE = 0.10
FORCE_HISTORY_SIZE = 768
TSF_ZERO_SECONDS = 1.2
TSF_NOISE_MARGIN = 1.5
WEARABLE_FORCE_PER_COUNT = 3 * 9.80665 / 800
# Robotiq TSF User Guide v2.2, Table 5: typical sensitivity for even force over the pad.
TSF_FORCE_PER_COUNT = 0.011
# Panel order is thumb, forefinger. Each physical PWM channel reads the matching ADC pin.
PWM_CHANNELS = (1, 0)
PWM_MOUNTED_PEAKS = (374, 129)
MOUNTED_PEAKS = tuple(PWM_MOUNTED_PEAKS[channel] for channel in PWM_CHANNELS)
TARGETS = {
    (channel, pulse): (f"{command}{channel}", f"OK {reply} CH{channel}")
    for channel in (0, 1)
    for pulse, command, reply in ((205, "align", "ALIGN"), (410, "pull", "POSITION"))
}


class ServoSession:
    def __init__(self, demo, tsf_link=TSF_LINK, mode="tsf"):
        self.demo = demo
        self.tsf_link = tsf_link
        self.mode = mode
        self.source_generation = 0
        self.last = [None, None]
        self.events = deque(maxlen=200)
        self.pressure = deque(maxlen=640)  # 12 s at 50 Hz, plus timing margin
        self.follow_trace = deque(maxlen=640)
        self.chart_epoch = secrets.token_hex(8)
        self.scene = (None, None, "")
        self.trial = None
        self.changed = Condition()
        self.command_lock = Lock()
        self.ready = demo
        self.closed = False
        self.exit_code = 0
        self.process = None
        self.uno_backup = None
        self.uno_restored = False
        self.uno_generation = 0
        self.resetting = False
        self.device_errors = {}
        self.tsf_container = f"twift-tsf-{os.getpid()}"
        self.tsf_process = None
        self.tsf_frames = [deque(maxlen=128), deque(maxlen=128)]
        self.tsf_history = [deque(maxlen=FORCE_HISTORY_SIZE), deque(maxlen=FORCE_HISTORY_SIZE)]
        self.tsf_zero = [None, None]
        self.tsf_noise = [0, 0]
        self.tsf_graph_zero = [None, None]
        self.mujoco_process = None
        self.mujoco_control = None
        self.mujoco_reset_ack = None
        self.mujoco_active = None
        self.mujoco_history = [deque(maxlen=FORCE_HISTORY_SIZE), deque(maxlen=FORCE_HISTORY_SIZE)]
        self.mujoco_message = ""
        self.follow_stop = None
        self.follow_scale = 1.0
        self.releasing = False
        self.follow_targets = [None, None]
        self.follow_inputs = [None, None]
        self.follow_pulses = [None, None]
        self.follow_message = ""
        self.tsf_message = ""
        self.follow_fault = False
        self.follow_ack = False
        self.follow_error = None
        self.calibrating_contact = False
        self.contact_pulses = [None, None]
        self.contact_baselines = None
        if not demo:
            self.connect_uno()

    def connect_uno(self):
        with self.changed:
            self.process = subprocess.Popen(
                [str(FIRMWARE / "servo_check.sh"), "--panel"],
                stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, bufsize=1, start_new_session=True,
            )
            self.uno_backup = None
            self.uno_restored = False
            self.uno_generation += 1
            self.ready = False
            self.events.clear()
            self.pressure.clear()
            self.follow_trace.clear()
            self.chart_epoch = secrets.token_hex(8)
            self.last = [None, None]
            self.follow_fault = False
            self.contact_pulses = [None, None]
            self.contact_baselines = None
            process = self.process
        Thread(target=self.read_output, args=(process,), daemon=True).start()

    def connect_tsf(self, link):
        with self.changed:
            self.tsf_message = TSF_CONNECTING
        try:
            toolchain = PROJECT / ".toolchain"
            sdk = toolchain / "robotiq-sdk/tsf/sensor_quickstart"
            deps = toolchain / "tsf-python"
            if not (sdk / "protocol.py").is_file() or not (deps / "serial").is_dir():
                raise RuntimeError("TWIFT is missing the Robotiq SDK or pyserial.")
            device = link.resolve(strict=True)
            self.tsf_process = subprocess.Popen([
                "docker", "run", "--rm", "--name", self.tsf_container,
                "--pull=never", "--network", "none", "--read-only",
                "--cap-drop", "ALL", "--security-opt", "no-new-privileges",
                "--user", f"{os.getuid()}:{os.getgid()}", "--group-add", str(device.stat().st_gid),
                "--device", f"{device}:/dev/twift-tsf", "-e", "PYTHONPATH=/deps:/sdk",
                "-e", "PYTHONDONTWRITEBYTECODE=1",
                "--mount", f"type=bind,src={sdk},dst=/sdk,readonly",
                "--mount", f"type=bind,src={deps},dst=/deps,readonly",
                "--mount", f"type=bind,src={FIRMWARE / 'tsf_stream.py'},dst=/stream.py,readonly",
                "--entrypoint", "/usr/local/bin/python3", "baewooyeol/gello:latest", "-u", "/stream.py", "/dev/twift-tsf",
            ], stdout=subprocess.PIPE, text=True)
        except (OSError, RuntimeError) as error:
            with self.changed:
                self.tsf_message = str(error)
            return
        Thread(target=self.read_tsf, args=(self.tsf_process,), daemon=True).start()

    def read_tsf(self, process):
        with process.stdout as stream:
            for line in stream:
                try:
                    samples = json.loads(line)
                except ValueError:
                    continue
                if not isinstance(samples, dict):
                    continue
                with self.changed:
                    now = time.monotonic()
                    if process is not self.tsf_process:
                        return
                    received = False
                    for finger in (0, 1):
                        frame = samples.get(str(finger))
                        if isinstance(frame, list) and len(frame) == 28 and all(type(v) is int and 0 <= v <= 65535 for v in frame):
                            self.record_tsf_frame(finger, now, frame)
                            received = True
                    if received:
                        self.tsf_message = ""
                        self.changed.notify_all()
        with self.changed:
            if process is self.tsf_process:
                self.tsf_message = "The TSF-85 stream ended. Check the USB connection and select Reconnect."
            self.changed.notify_all()

    def connect_mujoco(self):
        with self.changed:
            self.mujoco_message = MUJOCO_STARTING
            self.mujoco_active = None
        try:
            if self.mujoco_control is None:
                self.mujoco_control = TemporaryDirectory(prefix="twift-mujoco-")
            self.request_mujoco(self.mode == "mujoco")
            command = [str(PROJECT / "run.sh"), "--force-stream"]
            if self.demo:
                command.append("--demo")
            process = subprocess.Popen(
                command, cwd=PROJECT,
                env={**os.environ, "TWIFT_MUJOCO_CONTROL_DIR": self.mujoco_control.name},
                stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
            )
        except OSError as error:
            with self.changed:
                self.mujoco_message = str(error)
            return
        with self.changed:
            self.mujoco_process = process
        Thread(target=self.read_mujoco, args=(process,), daemon=True).start()

    def request_mujoco(self, active, token=None):
        directory = Path(self.mujoco_control.name)
        pending = directory / "next-mode"
        command = "active" if active else "paused"
        if token:
            command += " " + token
        pending.write_text(command + "\n", encoding="ascii")
        pending.replace(directory / "mode")

    def reset_mujoco_trial(self):
        # Called with command_lock and changed held. wait_for releases only
        # changed, so the reader can publish a new scene without mode switches.
        process = self.mujoco_process
        if process is None or process.poll() is not None or self.mujoco_control is None:
            raise RuntimeError("MuJoCo is unavailable. Select Reconnect.")
        if self.mujoco_message == MUJOCO_UNMANAGED:
            raise RuntimeError(MUJOCO_UNMANAGED)
        token = secrets.token_hex(8)
        self.mujoco_reset_ack = None
        self.request_mujoco(True, token)
        self.changed.wait_for(
            lambda: (self.mujoco_reset_ack == token and self.scene[0] is not None)
            or self.mujoco_message == MUJOCO_UNMANAGED
            or self.mujoco_process is not process or process.poll() is not None
            or not self.ready or self.closed,
            timeout=MUJOCO_RESET_TIMEOUT,
        )
        if self.mujoco_message == MUJOCO_UNMANAGED:
            raise RuntimeError(MUJOCO_UNMANAGED)
        if (self.mujoco_reset_ack != token or self.scene[2] != "running"
                or process.poll() is not None or self.mujoco_active is not True):
            raise RuntimeError("MuJoCo reset was not confirmed. Select Reconnect and try again.")

    def read_mujoco(self, process):
        with process.stdout as stream:
            for line in stream:
                if line.startswith("SIM,"):
                    status = line.strip().split(",", 2)
                    with self.changed:
                        if self.mujoco_process is not process:
                            return
                        if status[1] in ("active", "paused"):
                            self.mujoco_active = status[1] == "active"
                            # The first managed force frame confirms that the mode file was read.
                            self.mujoco_message = MUJOCO_STARTING if self.mujoco_active and self.mode == "mujoco" else ""
                        elif status[1] == "reset" and len(status) == 3:
                            # The next FORCE line belongs to the restored scene.
                            self.mujoco_reset_ack = status[2]
                            self.scene = (None, None, "")
                            for history in self.mujoco_history:
                                history.clear()
                            self.chart_epoch = secrets.token_hex(8)
                        elif status[1] == "error" and len(status) == 3:
                            self.mujoco_active = None
                            self.mujoco_message = status[2]
                            for history in self.mujoco_history:
                                history.clear()
                        self.changed.notify_all()
                    continue
                if not line.startswith("FORCE,"):
                    print(line, end="", flush=True)
                    continue
                try:
                    fields = line.strip().split(",")
                    left, right = map(float, fields[1:3])
                    if len(fields) == 3:
                        # Standalone streams cannot acknowledge a trial reset.
                        with self.changed:
                            if self.mujoco_process is not process:
                                return
                            if self.mujoco_message != MUJOCO_UNMANAGED:
                                self.mujoco_active = None
                                self.mujoco_message = MUJOCO_UNMANAGED
                                for history in self.mujoco_history:
                                    history.clear()
                                self.changed.notify_all()
                        continue
                    if len(fields) != 6:
                        continue
                    sim_time = float(fields[3])
                    height = float(fields[4]) if fields[4] else None
                    if not math.isfinite(sim_time) or (height is not None and not math.isfinite(height)):
                        continue
                    if fields[5] not in ("running", "lifted", "crushed", "dropped", "extracted"):
                        continue
                    scene = (sim_time, height, fields[5])
                except ValueError:
                    continue
                if not all(math.isfinite(force) and force >= 0 for force in (left, right)):
                    continue
                with self.changed:
                    if self.mujoco_process is not process:
                        return
                    if self.mode != "mujoco" or self.mujoco_active is not True:
                        continue
                    now = time.monotonic()
                    self.scene = scene
                    for history, force in zip(self.mujoco_history, (left, right)):
                        history.append((now, force))
                    self.mujoco_message = ""
                    self.changed.notify_all()
        status = process.wait()
        with self.changed:
            if self.mujoco_process is process:
                self.mujoco_active = None
                for history in self.mujoco_history:
                    history.clear()
                self.mujoco_message = (
                    "MuJoCo could not start or stopped unexpectedly. Check the terminal and select Reconnect."
                    if status else "MuJoCo window closed. Select Reconnect to open it again."
                )
                self.changed.notify_all()

    def record_tsf_frame(self, finger, now, frame):
        # Caller holds the session lock. Only the short zeroing window needs raw taxels.
        frames = self.tsf_frames[finger]
        history = self.tsf_history[finger]
        frames.append((now, frame))
        if self.tsf_zero[finger] is not None:
            history.append((now, self.tsf_counts(frame, self.tsf_zero[finger], self.tsf_noise[finger])))
            return
        zero = self.tsf_graph_zero[finger]
        if zero is not None:
            history.append((now, self.tsf_counts(frame, zero)))
        elif len(frames) == 8:
            zero = self.average_taxels([sample for _, sample in frames])
            self.chart_epoch = secrets.token_hex(8)
            self.tsf_graph_zero[finger] = zero
            history.extend((stamp, self.tsf_counts(sample, zero)) for stamp, sample in frames)

    @staticmethod
    def usb_port(link):
        try:
            return str(link.resolve(strict=True)) if link.is_char_device() else None
        except OSError:
            return None

    def device_status(self):
        gel = self.usb_port(GELLO_LINK)
        uno = self.usb_port(UNO_LINK)
        with self.changed:
            now = time.monotonic()
            uno_stream = bool(self.ready and self.pressure and now - self.pressure[-1][0] < SAMPLE_STALE)
            status = {
                "gello": {"port": gel},
                "wearable": {"port": uno, "stream": uno_stream, "error": self.device_errors.get("wearable")},
                "mode": self.mode,
                "source_generation": self.source_generation,
            }
            if self.mode == "mujoco":
                live = all(history and now - history[-1][0] < SAMPLE_STALE for history in self.mujoco_history)
                status["mujoco"] = {"stream": live, "error": self.mujoco_message}
            else:
                fingers = [i for i, entry in enumerate(self.tsf_loads(now)) if entry["connected"]]
                status["tsf"] = {"port": self.usb_port(self.tsf_link), "fingers": fingers,
                                 "error": self.device_errors.get("tsf") or self.tsf_message}
            return status

    def stop_tsf(self):
        process = self.tsf_process
        if process is None:
            return
        if process.poll() is None:
            try:
                process.terminate()
            except ProcessLookupError:
                pass
            process.wait(timeout=5)
        # Docker can exit before its container is removed. Keep the reader tracked until it is gone.
        remaining = subprocess.run(
            ["docker", "ps", "-q", "--filter", f"name=^/{self.tsf_container}$"],
            capture_output=True, text=True, timeout=5,
        )
        if remaining.returncode:
            raise RuntimeError("Could not check whether the TSF-85 reader stopped.")
        if remaining.stdout.strip():
            stopped = subprocess.run(
                ["docker", "stop", "--timeout", "3", self.tsf_container],
                capture_output=True, text=True, timeout=6,
            )
            if stopped.returncode:
                raise RuntimeError("Could not stop the TSF-85 reader.")
        with self.changed:
            self.tsf_process = None

    def stop_mujoco(self):
        process = self.mujoco_process
        if process is not None and process.poll() is None:
            try:
                process.terminate()
            except ProcessLookupError:
                pass
            process.wait(timeout=8)
        with self.changed:
            self.mujoco_process = None
            self.mujoco_active = None

    def clear_source_data(self):
        # Caller holds self.changed.
        for history in (*self.tsf_frames, *self.tsf_history, *self.mujoco_history):
            history.clear()
        self.tsf_zero = [None, None]
        self.tsf_noise = [0, 0]
        self.tsf_graph_zero = [None, None]
        self.tsf_message = ""
        self.mujoco_message = ""
        self.source_generation += 1
        self.chart_epoch = secrets.token_hex(8)
        self.scene = (None, None, "")

    def set_mode(self, mode):
        with self.command_lock:
            if self.closed:
                raise RuntimeError("The control session has ended.")
            if mode == self.mode:
                return self.device_status()
            with self.changed:
                if self.follow_stop is not None:
                    raise RuntimeError("Stop Control before switching force sources.")
                self.resetting = True
            try:
                if mode == "mujoco":
                    self.stop_tsf()
                elif self.mujoco_process is not None and self.mujoco_process.poll() is None:
                    self.request_mujoco(False)
                with self.changed:
                    self.clear_source_data()
                    self.mode = mode
                if self.mujoco_process is None or self.mujoco_process.poll() is not None:
                    self.connect_mujoco()
                elif mode == "mujoco":
                    with self.changed:
                        if self.mujoco_active:
                            self.mujoco_message = "Waiting for MuJoCo force data…"
                    self.request_mujoco(True)
                if mode == "tsf" and not self.demo:
                    self.connect_tsf(self.tsf_link)
            finally:
                with self.changed:
                    self.resetting = False
            return self.device_status()

    def recheck_uno(self):
        process = self.process
        if not self.usb_port(UNO_LINK):
            raise RuntimeError("The wearable USB port was not found.")
        if process is not None and process.poll() is None:
            with self.changed:
                if not self.changed.wait_for(lambda: self.ready or process.poll() is not None, timeout=3):
                    raise RuntimeError("The wearable is connecting. Check again in a moment.")
                if self.ready:
                    started = time.monotonic()
                    self.events.clear()
                    process.stdin.write("off\n")
                    process.stdin.flush()
                    self.changed.wait_for(lambda: "OK OFF" in self.events or not self.ready, timeout=2)
                    if self.ready and "OK OFF" in self.events:
                        if self.changed.wait_for(lambda: self.pressure and self.pressure[-1][0] >= started, timeout=1):
                            self.follow_fault = False
                            return
                    if process.poll() is None and self.ready:
                        raise RuntimeError("The wearable did not confirm PWM shutdown or provide fresh sensor readings.")
            process.wait(timeout=6)
        if process is not None and process.returncode and not self.uno_restored:
            if process.returncode == 3 and self.uno_backup is None:
                raise RuntimeError("The original Uno firmware backup was not found.")
            if self.uno_backup is not None and (self.uno_backup / "flash-before.bin").is_file():
                recovery = subprocess.run(
                    [str(FIRMWARE / "servo_check.sh"), "--restore-panel", str(self.uno_backup)], timeout=30,
                )
                if recovery.returncode:
                    raise RuntimeError("Could not restore the original Uno firmware. The backup was saved.")
            elif process.returncode == 3:
                raise RuntimeError("The original Uno firmware backup is incomplete.")
        self.connect_uno()

    def reset_connections(self):
        with self.command_lock:
            if self.closed:
                raise RuntimeError("The control session has ended.")
            with self.changed:
                self.resetting = True
                self.device_errors.clear()
            try:
                self.stop_follow()
                if not self.demo:
                    try:
                        self.recheck_uno()
                    except (OSError, RuntimeError, subprocess.TimeoutExpired) as error:
                        with self.changed:
                            self.device_errors["wearable"] = str(error)
                self.stop_tsf()
                self.stop_mujoco()
                with self.changed:
                    self.clear_source_data()
                self.connect_mujoco()
                if self.mode == "tsf" and not self.demo:
                    self.connect_tsf(self.tsf_link)
                with self.changed:
                    if self.mode == "mujoco":
                        self.changed.wait_for(lambda: self.mujoco_message != MUJOCO_STARTING, timeout=3)
                    elif not self.demo:
                        self.changed.wait_for(
                            lambda: self.tsf_message != TSF_CONNECTING
                            or any(self.tsf_frames),
                            timeout=2.5,
                        )
            finally:
                with self.changed:
                    self.resetting = False
        return self.device_status()

    @staticmethod
    def average_taxels(frames):
        return [round(sum(cell) / len(frames)) for cell in zip(*frames)]

    @staticmethod
    def tsf_counts(raw, zero, noise=0):
        positive = sum(count - base for count, base in zip(raw, zero) if count > base)
        return max(0, positive - noise)

    def tsf_loads(self, now):
        result = []
        for frames, zero, history in zip(self.tsf_frames, self.tsf_zero, self.tsf_history):
            if not frames or now - frames[-1][0] >= SAMPLE_STALE:
                result.append({"connected": False, "counts": None, "raw": None})
                continue
            _, raw = frames[-1]
            corrected = history[-1][1] if zero is not None and history else None
            result.append({"connected": True, "counts": corrected, "raw": raw})
        return result

    def tsf_state(self):
        with self.changed:
            return {
                "fingers": self.tsf_loads(time.monotonic()), "status": self.tsf_message,
                "active": self.follow_stop is not None, "targets": self.follow_targets.copy(),
                "inputs": self.follow_inputs.copy(),
                "pulses": self.follow_pulses.copy(), "message": self.follow_message,
                "last": self.last.copy(),
                "mode": self.mode,
                "follow_scale": self.follow_scale,
            }

    def zero_tsf(self):
        with self.command_lock, self.changed:
            if self.mode != "tsf":
                raise RuntimeError("TSF-85 zero calibration is only available in TSF-85 mode.")
            if self.follow_stop is not None:
                raise RuntimeError("Stop control before zeroing the TSF-85.")
            start = time.monotonic()
            if not any(finger["connected"] for finger in self.tsf_loads(start)):
                raise RuntimeError("Wait for TSF-85 sensor readings before zeroing.")
            self.changed.wait_for(lambda: self.closed, timeout=TSF_ZERO_SECONDS)
            if self.closed:
                raise RuntimeError("The control session has ended.")
            now = time.monotonic()
            baselines = [None, None]
            noise = [0, 0]
            for finger, frames in enumerate(self.tsf_frames):
                if not frames or now - frames[-1][0] >= SAMPLE_STALE:
                    continue
                recent = [frame for timestamp, frame in frames if start <= timestamp <= now]
                if len(recent) < 8:
                    continue
                baseline = self.average_taxels(recent)
                noise[finger] = round(max(self.tsf_counts(frame, baseline) for frame in recent) * TSF_NOISE_MARGIN)
                baselines[finger] = baseline
            if all(value is None for value in baselines):
                raise RuntimeError("TSF-85 sensor readings stopped during zero calibration.")
            previous_zeros = self.tsf_zero
            self.chart_epoch = secrets.token_hex(8)
            self.tsf_zero = baselines
            self.tsf_noise = noise
            for history, baseline, previous_zero in zip(self.tsf_history, baselines, previous_zeros):
                if baseline is not None:
                    history.clear()
                    history.append((now, 0))
                elif previous_zero is not None:
                    history.clear()

    def calibrate_contact(self):
        with self.command_lock, self.changed:
            if not self.ready or self.closed or self.follow_stop is not None or self.follow_fault or self.demo:
                raise RuntimeError("Stop control and connect the wearable before calibrating contact positions.")
            self.contact_pulses = [None, None]
            self.contact_baselines = None
            self.calibrating_contact = True
            self.events.clear()
            try:
                self.process.stdin.write("contact\n")
                self.process.stdin.flush()
                completed = self.changed.wait_for(
                    lambda: "OK OFF" in self.events or not self.ready
                    or "ERR OFF_UNCONFIRMED TURN_SERVO_POWER_OFF" in self.events,
                    timeout=19,
                )
                error = next((line for line in self.events if line.startswith("ERR ")), None)
                if not completed or "OK OFF" not in self.events or (error is None and self.contact_baselines is None):
                    self.follow_fault = True
                    raise RuntimeError("The Uno did not confirm that calibration was complete and PWM was disabled.")
                if error:
                    raise RuntimeError({
                        "ERR CONTACT_BASELINE": "Could not read the wearable sensor with the motor released.",
                        "ERR CONTACT_SENSOR_LOST": "The wearable force signal was lost during contact calibration.",
                        "ERR CONTACT_LINK_LOST": "Communication with the Uno was lost during contact calibration.",
                        "ERR CONTACT_TIMEOUT": "Timed out while finding the contact position.",
                    }.get(error, error))
                self.last = [205, 205]
                return {"contact_pulses": self.contact_pulses.copy(), "baselines": self.contact_baselines.copy()}
            finally:
                self.calibrating_contact = False

    def start_follow(self, settings, wearable_scale=1.0):
        with self.command_lock, self.changed:
            if not self.ready or self.closed or self.follow_stop is not None or self.follow_fault:
                raise RuntimeError("Check the Uno connection and start control again.")
            now = time.monotonic()
            if not self.demo and (self.process.poll() is not None or not self.pressure or now - self.pressure[-1][0] >= SAMPLE_STALE):
                raise RuntimeError("Wait for wearable sensor readings before starting control.")
            history = self.mujoco_history if self.mode == "mujoco" else self.tsf_history
            if self.mode == "mujoco":
                self.reset_mujoco_trial()
                now = time.monotonic()
                if (not self.ready or self.closed or (not self.demo and self.process.poll() is not None)
                        or not self.pressure or now - self.pressure[-1][0] >= SAMPLE_STALE):
                    raise RuntimeError("Wait for wearable sensor data before starting control.")
                if any(not history[finger] or now - history[finger][-1][0] >= SAMPLE_STALE
                       for finger, _, _ in settings.values()):
                    raise RuntimeError("Wait for MuJoCo force data before starting control.")
            else:
                loads = self.tsf_loads(now)
                if any(loads[finger]["counts"] is None for finger, _, _ in settings.values()):
                    raise RuntimeError("Check the selected TSF-85 sensor connections and zero calibration.")
            samples = [sample[1:] for sample in self.pressure if now - sample[0] < 0.4]
            if len(samples) < 3:
                raise RuntimeError("Wait for the wearable to collect baseline readings.")
            zeros = self.contact_baselines or [round(sum(channel) / len(samples)) for channel in zip(*samples)]
            if any(zeros[PWM_CHANNELS[channel]] < 3 or zeros[PWM_CHANNELS[channel]] + MOUNTED_PEAKS[channel] > 1023 for channel in settings):
                raise RuntimeError("Release the wearable and check its sensor connections.")
            simulated = self.mode == "mujoco"
            routes = {}
            for channel, name in enumerate(FINGERS):
                finger, gain, limit = settings.get(channel, (channel, 1 / TSF_FORCE_PER_COUNT, 0))
                routes[name] = dict(pin=PWM_CHANNELS[channel], source=finger, enabled=channel in settings,
                                    units_per_newton=1.0 if simulated else gain,
                                    limit_adc=min(MOUNTED_PEAKS[channel], round(limit / WEARABLE_FORCE_PER_COUNT)))
            if not self.demo:
                # Create files before enabling any outputs. Streaming is asynchronous.
                self.trial = TrialLog(
                    mode=self.mode, task=os.environ.get("TWIFT_MUJOCO_TASK", "cups") if simulated else "pads",
                    divisor=wearable_scale, baselines=zeros, contacts=self.contact_pulses, channels=routes,
                    adc_scale=WEARABLE_FORCE_PER_COUNT, calibrated=bool(self.contact_baselines and all(self.contact_pulses)),
                    tsf_zero=None if simulated else self.tsf_zero, tsf_noise=None if simulated else self.tsf_noise,
                )
                self.trial_sources = [history[route["source"]] for route in routes.values()]
            self.follow_stop = Event()
            self.follow_trace.clear()
            self.follow_scale = wearable_scale
            self.follow_message = "Tracking MuJoCo force." if self.mode == "mujoco" else "Tracking TSF-85 force."
            self.follow_targets = [None, None]
            self.follow_inputs = [None, None]
            self.follow_pulses = [None, None]
            self.follow_ack = False
            self.follow_error = None
            self.events.clear()
            Thread(target=self.follow, args=(routes, zeros, self.follow_stop), daemon=True).start()

    def follow(self, routes, zeros, stop):
        status = CONTROL_STOPPED
        command_sent = False
        began = time.monotonic()
        sent_at = began
        last_values = None
        last_samples = [None, None]
        simulated = self.mode == "mujoco"
        history = self.mujoco_history if simulated else self.tsf_history
        feedback_divisor = self.follow_scale
        channels = [(i, route["pin"], history[route["source"]], route["units_per_newton"],
                     route["limit_adc"], route["limit_adc"] * WEARABLE_FORCE_PER_COUNT)
                    for i, route in enumerate(routes.values()) if route["enabled"]]
        contacts = [self.contact_pulses[PWM_CHANNELS.index(channel)] or 0 for channel in (0, 1)]
        start_fields = f" {zeros[0]} {zeros[1]} {contacts[0]} {contacts[1]}"
        values = [1024, 1024]
        try:
            while not stop.is_set():
                with self.changed:
                    if stop.is_set():
                        break
                    now = time.monotonic()
                    if not self.ready or self.closed or not self.pressure or now - self.pressure[-1][0] >= SAMPLE_STALE:
                        raise RuntimeError("The wearable force signal was lost.")
                    if self.follow_error or (not self.demo and now - began >= 0.55 and not self.follow_ack):
                        raise RuntimeError(FOLLOW_ERRORS.get(self.follow_error, self.follow_error)
                                           or "The Uno did not acknowledge the force control command.")
                    for channel, pin, samples, units, raw_limit, ceiling in channels:
                        if not samples or now - samples[-1][0] >= SAMPLE_STALE:
                            raise RuntimeError("The MuJoCo force stream was lost." if simulated else "The TSF-85 sensor signal was lost.")
                        sample = samples[-1][1]
                        if sample == last_samples[channel]:
                            continue
                        last_samples[channel] = sample
                        input_force = sample / units
                        force = min(input_force / feedback_divisor, ceiling)
                        relative = min(raw_limit, int(force / WEARABLE_FORCE_PER_COUNT))
                        values[pin] = zeros[pin] + relative if relative else 0
                        self.follow_inputs[channel] = round(input_force, 2)
                        self.follow_targets[channel] = round(force, 2)
                    if not self.demo and (
                        not command_sent or (self.follow_ack and (values != last_values or now - sent_at >= FOLLOW_KEEPALIVE))
                    ):
                        command = f"target {values[0]} {values[1]}" if command_sent else f"follow {values[0]} {values[1]}{start_fields}"
                        self.process.stdin.write(command + "\n")
                        self.process.stdin.flush()
                        command_sent = True
                        last_values = values.copy()
                        sent_at = now
                    self.changed.wait(timeout=FOLLOW_KEEPALIVE)
        except (OSError, RuntimeError) as error:
            status = str(error)
        finally:
            with self.changed:
                if command_sent and self.ready and self.process.poll() is None:
                    try:
                        self.events.clear()
                        self.process.stdin.write("off\n")
                        self.process.stdin.flush()
                        if not self.changed.wait_for(lambda: "OK OFF" in self.events or not self.ready, timeout=1.0) or "OK OFF" not in self.events:
                            raise RuntimeError("The Uno did not confirm that PWM was disabled.")
                    except (OSError, RuntimeError) as error:
                        self.follow_fault = True
                        status += f" · {error}"
                if self.trial and (not self.releasing or status != CONTROL_STOPPED):
                    self.trial.finish(status if status != CONTROL_STOPPED else "session_ended_without_release")
                self.follow_message = status
                self.follow_stop = None
                self.follow_targets = [None, None]
                self.follow_inputs = [None, None]
                self.follow_pulses = [None, None]
                self.changed.notify_all()

    def stop_follow(self):
        with self.changed:
            if self.follow_stop is not None:
                self.follow_stop.set()
                self.changed.notify_all()
                if not self.changed.wait_for(lambda: self.follow_stop is None, timeout=2.0):
                    raise RuntimeError("Waiting for the Uno to confirm that control has stopped.")

    def stop_and_release(self):
        with self.command_lock:
            with self.changed:
                self.releasing = True
            try:
                self.stop_follow()
                with self.changed:
                    self.last = [None, None]
                    if not self.ready or self.closed:
                        raise RuntimeError("Control stopped, but the Uno is unavailable for release.")
                    if not self.demo:
                        self.events.clear()
                        self.process.stdin.write("release\n")
                        self.process.stdin.flush()
                        completed = self.changed.wait_for(
                            lambda: "OK RELEASED" in self.events
                            or any(line.startswith("ERR ") for line in self.events) or not self.ready,
                            timeout=2.0,
                        )
                        if not completed or "OK RELEASED" not in self.events:
                            raise RuntimeError("Control stopped, but release to PWM 205 could not be confirmed.")
                    self.last = [205, 205]
                    self.follow_message = "Control stopped. Both motors released to PWM 205."
                    if self.trial and not self.trial.done.is_set():
                        self.trial.finish(self.follow_error or ("control_fault" if self.follow_fault else ""))
            except (OSError, RuntimeError) as error:
                with self.changed:
                    self.follow_fault = True
                    self.follow_message = str(error)
                    if self.trial and not self.trial.done.is_set():
                        self.trial.finish(str(error))
                raise
            finally:
                with self.changed:
                    self.releasing = False
            if self.trial:
                self.trial.thread.join(timeout=0.3)
            return self.tsf_state()

    def record_follow(self, line):
        match = FOLLOW_LINE.fullmatch(line)
        if not match:
            return
        p0, p1, a0, a1, t0, t1, tick, c0, c1 = map(int, match.groups())
        if (not 205 <= p0 <= 410 or not 205 <= p1 <= 410 or max(a0, a1) > 1023
                or max(t0, t1) > 1024 or tick > 0xFFFFFFFF
                or (c0 and not 205 <= c0 <= 410) or (c1 and not 205 <= c1 <= 410)):
            return
        with self.changed:
            stamp = time.monotonic()
            self.pressure.append((stamp, a0, a1))
            self.follow_pulses = [p1, p0]
            self.contact_pulses = [c1 or None, c0 or None]
            if self.trial and self.follow_stop is not None and not self.trial.done.is_set():
                sources = tuple(series[-1] if series else None for series in self.trial_sources)
                self.trial.submit(stamp, tick, (a0, a1), (t0, t1), (p0, p1), sources,
                                  tuple(self.contact_pulses), self.scene)
            self.follow_trace.append((tick, a0, a1, t0, t1, p0, p1))
            self.changed.notify_all()

    def trace_state(self):
        with self.changed:
            return {
                "columns": ["uno_ms", "a0", "a1", "target_a0", "target_a1", "pwm0", "pwm1"],
                "samples": list(self.follow_trace),
                "follow_scale": self.follow_scale,
            }

    def read_output(self, process):
        with process.stdout as stream:
            for raw in stream:
                line = raw.strip()
                if not line:
                    continue
                if line.startswith("PRESSURE,"):
                    match = PRESSURE_LINE.fullmatch(line)
                    if match:
                        a0, a1 = map(int, match.groups())
                        if max(a0, a1) <= 1023:
                            with self.changed:
                                self.pressure.append((time.monotonic(), a0, a1))
                                self.changed.notify_all()
                    continue
                if line.startswith("FOLLOW,"):
                    self.record_follow(line)
                    continue
                print(line, flush=True)
                with self.changed:
                    contacts = CONTACT_LINE.fullmatch(line)
                    if contacts and self.calibrating_contact:
                        values = list(map(int, contacts.groups()))
                        self.contact_pulses = [values[channel] or None for channel in PWM_CHANNELS]
                        self.contact_baselines = values[2:]
                    self.events.append(line)
                    if line.startswith("Uno backup: "):
                        self.uno_backup = Path(line.removeprefix("Uno backup: "))
                    elif line == "Original Uno firmware restored and verified.":
                        self.uno_restored = True
                    if line.startswith("READY:"):
                        self.ready = True
                        self.device_errors.pop("wearable", None)
                    if self.follow_stop is not None:
                        if line == "OK FOLLOW":
                            self.follow_ack = True
                        elif self.follow_error is None and FOLLOW_ERROR.match(line):
                            self.follow_error = line
                    self.changed.notify_all()
        process.wait()
        with self.changed:
            self.ready = False
            self.changed.notify_all()

    def state(self):
        with self.changed:
            connected = "ready" if self.ready else "starting"
            if self.closed or (self.process is not None and self.process.poll() is not None):
                connected = "closed"
            return {
                "connection": connected, "demo": self.demo, "last": self.last.copy(),
                "trial": self.trial.name if self.trial else None,
                "trial_error": self.trial.problem if self.trial else "",
                "mode": self.mode, "source_generation": self.source_generation,
                "source_error": self.mujoco_message if self.mode == "mujoco" else self.tsf_message,
                "following": self.follow_stop is not None, "releasing": self.releasing, "resetting": self.resetting,
                "uno_generation": self.uno_generation,
                "follow_message": self.follow_message,
                "follow_targets": self.follow_targets.copy(), "follow_pulses": self.follow_pulses.copy(),
                "follow_scale": self.follow_scale,
                "contact_pulses": self.contact_pulses.copy(), "calibrating_contact": self.calibrating_contact,
                "contact_baselines": self.contact_baselines.copy() if self.contact_baselines else None,
            }

    def pressure_state(self, since_us=0, epoch=None):
        # Snapshot the active source only. The browser can request incremental
        # data, while a plain GET retains the full trailing window.
        with self.changed:
            now = time.monotonic()
            mode, generation = self.mode, self.source_generation
            current = self.chart_epoch
            cutoff = now - PRESSURE_WINDOW
            if current != epoch or since_us > int(now * 1e6):
                since_us = 0

            def recent(series):
                if not since_us:
                    return tuple(series)
                chunk = []
                for sample in reversed(series):
                    if int(sample[0] * 1e6) <= since_us:
                        break
                    chunk.append(sample)
                return reversed(chunk)

            samples = recent(self.pressure)
            series = self.mujoco_history if mode == "mujoco" else self.tsf_history
            source = [recent(h) for h in series]
        unit = 1.0 if mode == "mujoco" else TSF_FORCE_PER_COUNT
        return {
            "window_ms": int(PRESSURE_WINDOW * 1000), "mode": mode, "source_generation": generation,
            "cursor": int(now * 1e6), "epoch": current, "delta": bool(since_us),
            "samples": [[round((now - stamp) * 1000), a0, a1] for stamp, a0, a1 in samples if stamp >= cutoff],
            "source_forces": [[[round((now - stamp) * 1000), value * unit]
                               for stamp, value in history if stamp >= cutoff] for history in source],
        }

    def position(self, channel, pulse):
        command, ack = TARGETS[(PWM_CHANNELS[channel], pulse)]
        with self.command_lock:
            with self.changed:
                if not self.ready or self.closed:
                    raise RuntimeError("Wait for the Uno to connect.")
                if self.follow_stop is not None or self.follow_fault:
                    raise RuntimeError("Stop control and check the Uno connection.")
                if not self.demo:
                    self.events.clear()
                    self.process.stdin.write(command + "\n")
                    self.process.stdin.flush()
                    settled = self.changed.wait_for(
                        lambda: (
                            (ack in self.events and "OK OFF" in self.events)
                            or any(line.startswith("ERR ") for line in self.events)
                            or not self.ready
                        ),
                        timeout=7.0,
                    )
                    if not settled or ack not in self.events or "OK OFF" not in self.events:
                        raise RuntimeError("The Uno did not confirm completion of the position command.")
                self.last[channel] = pulse
        return self.state()

    def close(self):
        with self.command_lock:
            self.stop_follow()
            with self.changed:
                if self.closed:
                    return self.exit_code
                self.closed = True
                self.ready = False
                self.changed.notify_all()
            if self.process is not None:
                if self.process.poll() is None:
                    try:
                        self.process.stdin.write("quit\n")
                        self.process.stdin.flush()
                    except BrokenPipeError:
                        pass
                self.process.stdin.close()
                self.exit_code = self.process.wait()
            try:
                self.stop_tsf()
            finally:
                self.stop_mujoco()
                if self.mujoco_control is not None:
                    self.mujoco_control.cleanup()
            return self.exit_code


def make_handler(session, token, port):
    page_path = FIRMWARE / "twift_panel.html"
    local = f"127.0.0.1:{port}"

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def send(self, status, content, mime="application/json"):
            self.send_response(status)
            self.send_header("Content-Type", mime + "; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Content-Security-Policy",
                             "default-src 'none'; style-src 'unsafe-inline'; "
                             "script-src 'unsafe-inline'; connect-src 'self'; frame-ancestors 'none'")
            self.send_header("Content-Length", str(len(content)))
            self.end_headers()
            self.wfile.write(content)

        def json(self, status, body):
            self.send(status, json.dumps(body, ensure_ascii=False).encode())

        def do_GET(self):
            if self.headers.get("Host") != local:
                self.json(403, {"error": "Open the control panel using the local address."})
            elif self.path == "/":
                page = (
                    page_path.read_text(encoding="utf-8").replace("__TWIFT_TOKEN__", token)
                    .replace("__WEARABLE_FORCE_PER_COUNT__", str(WEARABLE_FORCE_PER_COUNT))
                    .replace("__TARGET_LIMITS__", json.dumps([round(n * WEARABLE_FORCE_PER_COUNT, 2) for n in MOUNTED_PEAKS]))
                ).encode()
                self.send(200, page, "text/html")
            elif self.path == "/api/state":
                self.json(200, session.state())
            elif self.path == "/api/pressure":
                self.json(200, session.pressure_state())
            elif cursor := re.fullmatch(r"/api/pressure[?]since=([0-9]{1,17})&epoch=([0-9a-f]{16})", self.path):
                self.json(200, session.pressure_state(int(cursor[1]), cursor[2]))
            elif self.path == "/api/follow/trace":
                self.json(200, session.trace_state())
            elif self.path == "/api/tsf":
                self.json(200, session.tsf_state())
            elif self.path == "/api/devices":
                self.json(200, session.device_status())
            else:
                self.json(404, {"error": "Page not found."})

        def do_POST(self):
            if (
                self.headers.get("Host") != local
                or self.headers.get("Origin") != f"http://{local}"
                or self.headers.get("X-TWIFT-Control") != token
            ):
                self.json(403, {"error": "Reload the control panel."})
                return
            if self.path == "/api/reset":
                try:
                    self.json(200, session.reset_connections())
                except (OSError, RuntimeError, subprocess.TimeoutExpired) as error:
                    self.json(503, {"error": str(error)})
                return
            mode = re.fullmatch(r"/api/mode/(tsf|mujoco)", self.path)
            if mode:
                try:
                    self.json(200, session.set_mode(mode[1]))
                except (OSError, RuntimeError, subprocess.TimeoutExpired) as error:
                    self.json(503, {"error": str(error)})
                return
            if self.path == "/api/contact/calibrate":
                try:
                    self.json(200, session.calibrate_contact())
                except (OSError, RuntimeError) as error:
                    self.json(503, {"error": str(error)})
                return
            if self.path in ("/api/tsf/zero", "/api/tsf/start", "/api/tsf/stop"):
                try:
                    if self.path == "/api/tsf/zero":
                        session.zero_tsf()
                    elif self.path == "/api/tsf/stop":
                        self.json(200, session.stop_and_release())
                        return
                    else:
                        length = int(self.headers.get("Content-Length", "0"))
                        if not 0 < length <= 512:
                            raise ValueError("Check the force control settings.")
                        settings = json.loads(self.rfile.read(length))
                        wearable_scale = 1.0
                        if isinstance(settings, dict) and "channels" in settings:
                            wearable_scale = settings.get("wearable_scale", 1.0)
                            settings = settings["channels"]
                        if type(wearable_scale) not in (int, float) or not math.isfinite(wearable_scale) or wearable_scale <= 0:
                            raise ValueError("Enter a positive wearable scale.")
                        force_per_count = WEARABLE_FORCE_PER_COUNT * wearable_scale
                        if force_per_count <= 0 or not math.isfinite(1023 * force_per_count):
                            raise ValueError("The wearable scale is outside the supported numeric range.")
                        if not isinstance(settings, dict) or not settings or not settings.keys() <= {"0", "1"}:
                            raise ValueError("Select a motor for force control.")
                        channels = {}
                        for key, values in settings.items():
                            channel = int(key)
                            if not isinstance(values, list) or len(values) != 3:
                                raise ValueError("Enter the TSF-85 sensor, counts per newton, and wearable force limit.")
                            finger, counts, wearable_limit = values
                            if counts is None:
                                counts = 1 / TSF_FORCE_PER_COUNT
                            if (
                                type(finger) is not int or finger not in (0, 1)
                                or type(counts) not in (int, float) or not 0.01 <= counts <= 2000000
                                or type(wearable_limit) not in (int, float)
                                or not 0.01 <= wearable_limit <= round(MOUNTED_PEAKS[channel] * WEARABLE_FORCE_PER_COUNT, 2)
                            ):
                                raise ValueError("Check the TSF-85 calibration and the wearable force limit for each channel.")
                            channels[channel] = (finger, counts, wearable_limit)
                        if len({values[0] for values in channels.values()}) != len(channels):
                            raise ValueError("Select a different TSF-85 sensor for each motor.")
                        session.start_follow(channels, wearable_scale)
                    self.json(200, session.tsf_state())
                except (OSError, RuntimeError) as error:
                    self.json(503, {"error": str(error)})
                except (ValueError, OverflowError) as error:
                    self.json(400, {"error": str(error)})
                return
            if self.path == "/api/stop":
                try:
                    status = session.close()
                except (OSError, RuntimeError, subprocess.TimeoutExpired) as error:
                    self.json(503, {"error": str(error)})
                    return
                if status:
                    self.json(500, {"error": "The session ended. Check the terminal for firmware recovery errors."})
                else:
                    self.json(200, session.state())
                Thread(target=self.server.shutdown, daemon=True).start()
                return
            match = re.fullmatch(r"/api/position/([01])/(205|410)", self.path)
            if not match:
                self.json(404, {"error": "Unsupported position command."})
                return
            try:
                self.json(200, session.position(int(match[1]), int(match[2])))
            except (OSError, RuntimeError) as error:
                self.json(503, {"error": str(error)})

    return Handler


def existing_panel(port, *, stopping=False):
    """Recognize an already running panel without opening any device."""
    client = HTTPConnection("127.0.0.1", port, timeout=1.5)
    try:
        client.request("GET", "/api/state")
        with client.getresponse() as response:
            if response.status != 200 or response.headers.get_content_type() != "application/json":
                return None
            state = json.loads(response.read(16384))
    except ConnectionRefusedError:
        if stopping:
            raise
        return None
    except (OSError, HTTPException, ValueError, RecursionError):
        return None
    finally:
        client.close()
    if (isinstance(state, dict) and state.get("mode") in ("tsf", "mujoco")
            and state.get("connection") in ("starting", "ready", "closed")
            and type(state.get("demo")) is bool and type(state.get("uno_generation")) is int
            and type(state.get("following")) is bool and "contact_pulses" in state):
        return state
    return None


def stop_panel(port):
    """Use the panel's Stop Control and Exit paths, including Uno restoration."""
    try:
        state = existing_panel(port, stopping=True)
    except ConnectionRefusedError:
        print(f"No panel is running on port {port}.")
        return 0
    if state is None:
        print(f"Could not identify a TWIFT panel on port {port}. No shutdown request was sent.", file=sys.stderr)
        return 1
    if state.get("resetting") or state.get("calibrating_contact") or state.get("releasing"):
        print("Wait for reconnection, calibration, or motor release to finish, then try again.", file=sys.stderr)
        return 1

    def request(path, session_header=None):
        client = HTTPConnection("127.0.0.1", port, timeout=75 if session_header else 3)
        try:
            if session_header is None:
                client.request("GET", path)
            else:
                client.request("POST", path, body=b"", headers={
                    "Origin": f"http://127.0.0.1:{port}", **session_header,
                })
            with client.getresponse() as response:
                body = response.read(65536)
                if response.status != 200:
                    raise RuntimeError(f"HTTP {response.status}. Check the panel terminal for device and firmware recovery errors.")
                if session_header is None:
                    # A panel started before an upgrade still expects its original header.
                    match = re.search(rb'<meta name="([a-z]{1,24})-control" content="([\w-]+)"', body)
                    if not match:
                        raise RuntimeError("Could not verify the control panel session.")
                    return {f"X-{match[1].decode('ascii').upper()}-Control": match[2].decode("ascii")}
                data = json.loads(body)
                if not isinstance(data, dict):
                    raise RuntimeError("Invalid response from the control panel.")
                return data
        finally:
            client.close()

    try:
        session_header = request("/")
        if state["following"]:
            result = request("/api/tsf/stop", session_header)
            if result.get("active") is not False or result.get("last") != [205, 205]:
                raise RuntimeError("Could not confirm that both motors returned to PWM 205.")
        print("Waiting for the panel to shut down and release the devices…", flush=True)
        if request("/api/stop", session_header).get("connection") != "closed":
            raise RuntimeError("The panel did not confirm shutdown.")
        # The HTTP response precedes server.shutdown(). Wait before a shell restart.
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            try:
                with socket.create_connection(("127.0.0.1", port), timeout=0.5):
                    pass
            except ConnectionRefusedError:
                print(f"TWIFT panel closed. Port {port} is free.")
                return 0
            time.sleep(0.1)
        raise RuntimeError(f"Could not confirm that port {port} is free.")
    except (OSError, HTTPException, ValueError, RuntimeError, RecursionError) as error:
        print(f"Could not verify a clean shutdown. {error}", file=sys.stderr)
        return 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--demo", action="store_true")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--stop", action="store_true", help="Stop Control, exit the running panel and wait for port release")
    parser.add_argument("--tsf-port", type=Path, default=TSF_LINK)
    parser.add_argument("--mode", choices=("tsf", "mujoco"), default="tsf", help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.stop:
        return stop_panel(args.port)
    try:
        server = ThreadingHTTPServer(("127.0.0.1", args.port), BaseHTTPRequestHandler)
    except OSError as error:
        if error.errno != errno.EADDRINUSE:
            raise
        state = existing_panel(args.port)
        if state is None:
            print(f"Port {args.port} is in use by an unidentified service. "
                  f"Try again later or check the port with ss -lntp 'sport = :{args.port}'.", file=sys.stderr)
            return 1
        mode = "MuJoCo" if state["mode"] == "mujoco" else "TSF-85"
        kind = "demo" if state["demo"] else "hardware"
        print(f"The TWIFT {kind} panel is already running ({mode}).")
        print(f"http://127.0.0.1:{args.port}/")
        if state["demo"] != args.demo:
            print("Select Exit in the existing panel, then run the command again to switch modes.", file=sys.stderr)
            return 1
        if state["connection"] == "closed" or state.get("source_error"):
            print("Check the USB connections and select Reconnect in the existing panel.")
        elif state["connection"] == "starting":
            print("Connecting to the wearable…")
        return 0
    with server:
        session = ServoSession(args.demo, args.tsf_port, args.mode)
        server.RequestHandlerClass = make_handler(session, secrets.token_urlsafe(24), server.server_port)

        def stop(*_):
            Thread(target=server.shutdown, daemon=True).start()

        signal.signal(signal.SIGTERM, stop)
        signal.signal(signal.SIGINT, stop)
        print(f"TWIFT: http://127.0.0.1:{server.server_port}/", flush=True)
        try:
            session.connect_mujoco()
            if session.mode == "tsf" and not session.demo:
                session.connect_tsf(session.tsf_link)
            server.serve_forever()
        finally:
            exit_code = session.close()
        return exit_code or 0


if __name__ == "__main__":
    raise SystemExit(main())
