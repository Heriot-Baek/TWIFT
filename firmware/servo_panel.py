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
FOLLOW_ERRORS = {
    "RESULT FOLLOW_SENSOR_LOST": "웨어러블 압력센서 신호가 끊겨 제어를 정지했습니다.",
    "RESULT FOLLOW_SENSOR_LOST A0": "검지 압력센서(A0) 신호가 끊겨 제어를 정지했습니다.",
    "RESULT FOLLOW_SENSOR_LOST A1": "엄지 압력센서(A1) 신호가 끊겨 제어를 정지했습니다.",
    "RESULT FOLLOW_LINK_LOST": "Uno에 목표값이 전달되지 않아 제어를 정지했습니다.",
    "ERR PWM_WRITE": "Uno가 서보 드라이버에 PWM 값을 쓰지 못했습니다.",
}
GELLO_LINK = Path("/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_D5C0B6CC50304A46462E3120FF0D1335-if00")
UNO_LINK = Path("/dev/serial/by-id/usb-Arduino__www.arduino.cc__0043_75834353430351409111-if00")
TSF_LINK = Path("/dev/serial/by-id/usb-Robotiq_Robotiq_Tactile_Sensor_040102101D050474-if00")
SAMPLE_STALE = 0.45
MUJOCO_RESET_TIMEOUT = 2.0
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
        self.tsf_container = f"keystone-tsf-{os.getpid()}"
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
            self.tsf_message = "TSF-85 연결 중"
        try:
            toolchain = PROJECT / ".toolchain"
            sdk = toolchain / "robotiq-sdk/tsf/sensor_quickstart"
            deps = toolchain / "tsf-python"
            if not (sdk / "protocol.py").is_file() or not (deps / "serial").is_dir():
                raise RuntimeError("Keystone의 Robotiq SDK 또는 pyserial이 없습니다.")
            device = link.resolve(strict=True)
            self.tsf_process = subprocess.Popen([
                "docker", "run", "--rm", "--name", self.tsf_container,
                "--pull=never", "--network", "none", "--read-only",
                "--cap-drop", "ALL", "--security-opt", "no-new-privileges",
                "--user", f"{os.getuid()}:{os.getgid()}", "--group-add", str(device.stat().st_gid),
                "--device", f"{device}:/dev/keystone-tsf", "-e", "PYTHONPATH=/deps:/sdk",
                "-e", "PYTHONDONTWRITEBYTECODE=1",
                "--mount", f"type=bind,src={sdk},dst=/sdk,readonly",
                "--mount", f"type=bind,src={deps},dst=/deps,readonly",
                "--mount", f"type=bind,src={FIRMWARE / 'tsf_stream.py'},dst=/stream.py,readonly",
                "--entrypoint", "/usr/local/bin/python3", "baewooyeol/gello:latest", "-u", "/stream.py", "/dev/keystone-tsf",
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
                self.tsf_message = "TSF-85 스트림이 종료됐습니다. USB 연결 후 전체 초기화를 누르세요."
            self.changed.notify_all()

    def connect_mujoco(self):
        with self.changed:
            self.mujoco_message = "Starting MuJoCo…"
            self.mujoco_active = None
        try:
            if self.mujoco_control is None:
                self.mujoco_control = TemporaryDirectory(prefix="keystone-mujoco-")
            self.request_mujoco(self.mode == "mujoco")
            command = [str(PROJECT / "run.sh"), "--force-stream"]
            if self.demo:
                command.append("--demo")
            process = subprocess.Popen(
                command, cwd=PROJECT,
                env={**os.environ, "KEYSTONE_MUJOCO_CONTROL_DIR": self.mujoco_control.name},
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
        token = secrets.token_hex(8)
        self.mujoco_reset_ack = None
        self.request_mujoco(True, token)
        self.changed.wait_for(
            lambda: (self.mujoco_reset_ack == token and self.scene[0] is not None)
            or self.mujoco_process is not process or process.poll() is not None
            or not self.ready or self.closed,
            timeout=MUJOCO_RESET_TIMEOUT,
        )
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
                            self.mujoco_message = ""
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
                    scene = (None, None, "")
                    if len(fields) == 6:
                        sim_time = float(fields[3])
                        height = float(fields[4]) if fields[4] else None
                        if not math.isfinite(sim_time) or (height is not None and not math.isfinite(height)):
                            continue
                        if fields[5] not in ("running", "lifted", "crushed", "dropped", "extracted"):
                            continue
                        scene = (sim_time, height, fields[5])
                    elif len(fields) != 3:
                        continue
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
            raise RuntimeError("웨어러블 USB 포트를 찾을 수 없습니다.")
        if process is not None and process.poll() is None:
            with self.changed:
                if not self.changed.wait_for(lambda: self.ready or process.poll() is not None, timeout=3):
                    raise RuntimeError("웨어러블 연결 준비 중입니다. 잠시 후 다시 확인해 주세요.")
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
                        raise RuntimeError("웨어러블 PWM 해제 또는 새 압력 데이터 응답이 없습니다.")
            process.wait(timeout=6)
        if process is not None and process.returncode and not self.uno_restored:
            if process.returncode == 3 and self.uno_backup is None:
                raise RuntimeError("Uno 원본 펌웨어 백업 경로를 찾을 수 없습니다.")
            if self.uno_backup is not None and (self.uno_backup / "flash-before.bin").is_file():
                recovery = subprocess.run(
                    [str(FIRMWARE / "servo_check.sh"), "--restore-panel", str(self.uno_backup)], timeout=30,
                )
                if recovery.returncode:
                    raise RuntimeError("Uno의 원본 펌웨어 복원에 실패했습니다. 백업을 보존했습니다.")
            elif process.returncode == 3:
                raise RuntimeError("Uno 원본 펌웨어 백업이 완전하지 않습니다.")
        self.connect_uno()

    def reset_connections(self):
        with self.command_lock:
            if self.closed:
                raise RuntimeError("패널 세션이 종료됐습니다.")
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
                        self.changed.wait_for(lambda: self.mujoco_message != "Starting MuJoCo…", timeout=3)
                    elif not self.demo:
                        self.changed.wait_for(
                            lambda: self.tsf_message != "TSF-85 연결 중"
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
                raise RuntimeError("추종을 정지한 다음 TSF 영점을 잡아 주세요.")
            start = time.monotonic()
            if not any(finger["connected"] for finger in self.tsf_loads(start)):
                raise RuntimeError("TSF 핑거 데이터가 들어올 때 영점을 잡아 주세요.")
            self.changed.wait_for(lambda: self.closed, timeout=TSF_ZERO_SECONDS)
            if self.closed:
                raise RuntimeError("패널이 종료됐습니다.")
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
                raise RuntimeError("TSF 영점 보정 중 센서 수신이 끊겼습니다.")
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
                raise RuntimeError("제어를 정지하고 웨어러블을 연결한 뒤 접촉 위치를 보정해 주세요.")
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
                    raise RuntimeError("Uno에서 보정 종료와 PWM 해제를 확인하지 못했습니다.")
                if error:
                    raise RuntimeError({
                        "ERR CONTACT_BASELINE": "풀림 위치에서 웨어러블 압력 신호를 읽지 못했습니다.",
                        "ERR CONTACT_SENSOR_LOST": "접촉 검사 중 웨어러블 압력 신호가 끊겼습니다.",
                        "ERR CONTACT_LINK_LOST": "접촉 검사 중 Uno 통신이 끊겼습니다.",
                        "ERR CONTACT_TIMEOUT": "접촉 위치를 찾는 시간이 초과됐습니다.",
                    }.get(error, error))
                self.last = [205, 205]
                return {"contact_pulses": self.contact_pulses.copy(), "baselines": self.contact_baselines.copy()}
            finally:
                self.calibrating_contact = False

    def start_follow(self, settings, wearable_scale=1.0):
        with self.command_lock, self.changed:
            if not self.ready or self.closed or self.follow_stop is not None or self.follow_fault:
                raise RuntimeError("Uno 상태를 확인하고 추종을 다시 시작해 주세요.")
            now = time.monotonic()
            if not self.demo and (self.process.poll() is not None or not self.pressure or now - self.pressure[-1][0] >= SAMPLE_STALE):
                raise RuntimeError("웨어러블 압력 데이터가 들어올 때 시작해 주세요.")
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
                    raise RuntimeError("선택한 TSF 핑거의 연결과 영점을 확인해 주세요.")
            samples = [sample[1:] for sample in self.pressure if now - sample[0] < 0.4]
            if len(samples) < 3:
                raise RuntimeError("웨어러블 센서의 무부하 값을 읽으려면 잠시 기다려 주세요.")
            zeros = self.contact_baselines or [round(sum(channel) / len(samples)) for channel in zip(*samples)]
            if any(zeros[PWM_CHANNELS[channel]] < 3 or zeros[PWM_CHANNELS[channel]] + MOUNTED_PEAKS[channel] > 1023 for channel in settings):
                raise RuntimeError("웨어러블 센서를 풀림 위치에 두고 연결을 확인해 주세요.")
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
                    mode=self.mode, task=os.environ.get("KEYSTONE_MUJOCO_TASK", "cups") if simulated else "pads",
                    divisor=wearable_scale, baselines=zeros, contacts=self.contact_pulses, channels=routes,
                    adc_scale=WEARABLE_FORCE_PER_COUNT, calibrated=bool(self.contact_baselines and all(self.contact_pulses)),
                    tsf_zero=None if simulated else self.tsf_zero, tsf_noise=None if simulated else self.tsf_noise,
                )
                self.trial_sources = [history[route["source"]] for route in routes.values()]
            self.follow_stop = Event()
            self.follow_trace.clear()
            self.follow_scale = wearable_scale
            self.follow_message = "Tracking MuJoCo force." if self.mode == "mujoco" else "TSF 힘 추종 중"
            self.follow_targets = [None, None]
            self.follow_inputs = [None, None]
            self.follow_pulses = [None, None]
            self.follow_ack = False
            self.follow_error = None
            self.events.clear()
            Thread(target=self.follow, args=(routes, zeros, self.follow_stop), daemon=True).start()

    def follow(self, routes, zeros, stop):
        status = "추종 정지"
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
                        raise RuntimeError("웨어러블 압력 통신이 끊겼습니다.")
                    if self.follow_error or (not self.demo and now - began >= 0.55 and not self.follow_ack):
                        raise RuntimeError(FOLLOW_ERRORS.get(self.follow_error, self.follow_error)
                                           or "Uno가 힘 추종 명령의 수신을 확인하지 못했습니다.")
                    for channel, pin, samples, units, raw_limit, ceiling in channels:
                        if not samples or now - samples[-1][0] >= SAMPLE_STALE:
                            raise RuntimeError("The MuJoCo force stream was lost." if simulated else "TSF 핑거 수신이 끊겼습니다.")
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
                            raise RuntimeError("Uno의 PWM 해제 응답이 없습니다.")
                    except (OSError, RuntimeError) as error:
                        self.follow_fault = True
                        status += f" · {error}"
                if self.trial and (not self.releasing or status != "추종 정지"):
                    self.trial.finish(status if status != "추종 정지" else "session_ended_without_release")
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
                    raise RuntimeError("Uno의 추종 정지 응답을 기다리는 중입니다.")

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
                    elif line == "Uno의 기존 프로그램을 복원하고 검증했습니다.":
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
                    raise RuntimeError("Uno가 연결될 때까지 기다려 주세요.")
                if self.follow_stop is not None or self.follow_fault:
                    raise RuntimeError("TSF 추종을 정지하고 Uno 상태를 확인해 주세요.")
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
                        raise RuntimeError("Uno가 위치 명령의 완료를 확인하지 못했습니다.")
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
    page_path = FIRMWARE / "servo_panel.html"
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
                self.json(403, {"error": "로컬 주소로 열어 주세요."})
            elif self.path == "/":
                page = (
                    page_path.read_text(encoding="utf-8").replace("__KEYSTONE_TOKEN__", token)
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
                self.json(404, {"error": "페이지를 찾을 수 없습니다."})

        def do_POST(self):
            if (
                self.headers.get("Host") != local
                or self.headers.get("Origin") != f"http://{local}"
                or self.headers.get("X-Keystone-Control") != token
            ):
                self.json(403, {"error": "제어 패널을 새로고침해 주세요."})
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
                            raise ValueError("추종 설정을 확인해 주세요.")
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
                            raise ValueError("추종할 모터를 선택해 주세요.")
                        channels = {}
                        for key, values in settings.items():
                            channel = int(key)
                            if not isinstance(values, list) or len(values) != 3:
                                raise ValueError("TSF 핑거, counts/N, 웨어러블 출력 한계를 입력해 주세요.")
                            finger, counts, wearable_limit = values
                            if counts is None:
                                counts = 1 / TSF_FORCE_PER_COUNT
                            if (
                                type(finger) is not int or finger not in (0, 1)
                                or type(counts) not in (int, float) or not 0.01 <= counts <= 2000000
                                or type(wearable_limit) not in (int, float)
                                or not 0.01 <= wearable_limit <= round(MOUNTED_PEAKS[channel] * WEARABLE_FORCE_PER_COUNT, 2)
                            ):
                                raise ValueError("TSF 보정값과 웨어러블의 채널별 출력 한계를 확인해 주세요.")
                            channels[channel] = (finger, counts, wearable_limit)
                        if len({values[0] for values in channels.values()}) != len(channels):
                            raise ValueError("두 모터에는 서로 다른 TSF 핑거를 선택해 주세요.")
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
                    self.json(500, {"error": "세션을 종료했습니다. 터미널의 펌웨어 복원 로그를 확인해 주세요."})
                else:
                    self.json(200, session.state())
                Thread(target=self.server.shutdown, daemon=True).start()
                return
            match = re.fullmatch(r"/api/position/([01])/(205|410)", self.path)
            if not match:
                self.json(404, {"error": "지원하지 않는 위치 명령입니다."})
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
        print(f"포트 {port}에 실행 중인 패널이 없습니다.")
        return 0
    if state is None:
        print(f"포트 {port}에서 Keystone 패널을 확인할 수 없어 종료 요청을 보내지 않았습니다.", file=sys.stderr)
        return 1
    if state.get("resetting") or state.get("calibrating_contact") or state.get("releasing"):
        print("재연결, 보정 또는 모터 해제가 끝나면 다시 실행하세요.", file=sys.stderr)
        return 1

    def request(path, token=None):
        client = HTTPConnection("127.0.0.1", port, timeout=75 if token else 3)
        try:
            if token is None:
                client.request("GET", path)
            else:
                client.request("POST", path, body=b"", headers={
                    "Origin": f"http://127.0.0.1:{port}", "X-Keystone-Control": token,
                })
            with client.getresponse() as response:
                body = response.read(65536)
                if response.status != 200:
                    raise RuntimeError(f"HTTP {response.status} · 실행 터미널의 장치 및 펌웨어 복원 로그를 확인하세요.")
                if token is None:
                    match = re.search(rb'<meta name="keystone-control" content="([\w-]+)"', body)
                    if not match:
                        raise RuntimeError("제어 패널의 세션 정보를 확인할 수 없습니다.")
                    return match[1].decode("ascii")
                data = json.loads(body)
                if not isinstance(data, dict):
                    raise RuntimeError("제어 패널 응답을 확인할 수 없습니다.")
                return data
        finally:
            client.close()

    try:
        token = request("/")
        if state["following"]:
            result = request("/api/tsf/stop", token)
            if result.get("active") is not False or result.get("last") != [205, 205]:
                raise RuntimeError("두 모터의 PWM 205 해제 응답을 확인할 수 없습니다.")
        print("패널 종료 및 장치 정리가 끝날 때까지 기다립니다.", flush=True)
        if request("/api/stop", token).get("connection") != "closed":
            raise RuntimeError("종료 응답을 확인할 수 없습니다.")
        # The HTTP response precedes server.shutdown(). Wait before a shell restart.
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            try:
                with socket.create_connection(("127.0.0.1", port), timeout=0.5):
                    pass
            except ConnectionRefusedError:
                print(f"Keystone 패널이 종료됐습니다. 포트 {port} 해제를 확인했습니다.")
                return 0
            time.sleep(0.1)
        raise RuntimeError(f"포트 {port} 해제를 확인할 수 없습니다.")
    except (OSError, HTTPException, ValueError, RuntimeError, RecursionError) as error:
        print(f"정상 종료를 확인하지 못했습니다. {error}", file=sys.stderr)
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
            print(f"포트 {args.port}이 사용 중이며 Keystone 패널을 확인할 수 없습니다. "
                  f"잠시 후 다시 실행하거나 ss -lntp 'sport = :{args.port}'로 확인하세요.", file=sys.stderr)
            return 1
        mode = "MuJoCo" if state["mode"] == "mujoco" else "TSF-85"
        kind = "데모" if state["demo"] else "실험"
        print(f"Keystone {kind} 패널이 이미 실행 중입니다 ({mode}).")
        print(f"http://127.0.0.1:{args.port}/")
        if state["demo"] != args.demo:
            print("요청한 실행 방식으로 전환하려면 기존 패널을 Exit로 종료한 뒤 다시 실행하세요.", file=sys.stderr)
            return 1
        if state["connection"] == "closed" or state.get("source_error"):
            print("USB 연결을 확인하고 기존 패널에서 Reconnect를 누르세요.")
        elif state["connection"] == "starting":
            print("웨어러블 연결을 준비 중입니다.")
        return 0
    with server:
        session = ServoSession(args.demo, args.tsf_port, args.mode)
        server.RequestHandlerClass = make_handler(session, secrets.token_urlsafe(24), server.server_port)

        def stop(*_):
            Thread(target=server.shutdown, daemon=True).start()

        signal.signal(signal.SIGTERM, stop)
        signal.signal(signal.SIGINT, stop)
        print(f"Keystone: http://127.0.0.1:{server.server_port}/", flush=True)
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
