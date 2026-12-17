"""Record one control run without doing file I/O on the serial reader."""

import csv
from datetime import datetime
from hashlib import sha256
import json
from pathlib import Path
from queue import Empty, Full, Queue
from threading import Event, Thread
import time

PROJECT = Path(__file__).resolve().parents[1]
RAW = PROJECT / "experiments" / "raw"
FINGERS = ("thumb", "forefinger")
COLUMNS = [
    "elapsed_ms", "uno_ms", "host_ms",
    *(f"{finger}_{field}" for finger in FINGERS for field in (
        "source_n", "target_n", "measured_n", "pwm", "adc", "saturated",
        "target_adc", "source_age_ms", "contact_pwm",
    )),
    "sim_time_s", "cup_height_m", "outcome",
]


def controller_hash():
    sketch = PROJECT / "firmware" / "uno_servo_check"
    source = sha256()
    for filename in ("force_follow.h", "uno_servo_check.ino"):
        source.update((sketch / filename).read_bytes())
    return source.hexdigest()


class TrialLog:
    def __init__(self, *, mode, task, divisor, baselines, contacts, channels, adc_scale,
                 calibrated, tsf_zero, tsf_noise, root=RAW):
        now = datetime.now().astimezone()
        self.name = f"{now:%Y%m%d_%H%M%S_%f}_{mode}"
        self.directory = root / self.name
        self.directory.mkdir(parents=True, exist_ok=False)
        self.start = time.monotonic()
        self.meta = dict(
            schema=1, trial_id=self.name, started_at=now.isoformat(), demo=False, mode=mode,
            task=task, divisor=divisor, status="recording", dropped_rows=0, rows=0,
            controller_sha256=controller_hash(), adc_n_per_count=adc_scale,
            contact_calibrated=calibrated, baseline_adc=list(baselines), channels=channels,
            contact_pwm=list(contacts), tsf_zero=tsf_zero, tsf_noise=tsf_noise,
        )
        self.write_meta()
        self.stream = (self.directory / "samples.csv").open("x", encoding="utf-8", newline="")
        self.rows = Queue(maxsize=2048)
        self.done = Event()
        self.dropped = 0
        self.error = ""
        self.reason = ""
        self.thread = Thread(target=self.write, name="trial-writer", daemon=False)
        self.thread.start()

    @property
    def problem(self):
        return self.error or ("Recording queue overflow" if self.dropped else "") or self.reason

    def write_meta(self):
        tmp = self.directory / "metadata.tmp"
        tmp.write_text(json.dumps(self.meta, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
                       encoding="utf-8")
        tmp.replace(self.directory / "metadata.json")

    def submit(self, timestamp, tick, raw, targets, pulses, sources, contacts, scene):
        # All arguments are immutable snapshots of one Uno frame and the latest
        # source state at receipt. Target ADC is the value echoed by the Uno.
        try:
            self.rows.put_nowait((timestamp, tick, raw, targets, pulses, sources, contacts, scene))
        except Full:
            self.dropped += 1

    def finish(self, reason=""):
        self.reason = reason
        self.done.set()

    def write(self):
        count = 0
        first_tick = None
        meta = self.meta
        channels = meta["channels"]
        unit = meta["adc_n_per_count"]
        try:
            with self.stream as stream:
                writer = csv.writer(stream, lineterminator="\n")
                writer.writerow(COLUMNS)
                stream.flush()
                while not self.done.is_set() or not self.rows.empty():
                    try:
                        stamp, tick, raw, targets, pwm, sources, contacts, scene = self.rows.get(timeout=0.05)
                    except Empty:
                        continue
                    if first_tick is None:
                        first_tick = tick
                    row = [(tick - first_tick) & 0xFFFFFFFF, tick, round((stamp - self.start) * 1000, 3)]
                    for i, finger in enumerate(FINGERS):
                        cfg = channels[finger]
                        pin = cfg["pin"]
                        base = meta["baseline_adc"][pin]
                        ref = targets[pin]
                        target = ref - base if ref != 1024 and ref > base + 3 else 0
                        source = sources[i]
                        value, age, clipped = None, None, 0
                        if source is not None:
                            value = source[1] / cfg["units_per_newton"]
                            age = round(1000 * (stamp - source[0]), 3)
                            clipped = int(cfg["enabled"] and value / meta["divisor"] > unit * cfg["limit_adc"])
                        row.extend((value, round(target * unit, 8), round((raw[pin] - base) * unit, 8),
                                    pwm[pin], raw[pin], clipped, ref, age, contacts[i]))
                    row.extend(scene)
                    writer.writerow(row)
                    count += 1
                    if count % 50 == 0:
                        stream.flush()
        except (OSError, ValueError, ArithmeticError) as error:
            self.error = str(error)
        meta.update(rows=count, dropped_rows=self.dropped, ended_at=datetime.now().astimezone().isoformat(),
                    reason=self.error or self.reason,
                    status="interrupted" if self.error or self.reason or self.dropped or not count else "completed")
        try:
            self.write_meta()
        except OSError as error:
            self.error = str(error)
        if self.error:
            print(f"Could not save trial {self.name}: {self.error}", flush=True)
