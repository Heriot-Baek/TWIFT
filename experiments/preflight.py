"""Read a panel window without changing source, calibration or motor commands."""

import csv
from datetime import datetime
import json
from pathlib import Path
from statistics import median
from urllib.request import urlopen

HERE = Path(__file__).resolve().parent


def read(path):
    with urlopen(f"http://127.0.0.1:8765/api/{path}", timeout=3) as response:
        return json.load(response)


def capture():
    state = read("state")
    if (state["demo"] or state["connection"] != "ready" or state["following"]
            or state["releasing"] or state["calibrating_contact"] or state["resetting"]):
        raise RuntimeError("Wait for an idle, connected wearable.")
    data = read("pressure")
    channels = zip(("uno_idle", "thumb", "forefinger"), (data["samples"], *data["source_forces"]))
    mode = state["mode"]
    if data["mode"] != mode or data["source_generation"] != state["source_generation"]:
        raise RuntimeError("The source changed during capture. Retry after 12 seconds.")
    stamp = datetime.now().astimezone()
    rows, summary = [], []
    for name, points in channels:
        ages = [row[0] for row in points]
        if len(ages) < 2 or ages[-1] > 450 or ages[0] - ages[-1] < 11000:
            raise RuntimeError(f"Wait for a complete 12 s window of {name} readings.")
        gaps = [a - b for a, b in zip(ages, ages[1:])]
        duration = sum(gaps)
        rate = 1000 * len(gaps) / duration
        summary.append([stamp.isoformat(), mode, name, len(ages), duration, round(rate, 2), median(gaps), max(gaps)])
        if name == "uno_idle":
            rows.extend([name, *point, None] for point in points)
        else:
            rows.extend([name, age, None, None, round(value, 6)] for age, value in points)
    folder = HERE / "benchmarks" / f"check_{stamp:%Y%m%d_%H%M%S_%f}_{mode}"
    folder.mkdir(parents=True)
    with (folder / "trace.csv").open("x", newline="") as f:
        out = csv.writer(f, lineterminator="\n")
        out.writerow(["stream", "age_ms", "a0_inverted_adc", "a1_inverted_adc", "input_preview_n"])
        out.writerows(rows)
    with (folder / "summary.csv").open("x", newline="") as f:
        out = csv.writer(f, lineterminator="\n")
        out.writerow(["captured_at", "mode", "stream", "samples", "duration_ms",
                      "received_hz", "median_dt_ms", "max_dt_ms"])
        out.writerows(summary)
    print(folder)
    print((folder / "summary.csv").read_text(), end="")


if __name__ == "__main__":
    capture()
