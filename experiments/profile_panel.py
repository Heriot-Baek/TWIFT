"""Offline comparison of full chart and 75 ms incremental JSON responses."""

import csv
import json
from pathlib import Path
from statistics import median
import sys
import time
from unittest.mock import patch

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from firmware.servo_panel import ServoSession


def run():
    session = ServoSession(demo=True)
    now = 120.0
    for frames in session.tsf_history:
        frames.extend((now - (700-i)/60, 150+i%12) for i in range(700))
    session.pressure.extend((now-(590-i)/50, 100, 125) for i in range(590))
    path = HERE / 'benchmarks/panel_cost.csv'
    path.parent.mkdir(exist_ok=True)
    with path.open('w', newline='', encoding='utf-8') as f, patch('firmware.servo_panel.time.monotonic', lambda: now):
        writer = csv.writer(f, lineterminator='\n')
        writer.writerow(['synthetic_window', 'repetitions', 'wearable_points', 'source_points', 'bytes', 'median_json_us'])
        for name, args in [('full', ()), ('delta_75ms', (int((now-.075)*1e6), session.chart_epoch))]:
            timings = []
            for _ in range(200):
                start = time.perf_counter_ns()
                response = session.pressure_state(*args)
                payload = json.dumps(response, ensure_ascii=False).encode()
                timings.append(time.perf_counter_ns() - start)
            writer.writerow([name, len(timings), len(response['samples']),
                             sum(map(len, response['source_forces'])), len(payload), round(median(timings)/1000, 2)])
    print(path.read_text(), end='')


if __name__ == '__main__':
    run()
