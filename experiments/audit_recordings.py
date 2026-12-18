"""Audit the archived recordings without changing the primary inclusion rule.

Use the full attempts.csv produced by analyze.py. The secondary time windows
are descriptive checks and never replace the full-run tracking scores.
"""
import csv
from hashlib import sha256
import json
from pathlib import Path
from statistics import fmean

if __package__:
    from . import analyze as primary
else:
    import analyze as primary

ROOT = Path(__file__).resolve().parent
# Half-open windows in Uno elapsed milliseconds. Ignore samples beyond 17 s.
PHASES = ((0, 2000, "rest"), (2000, 5000, "thumb"), (5000, 7000, "rest"),
          (7000, 10000, "forefinger"), (10000, 12000, "rest"),
          (12000, 15000, "both"), (15000, 17000, "rest"))


def read_csv(path):
    with path.open(encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def phase_rows(trial, samples):
    for start, end, requested in PHASES:
        phase = [r for r in samples if start <= int(r["elapsed_ms"]) < end]
        for finger in primary.FINGERS:
            values = [float(r[f"{finger}_source_n"]) for r in phase if r[f"{finger}_source_n"]]
            active = requested in ("both", finger)
            yield dict(trial_id=trial, start_ms=start, end_exclusive_ms=end, requested=requested,
                       finger=finger, intended_n=3 if active else 0, frames=len(phase),
                       observed=len(values), mean_source_n=fmean(values) if values else None,
                       in_band_pct=(100 * sum(2.7 <= v <= 3.3 for v in values) / len(values)
                                    if values and active else None))


def cup_rows(trial, path, meta, terminal):
    times, signals, _, _ = primary.read_samples(path, meta)
    for name, window in (("full", times >= 0), ("through_30s", times <= 30000),
                         ("before_terminal", times < terminal if terminal is not None else times >= 0)):
        for finger, values in signals.items():
            selected = {k: v[window] for k, v in values.items()}
            scores = primary.score(times[window], selected, meta["adc_n_per_count"])
            yield dict(trial_id=trial, window=name, finger=finger, frames=int(window.sum()),
                       active_samples=scores["active_samples"], tracking_exclusion=scores["tracking_exclusion"],
                       mae_n=scores.get("mae_n"), rmse_n=scores.get("rmse_n"))


def audit(root=ROOT):
    results = root / "results"
    attempts = read_csv(results / "attempts.csv")
    if [r["trial_id"] for r in attempts] != [p.name for p in primary.trial_directories(root, None, None)]:
        raise ValueError("Rebuild attempts.csv for the full archive before running this audit.")
    ledger, cups, phases = [], [], []
    for attempt in attempts:
        trial = attempt["trial_id"]
        folder = root / "raw" / trial
        path = folder / "samples.csv"
        meta = json.loads((folder / "metadata.json").read_text(encoding="utf-8"))
        rows = read_csv(path)
        if (not rows or meta["trial_id"] != trial or len(rows) != meta["rows"]
                or meta["status"] != "completed" or meta["task"] not in ("cups", "pads")):
            raise ValueError(f"Expected a complete cup or pad recording in {trial}")
        elapsed = int(rows[-1]["elapsed_ms"])
        cup = meta["task"] == "cups"
        terminal = next((r for r in rows if r["outcome"] not in ("", "running")), None)
        first = int(terminal["elapsed_ms"]) if terminal else None
        accepted = not attempt["exclusion"]
        result = dict(trial_id=trial, started_at=meta["started_at"], mode=meta["mode"],
                      technical_pass=int(accepted), first_exclusion=attempt["exclusion"],
                      frames=len(rows), duration_ms=elapsed,
                      tsf_delta_from_17s_ms=None if cup else elapsed - 17000,
                      cup_end_by_30s=int(elapsed <= 30000) if cup else None,
                      first_sim_time_s=rows[0]["sim_time_s"],
                      raw_last_status=rows[-1]["outcome"], first_terminal_ms=first,
                      lifted_by_30s=int(first is not None and first <= 30000 and
                                        terminal["outcome"] == "lifted") if cup else None)
        bad_frames = set()
        for finger in primary.FINGERS:
            adc = [int(r[f"{finger}_adc"]) for r in rows]
            bad = [i for i, v in enumerate(adc) if not 3 <= v <= 1023]
            bad_frames.update(bad)
            result[f"{finger}_bad_adc"] = len(bad)
            result[f"{finger}_min_adc"] = min(adc)
            result[f"{finger}_peak_source_n"] = max((float(r[f"{finger}_source_n"]) for r in rows
                                                      if r[f"{finger}_source_n"]), default=None)
            result[f"{finger}_peak_measured_n"] = max(float(r[f"{finger}_measured_n"]) for r in rows)
        result["bad_frames"] = len(bad_frames)
        for filename in ("samples.csv", "metadata.json"):
            result[filename.split(".")[0] + "_sha256"] = sha256((folder / filename).read_bytes()).hexdigest()
        ledger.append(result)
        if accepted and cup:
            cups.extend(cup_rows(trial, path, meta, first))
        if accepted and not cup:
            phases.extend(phase_rows(trial, rows))
    for name, records in (("recording_audit", ledger), ("cup_windows", cups), ("tsf_phases", phases)):
        if not records:
            raise ValueError(f"No rows for {name}. Use the complete two-mode archive.")
        primary.write_table(results / f"{name}.csv", list(records[0]), records)
        print(f"{name}.csv  {len(records)} rows")


if __name__ == "__main__":
    audit()
