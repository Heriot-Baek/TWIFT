"""Summarize completed wearable recordings under experiments/raw, without hardware.

Each run is one task attempt. Force metrics use the echoed effective target and
the signed, zeroed wearable measurement on the same Uno tick. Neither series
uses the display multiplier. Latencies compare sustained crossings of the
four-count threshold and exclude USB delays before the target reaches the Uno.
For TSF pads the inactive estimate uses the other finger's active phases,
discarding each phase's first 300 ms to reduce release transients.
"""

import argparse
import csv
import json
import math
import os
from pathlib import Path
import re
from statistics import fmean, stdev

import numpy as np


HERE = Path(__file__).resolve().parent
FINGERS = ("thumb", "forefinger")
GROUP = ("mode", "task", "divisor", "adc_n_per_count", "controller_sha256")
SIGNALS = ("source_n", "target_n", "measured_n", "pwm", "adc", "saturated")
COLUMNS = {"elapsed_ms", "uno_ms", "outcome", "sim_time_s", "cup_height_m"} | {
    f"{finger}_{field}" for finger in FINGERS for field in SIGNALS
}
TERMINAL = {"cups": {"lifted", "dropped", "crushed"}, "jenga": {"extracted"}, "pads": set()}
METRICS = ("mae_n", "rmse_n", "peak_tracking_excess_n", "saturation_pct",
           "onset_delay_ms", "release_delay_ms", "inactive_abs_n")
COUNTS = ("onset_eligible", "onset_detected", "release_eligible", "release_detected")
MIN_SAMPLES = 5
RELEASE_GUARD_MS = 300


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def validate_metadata(meta, name):
    require(isinstance(meta, dict), "invalid_metadata")
    require(meta.get("demo", False) is False, "demo")
    require(meta.get("status") == "completed", f"status_{meta.get('status', 'unknown')}")
    require(meta.get("contact_calibrated") is True, "not_calibrated")
    require(meta.get("dropped_rows") == 0, "dropped_rows")
    require(meta.get("trial_id") == name and re.fullmatch(r"[A-Za-z0-9_-]+", name), "invalid_trial_id")
    require(meta.get("mode") in ("tsf", "mujoco") and meta.get("task") in TERMINAL, "unknown_task")
    require((meta["mode"] == "tsf") == (meta["task"] == "pads"), "mode_task_mismatch")
    require(re.fullmatch(r"[a-fA-F0-9]{64}", meta.get("controller_sha256", "")), "invalid_controller_hash")
    for key in ("adc_n_per_count", "divisor"):
        value = meta.get(key)
        require(type(value) in (int, float) and math.isfinite(value) and value > 0, f"invalid_{key}")


def read_samples(path, meta):
    with path.open(encoding="utf-8", newline="") as stream:
        reader = csv.DictReader(stream, strict=True)
        require(COLUMNS <= set(reader.fieldnames or ()), "missing_columns")
        require(len(reader.fieldnames) == len(set(reader.fieldnames)), "duplicate_columns")
        rows = list(reader)
    require(len(rows) >= MIN_SAMPLES, "too_short")
    require(meta.get("rows", len(rows)) == len(rows), "row_count_mismatch")
    require(all(None not in row and None not in row.values() for row in rows), "malformed_row")

    def numbers(key, optional=False):
        try:
            values = np.array([float(row[key]) if row[key] else np.nan for row in rows])
        except ValueError:
            raise ValueError(f"invalid_{key}") from None
        valid = np.isfinite(values)
        if optional:
            valid |= np.array([not row[key] for row in rows])
        require(valid.all(), f"invalid_{key}")
        return values

    time = numbers("elapsed_ms")
    tick = numbers("uno_ms")
    delta = np.diff(time)
    require(time[0] == 0 and (delta > 0).all(), "invalid_elapsed_ms")
    require(((tick >= 0) & (tick < 2**32) & (tick == np.floor(tick))).all(), "invalid_uno_ms")
    require(np.array_equal(delta, np.diff(tick) % 2**32), "clock_mismatch")
    require((delta <= 35).all(), "uno_gap")
    require((delta >= 15).all(), "unexpected_sample_rate")

    signals = {}
    for finger in FINGERS:
        values = {field: numbers(f"{finger}_{field}", optional=field == "source_n") for field in SIGNALS}
        require(not (values["source_n"] < 0).any(), f"negative_{finger}_source")
        for key, low, high in (("adc", 3, 1023), ("pwm", 205, 410), ("saturated", 0, 1)):
            x = values[key]
            require(((x >= low) & (x <= high) & (x == np.floor(x))).all(), f"invalid_{finger}_{key}")
        unit = meta["adc_n_per_count"]
        require((values["target_n"] >= 0).all() and (values["target_n"] <= 1023 * unit + 1e-8).all(),
                f"invalid_{finger}_target")
        require((np.abs(values["measured_n"]) <= 1023 * unit + 1e-8).all(), f"invalid_{finger}_measurement")
        if f"{finger}_source_age_ms" in rows[0]:
            age = numbers(f"{finger}_source_age_ms", optional=True)
            present = np.isfinite(values["source_n"])
            require(((age[present] >= 0) & (age[present] < 450)).all(), f"stale_{finger}_source")
        # Current firmware also echoes the raw ADC target. Cross-check the
        # original zero, channel routing and deadband before pooling records.
        if f"{finger}_target_adc" in rows[0] and "channels" in meta and "baseline_adc" in meta:
            pin = meta["channels"][finger]["pin"]
            baseline = meta["baseline_adc"][pin]
            reference = numbers(f"{finger}_target_adc")
            require(((reference >= 0) & (reference <= 1024) & (reference == np.floor(reference))).all(),
                    f"invalid_{finger}_reference")
            effective = np.where((reference <= baseline + 3) | (reference == 1024), 0, reference - baseline)
            for field, relative in (("target_n", effective), ("measured_n", values["adc"] - baseline)):
                require(np.allclose(values[field], relative * unit, rtol=0, atol=5.1e-9),
                        f"inconsistent_{finger}_{field}")
        signals[finger] = values

    if meta["mode"] == "tsf":
        return time, signals, "not_applicable", None

    scene_time = numbers("sim_time_s", optional=True)
    scene_time = scene_time[np.isfinite(scene_time)]
    require((np.diff(scene_time) >= 0).all(), "simulation_reset")
    states = [row["outcome"] for row in rows if row["outcome"]]
    require(states and states[0] == "running", "missing_or_preexisting_task")
    terminal = next((s for s in states if s != "running"), None)
    if terminal is not None:
        require(terminal in TERMINAL[meta["task"]], "unexpected_outcome")
        require(all(s == terminal for s in states[states.index(terminal):]), "multiple_attempts")
    height = numbers("cup_height_m", optional=True)
    maximum = float(np.nanmax(height)) if np.isfinite(height).any() else None
    return time, signals, terminal or "incomplete", maximum


def crossings(time, target_on, measured_on, rising):
    """Count eligible transitions and the first confirmed response per phase."""
    eligible = 0
    delays = []
    boundaries = np.flatnonzero(target_on[1:] != target_on[:-1]) + 1
    for start, end in zip(boundaries, [*boundaries[1:], len(time)]):
        if target_on[start] != rising or start < 2 or end - start < 2:
            continue
        if (target_on[start-2:start] == rising).any() or (measured_on[start-2:start] == rising).any():
            continue
        eligible += 1
        match = measured_on[start:end] == rising
        hits = np.flatnonzero(match[:-1] & match[1:])
        if hits.size:
            delays.append(time[start + hits[0]] - time[start])
    return eligible, len(delays), fmean(delays) if delays else None


def inactive_score(time, measured, opposite_only):
    """Score all settled opposite-only samples together within one TSF trial."""
    starts = opposite_only & ~np.r_[False, opposite_only[:-1]]
    last_start = np.maximum.accumulate(np.where(starts, time, 0))
    keep = opposite_only & (time - last_start >= RELEASE_GUARD_MS)
    count = int(keep.sum())
    if count < MIN_SAMPLES:
        reason = "too_few_inactive_samples" if opposite_only.any() else "no_opposite_only_phase"
        return {"inactive_samples": count, "inactive_exclusion": reason}
    return {"inactive_samples": count, "inactive_abs_n": float(np.abs(measured[keep]).mean())}


def score(time, values, unit, other_target=None):
    target, measured = values["target_n"], values["measured_n"]
    # The logger rounds to eight decimals, so allow a half-unit in the last place.
    threshold = 4 * unit - 5.1e-9
    active = target >= threshold
    count = int(active.sum())
    reason = "" if count >= MIN_SAMPLES else ("no_active_target" if not count else "too_few_active_samples")
    result = {"active_samples": count, "tracking_exclusion": reason}
    if other_target is not None:
        result.update(inactive_score(time, measured, ~active & (other_target >= threshold)))
    else:
        result["inactive_exclusion"] = "not_applicable"
    if reason:
        return result
    error = measured[active] - target[active]
    observed = active & np.isfinite(values["source_n"])
    result.update(
        mae_n=float(np.mean(np.abs(error))),
        rmse_n=float(np.sqrt(np.mean(error**2))),
        peak_tracking_excess_n=max(0.0, float(error.max())),
        source_observed_samples=int(observed.sum()),
        saturation_pct=100 * float(values["saturated"][observed].mean()) if observed.any() else None,
    )
    measured_on = measured >= threshold
    for edge in ("onset", "release"):
        eligible, detected, mean = crossings(time, active, measured_on, edge == "onset")
        result.update({f"{edge}_eligible": eligible, f"{edge}_detected": detected, f"{edge}_delay_ms": mean})
    return result


def aggregate(rows):
    # One row per attempt per finger. Weight attempts equally, not by duration.
    groups = {}
    for row in rows:
        key = tuple(row[k] for k in (*GROUP, "finger"))
        groups.setdefault(key, []).append(row)
    for key, group in sorted(groups.items()):
        valid = [row for row in group if not row["tracking_exclusion"]]
        out = dict(zip((*GROUP, "finger"), key))
        out.update(attempts=len(group), tracking_trials=len(valid))
        if out["mode"] == "mujoco":
            for state in ("lifted", "dropped", "crushed", "extracted", "incomplete"):
                out[state] = sum(row["outcome"] == state for row in group)
            out["success_pct"] = 100 * (out["lifted"] + out["extracted"]) / len(group)
        for count in COUNTS:
            out[count] = sum(row[count] for row in valid)
        for metric in METRICS:
            # An inactive finger can have an estimate even without an active target.
            numbers = [r[metric] for r in group if r.get(metric) is not None]
            out[f"n_{metric}"] = len(numbers)
            if numbers:
                out[f"mean_{metric}"] = fmean(numbers)
            if len(numbers) > 1:
                out[f"sd_{metric}"] = stdev(numbers)
        yield out


def write_table(path, columns, rows):
    with path.open("w", encoding="utf-8", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=columns, lineterminator="\n")
        writer.writeheader()
        for row in rows:
            writer.writerow({k: round(v, 7) if isinstance(v, float) and k not in GROUP else v
                             for k, v in row.items()})


def plot(root, record, time, signals):
    os.environ["MPLCONFIGDIR"] = str(HERE.parent / "firmware/build/matplotlib")
    import matplotlib
    matplotlib.use("Agg")
    from matplotlib import pyplot as plt

    figures = root / "figures"
    figures.mkdir(exist_ok=True)
    source = "TSF-85" if record["mode"] == "tsf" else "MuJoCo"
    detail = {"cups": "Paper cup", "jenga": "Jenga", "pads": "Tactile pads"}[record["task"]]
    if record["mode"] == "mujoco":
        detail += f" · {record['outcome'].capitalize()}"
    ink, muted = "#152D3C", "#455E6B"
    with plt.rc_context({"font.size": 9, "text.color": ink, "axes.labelcolor": muted,
                         "xtick.color": muted, "ytick.color": muted, "pdf.fonttype": 42}):
        fig, axes = plt.subplots(2, 1, figsize=(8.9, 5.2), sharex=True, sharey=True)
        fig.subplots_adjust(left=.094, right=.975, bottom=.165, top=.785, hspace=.36)
        fig.text(.025, .936, f"{source} force tracking", fontsize=15, weight="bold")
        fig.text(.025, .884, f"{detail}   ·   Feedback divisor {record['divisor']:g}", color=muted, fontsize=10)
        t = time / 1000
        for ax, finger in zip(axes, FINGERS):
            ax.set_title(finger.capitalize(), loc="left", fontsize=10, weight="bold", color=ink)
            ax.axhline(0, color="#98ADB7", linewidth=.6)
            ax.plot(t, signals[finger]["measured_n"], color="#007F73", lw=1.25, label="Wearable estimate")
            ax.step(t, signals[finger]["target_n"], where="post", color="#465D74", lw=1.1,
                    linestyle=(0, (4, 2)), label="Effective target")
            ax.set_ylabel("Force (N)")
            ax.set_xlim(0, t[-1])
            ax.spines[:].set_visible(False)
            ax.tick_params(length=0)
            ax.grid(color="#DDE6E9", linewidth=.6)
            ax.set_axisbelow(True)
        axes[1].set_xlabel("Elapsed time (s)")
        fig.legend(*axes[0].get_legend_handles_labels(), loc="upper right",
                   bbox_to_anchor=(.99, .96), ncol=2, frameon=False)
        fig.text(.025, .03, f"Trial {record['trial_id']}   ·   Signed wearable estimate before display scaling",
                 color=muted, fontsize=8.5)
        name = figures / f"tracking_{record['trial_id']}"
        fig.savefig(name.with_suffix(".png"), dpi=450)
        fig.savefig(name.with_suffix(".pdf"), metadata={"CreationDate": None})
        plt.close(fig)


def trial_directories(root, first, last):
    directories = sorted(d for d in (root / "raw").glob("*") if d.is_dir())
    names = {d.name for d in directories}
    for flag, name in (("--first", first), ("--last", last)):
        if name is not None:
            require(name in names, f"{flag} trial ID not found in raw/: {name!r}")
    require(first is None or last is None or first <= last, "--first must not follow --last")
    return [d for d in directories if (first is None or first <= d.name) and (last is None or d.name <= last)]


def analyze(root, figures=True, *, first=None, last=None):
    directories = trial_directories(root, first, last)
    results = root / "results"
    results.mkdir(parents=True, exist_ok=True)
    attempts, rows = [], []
    for directory in directories:
        record = {"trial_id": directory.name}
        attempts.append(record)
        try:
            meta = json.loads((directory / "metadata.json").read_text(encoding="utf-8"))
            if isinstance(meta, dict):
                record.update({k: meta.get(k) for k in (*GROUP, "status")})
            validate_metadata(meta, directory.name)
            time, signals, outcome, height = read_samples(directory / "samples.csv", meta)
        except (OSError, ValueError, TypeError, KeyError, IndexError, OverflowError, csv.Error) as exc:
            record["exclusion"] = str(exc) or type(exc).__name__
            continue
        record.update(samples=len(time), duration_ms=time[-1], outcome=outcome, max_cup_height_m=height)
        metrics = []
        for finger, other in zip(FINGERS, reversed(FINGERS)):
            other_target = signals[other]["target_n"] if meta["mode"] == "tsf" else None
            scores = score(time, signals[finger], meta["adc_n_per_count"], other_target)
            metrics.append(dict(trial_id=directory.name, finger=finger, outcome=outcome,
                                **{k: meta[k] for k in GROUP}, **scores))
        rows.extend(metrics)
        if figures and any(not row["tracking_exclusion"] for row in metrics):
            plot(root, record, time, signals)
    summary = list(aggregate(rows))
    write_table(results / "attempts.csv",
                ["trial_id", *GROUP, "status", "exclusion", "samples", "duration_ms", "outcome", "max_cup_height_m"],
                attempts)
    write_table(results / "per_trial.csv",
                ["trial_id", *GROUP, "finger", "outcome", "tracking_exclusion", "active_samples",
                 "source_observed_samples", "inactive_samples", "inactive_exclusion", *METRICS, *COUNTS], rows)
    write_table(results / "summary.csv",
                [*GROUP, "finger", "attempts", "tracking_trials", "lifted", "dropped", "crushed",
                 "extracted", "incomplete", "success_pct", *COUNTS,
                 *(f"{prefix}_{metric}" for metric in METRICS for prefix in ("n", "mean", "sd"))], summary)
    return len(attempts), len(rows) // 2, sum(not row["tracking_exclusion"] for row in rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=HERE, help="Experiment directory containing raw/")
    parser.add_argument("--no-figures", action="store_true", help="Write CSV tables only")
    parser.add_argument("--first", help="First trial ID to include, in lexicographic order")
    parser.add_argument("--last", help="Last trial ID to include, in lexicographic order")
    args = parser.parse_args()
    try:
        total, eligible, tracked = analyze(args.root, not args.no_figures, first=args.first, last=args.last)
    except ValueError as exc:
        parser.error(str(exc))
    print(f"{total} directories, {eligible} accepted runs, {tracked} scored finger traces")
