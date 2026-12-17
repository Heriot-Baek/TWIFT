"""Inspect two fixed diagnostic sessions. Never alter inputs or primary tables.

The ADC check reproduces the 3..1023 acceptance range at the time of review.
Each event covers one contiguous run outside that range on a single finger.
Time boundaries refer to observed samples, not estimated sensor fault duration.
"""

import csv
from hashlib import sha256
import json
import os
from pathlib import Path

HERE = Path(__file__).resolve().parent
os.environ["MPLCONFIGDIR"] = str(HERE.parents[1] / "firmware/build/matplotlib")

import matplotlib

matplotlib.use("Agg")
from matplotlib import pyplot as plt
import numpy as np


IDS = ("20261217_215301_470416_mujoco", "20261217_215518_338530_tsf")
FINGERS = ("thumb", "forefinger")
INK, MUTED, RULE = "#152D3C", "#455E6B", "#DDE6E9"
RED, BLUE, GREEN = "#BA492E", "#405E92", "#007F73"


def inspect(trial):
    root = HERE.parent / "raw" / trial
    meta = json.loads((root / "metadata.json").read_text(encoding="utf-8"))
    path = root / "samples.csv"
    with path.open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    time = np.array([int(r["elapsed_ms"]) for r in rows])
    if (trial != meta["trial_id"] or len(rows) != meta["rows"] or time[0] != 0
            or not np.all(np.diff(time) > 0)):
        raise ValueError(f"Unexpected metadata, row count or time sequence for {trial}")
    height = [float(r["cup_height_m"]) for r in rows if r["cup_height_m"]]
    terminal = next((r for r in rows if r["outcome"] not in ("", "running")), {})
    common = dict(trial_id=trial, scope="diagnostic_only", status=meta["status"],
                  samples=len(rows), dropped_rows=meta["dropped_rows"], elapsed_ms=int(time[-1]),
                  max_gap_ms=int(np.diff(time).max()), last_raw_outcome=rows[-1]["outcome"],
                  first_terminal_ms=terminal.get("elapsed_ms"), max_cup_height_m=max(height, default=None),
                  samples_sha256=sha256(path.read_bytes()).hexdigest())
    summary, events, sources = [], [], {}
    for finger in FINGERS:
        adc = np.array([int(r[f"{finger}_adc"]) for r in rows])
        target = np.array([float(r[f"{finger}_target_n"]) for r in rows])
        source = np.array([float(r[f"{finger}_source_n"] or "nan") for r in rows])
        sources[finger] = source
        active = target >= 4 * meta["adc_n_per_count"] - 5.1e-9
        bad = (adc < 3) | (adc > 1023)
        # Zero padding handles intervals at either recording boundary.
        edges = np.flatnonzero(np.diff(np.r_[0, bad, 0])).reshape(-1, 2)
        for start, stop in edges:
            events.append(dict(
                trial_id=trial, finger=finger, start_ms=time[start], last_bad_ms=time[stop-1],
                bad_samples=stop-start, active_samples=int(active[start:stop].sum()),
                prior_ms=time[start-1] if start else None, prior_adc=adc[start-1] if start else None,
                min_adc=min(adc[start:stop]), max_adc=max(adc[start:stop]),
                next_ms=time[stop] if stop < len(rows) else None,
                next_adc=adc[stop] if stop < len(rows) else None,
                first_target_n=target[start], first_source_n=source[start],
            ))
        flags = []
        if bad.any():
            flags.append("adc_out_of_range")
        if not np.isfinite(source).all():
            flags.append("source_missing")
        if np.all(source == 0):
            flags.append("source_always_zero")
        if not active.any():
            flags.append("no_active_target")
        summary.append(dict(**common, finger=finger, channel_flags="|".join(flags),
                            bad_adc_samples=int(bad.sum()), bad_adc_intervals=len(edges),
                            bad_active_samples=int((bad & active).sum()),
                            active_samples=int(active.sum()), source_zero_samples=int((source == 0).sum()),
                            source_max_n=np.nanmax(source)))
    for row in summary:
        row["session_qc"] = "excluded_adc_out_of_range" if events else "diagnostic_only"
    return summary, events, (time / 1000, height, sources)


def write(name, rows):
    with (HERE / name).open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys(), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def plot(summary, events, traces):
    plt.rcParams.update({"font.size": 9, "text.color": INK, "axes.labelcolor": MUTED,
                         "xtick.color": MUTED, "ytick.color": MUTED, "pdf.fonttype": 42})
    fig, (qc, cup, pads) = plt.subplots(3, 1, sharex=True, figsize=(9, 6.6),
                                       gridspec_kw={"height_ratios": [1.3, 1, 1]})
    fig.subplots_adjust(left=.20, right=.96, top=.81, bottom=.16, hspace=.64)
    fig.text(.035, .937, "Wearable recording checks", fontsize=16, weight="bold")
    fig.text(.035, .895, "17 December 2026   ·   Both sessions excluded from primary analysis",
             color=RED, fontsize=10, weight="bold")
    for ax in (qc, cup, pads):
        ax.set_axisbelow(True)
        ax.spines[:].set_visible(False)
        ax.grid(color=RULE, lw=.7)
        ax.tick_params(length=0, pad=5)
        ax.set_xlim(0, 110)
    qc.set_title("(a)   Out-of-range ADC readings", loc="left", weight="bold", fontsize=10)
    labels = []
    for i, row in enumerate(summary):
        label = "MuJoCo" if row["trial_id"] == IDS[0] else "TSF-85"
        labels.append(f"{label}   {row['finger']}")
        qc.hlines(i, 0, row["elapsed_ms"]/1000, color="#A3B6BE", lw=1.3)
        for event in events:
            if (event["trial_id"], event["finger"]) == (row["trial_id"], row["finger"]):
                x = event["start_ms"]/1000
                qc.plot(x, i, "o", markersize=6, color=RED, markeredgecolor="white", zorder=3)
                qc.text(x, i-.19, str(event["min_adc"]), ha="center", va="bottom", color=RED, fontsize=8)
    qc.set(yticks=range(4), yticklabels=labels, ylim=(3.45, -.75))
    qc.grid(False, axis="y")
    (t, height, _), (tsf_t, _, source) = traces
    cup.set_title("(b)   MuJoCo   ·   Recorded cup height", loc="left", weight="bold", fontsize=10)
    cup.plot(t, height, lw=1.35, color=GREEN)
    first = float(summary[0]["first_terminal_ms"]) / 1000
    cup.axvline(first, color=MUTED, linestyle="--", lw=1)
    cup.text(first-1.5, .22, f'First “lifted” flag at {first:.3f} s', ha="right", color=MUTED)
    cup.set(ylabel="Height (m)", yticks=[0, .1, .2, .3], ylim=(-.02, .32))
    pads.set_title("(c)   TSF-85   ·   Recorded source force", loc="left", weight="bold", fontsize=10)
    pads.plot(tsf_t, source["forefinger"], lw=1, color=GREEN, label="Forefinger")
    pads.plot(tsf_t, source["thumb"], lw=1.8, color=BLUE, linestyle="--", label="Thumb")
    pads.legend(loc="upper right", frameon=False, ncol=2, bbox_to_anchor=(1.01, 1.42))
    pads.set(ylabel="Source (N)", xlabel="Elapsed time in each recording (s)",
             ylim=(-1.4, 24), yticks=[0, 10, 20])
    fig.text(.035, .058, f"Red dots show all {len(events)} isolated ADC readings below 3. Labels give raw counts.",
             color=MUTED, fontsize=8.5)
    fig.text(.035, .028, f"The TSF-85 thumb source was zero in all {len(tsf_t):,} samples. No corrections were applied.",
             color=MUTED, fontsize=8.5)
    fig.savefig(HERE / "session_qc.png", dpi=400)
    fig.savefig(HERE / "session_qc.pdf", metadata={"CreationDate": None})
    plt.close(fig)


def main():
    summary, events, traces = [], [], []
    for trial in IDS:
        rows, problems, trace = inspect(trial)
        summary.extend(rows)
        events.extend(problems)
        traces.append(trace)
    # This chart describes these two unchanged recordings only.
    if (not events or any(e["bad_samples"] != 1 or e["max_adc"] >= 3 for e in events)
            or not np.all(traces[1][2]["thumb"] == 0) or summary[0]["last_raw_outcome"] != "lifted"
            or any(r["session_qc"] != "excluded_adc_out_of_range" for r in summary)):
        raise ValueError("Unexpected recording contents. Review the fixed diagnostic annotations.")
    events.sort(key=lambda e: (e["trial_id"], e["start_ms"]))
    write("session_qc.csv", summary)
    write("adc_intervals.csv", events)
    plot(summary, events, traces)
    print(f"Diagnostics only: {len(IDS)} sessions, {len(events)} isolated ADC readings out of range.")


if __name__ == "__main__":
    main()
