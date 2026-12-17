"""Plot thumb-stream host reception timing from the three idle preflight CSVs."""

from collections import Counter
import csv
import os
from pathlib import Path
from statistics import median

HERE = Path(__file__).resolve().parent
os.environ["MPLCONFIGDIR"] = str(HERE.parent / "firmware/build/matplotlib")

import matplotlib

matplotlib.use("Agg")
from matplotlib import pyplot as plt


INK = "#152D3C"
MUTED = "#455E6B"
RULE = "#DDE6E9"
# A single channel prevents two time-aligned finger records counting as two messages.
TRACES = (
    ("tsf", "TSF-85", "Tactile sensor", "#405E92", (0, (2, 1.5))),
    ("mujoco", "MuJoCo", "Coupled rendering (before)", "#BA492E", (0, (5, 2))),
    ("mujoco_threaded", "MuJoCo", "Separate rendering (after)", "#007F73", "solid"),
)


def thumb_intervals(name):
    path = HERE / "benchmarks" / f"stream_{name}_preflight.csv"
    with path.open(encoding="utf-8", newline="") as stream:
        ages = [int(row["age_ms"]) for row in csv.DictReader(stream) if row["stream"] == "thumb"]
    intervals = [older - newer for older, newer in zip(ages, ages[1:])]
    if not intervals or min(intervals) <= 0 or min(ages) < 0 or max(ages) > 12000:
        raise ValueError(f"Expected ordered thumb samples in a 12 s window in {path}")
    return intervals


def timing_distribution(ax, intervals, color, style):
    # Draw the empirical cumulative distribution directly from integer ages.
    x, y = [0], [0]
    count = 0
    for gap, n in sorted(Counter(intervals).items()):
        count += n
        x.append(gap)
        y.append(100 * count / len(intervals))
    ax.step(x, y, where="post", color=color, linestyle=style, lw=1.7)
    ax.plot(x[-1], 100, "o", color=color, markeredgecolor="white", markersize=5)


def main():
    plt.rcParams.update({"font.size": 9, "text.color": INK, "axes.labelcolor": MUTED,
                         "xtick.color": MUTED, "ytick.color": MUTED, "pdf.fonttype": 42})
    fig, (ax, table) = plt.subplots(1, 2, figsize=(9.2, 4.6), gridspec_kw={"width_ratios": [1, 1.35]})
    fig.subplots_adjust(left=.078, right=.978, bottom=.265, top=.744, wspace=.15)
    fig.text(.025, .915, "Host reception timing", fontsize=15, fontweight="bold")
    fig.text(.025, .852, "Thumb channel   ·   One 12 s idle recording per configuration",
             color=MUTED, fontsize=10)
    ax.set_title("(a)   Interval distribution", loc="left", fontweight="bold", fontsize=10, pad=10)
    ax.set_axisbelow(True)
    ax.grid(axis="y", color=RULE, linewidth=.65)
    ax.spines[["top", "left", "right"]].set_visible(False)
    ax.spines["bottom"].set_color("#98ADB7")
    ax.tick_params(length=0, pad=5, labelsize=8)
    ax.set_xlabel("Time between arrivals (ms)", labelpad=6)
    ax.set_ylabel("Cumulative share of intervals (%)", labelpad=6)
    ax.set(ylim=(-3, 106), yticks=range(0, 101, 20))

    table.set_title("(b)   Reception statistics", loc="left", fontweight="bold", fontsize=10, pad=10)
    table.set(xlim=(0, 1), ylim=(0, 1))
    table.set_axis_off()
    positions = (.49, .64, .80, .946)
    table.text(.01, .92, "Configuration", color=MUTED, fontsize=8.5, va="center")
    for x, label in zip(positions, ("Samples", "Rate\n(Hz)", "Median\n(ms)", "Max.\n(ms)")):
        table.text(x, .92, label, color=MUTED, fontsize=8, va="center", ha="center")
    table.hlines([.805, .535, .265, 0], 0, 1, color=RULE, linewidth=.75)
    longest = 0
    for y, (name, source, setting, color, style) in zip((.67, .4, .13), TRACES):
        intervals = thumb_intervals(name)
        longest = max(longest, max(intervals))
        timing_distribution(ax, intervals, color, style)
        samples = len(intervals) + 1
        rate = len(intervals) * 1000 / sum(intervals)
        stats = (str(samples), f"{rate:.2f}", f"{median(intervals):g}", str(max(intervals)))
        table.plot([.01, .079], [y+.053, y+.053], lw=1.9, color=color, linestyle=style)
        table.text(.10, y+.053, source, color=color, weight="bold", va="center", fontsize=9)
        table.text(.01, y-.054, setting, color=MUTED, va="center", fontsize=8)
        for x, value in zip(positions, stats):
            table.text(x, y, value, va="center", ha="center", fontsize=9)
        print(f"{name} thumb  {samples} samples  {rate:.2f} Hz  median {stats[2]} ms  max {stats[3]} ms")
    ax.set_xlim(10, longest + 3)
    fig.text(.025, .087, "Rates use the first and last arrival times. Each curve ends at the longest recorded interval.",
             fontsize=8.5, color=MUTED)
    fig.text(.025, .042, "Sample ages were rounded to 1 ms. Motor control was off during these recordings.",
             fontsize=8.5, color=MUTED)
    figures = HERE / "figures"
    figures.mkdir(exist_ok=True)
    fig.savefig(figures / "stream_timing.png", dpi=450)
    fig.savefig(figures / "stream_timing.pdf", metadata={"CreationDate": None})
    plt.close(fig)


if __name__ == "__main__":
    main()
