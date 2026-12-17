"""Reproduce the delayed-spring controller comparison without USB or Docker.

Run with Python 3, Matplotlib and g++. Both builds execute the native C++
regression checks. All metrics describe model predictions in ADC counts and
milliseconds, independently of the wearable's approximate force conversion.
"""

import csv
from itertools import product
import os
from pathlib import Path
from statistics import fmean
import subprocess
from tempfile import TemporaryDirectory


HERE = Path(__file__).resolve().parent
FIRMWARE = HERE.parent / "firmware"
BUILD = FIRMWARE / "build"
DEMANDS = (12, 30, 60, 120)
CONTROLLERS = ("Baseline", "Adaptive")
MEASURES = ("t90_ms", "peak_excess_adc", "hold_mae_adc", "release_to_10_ms")
DATASET = "synthetic_spring_model"


def simulate(controller, work):
    executable = work / controller
    flags = ["-DBASELINE"] if controller == "Baseline" else []
    subprocess.run(
        ["g++", "-std=c++17", "-O2", *flags, FIRMWARE / "tests/follow_response.cpp", "-o", executable],
        env={**os.environ, "TMPDIR": str(work)}, check=True,
    )
    output = subprocess.check_output([executable, "--csv"], text=True)
    rows = [{"dataset": DATASET, "controller": controller, **row}
            for row in csv.DictReader(output.splitlines())]
    grid = list(product(DEMANDS, (1.0, 2.5, 5.0), (20, 40, 60), (-10, 0, 10)))
    conditions = [(int(row["demand_adc"]), float(row["stiffness_adc_per_pwm"]),
                   int(row["delay_ms"]), int(row["contact_shift_pwm"])) for row in rows]
    if conditions != grid:
        raise ValueError(f"{controller} did not complete the expected parameter sweep")
    # The C++ test uses 2000 as a sentinel if a crossing was never observed.
    if any(int(row["t90_ms"]) >= 2000 or int(row["release_to_10_ms"]) >= 1200 for row in rows):
        raise ValueError(f"{controller} missed a threshold crossing. Inspect the model before averaging.")
    return rows


def summarize(controller, rows):
    for demand in (*DEMANDS, None):
        group = [row for row in rows if demand is None or int(row["demand_adc"]) == demand]
        yield {
            "dataset": DATASET,
            "controller": controller,
            "scope": "overall" if demand is None else "per_demand",
            "demand_adc": demand,
            "conditions": len(group),
            **{f"mean_{key}": round(fmean(float(row[key]) for row in group), 6) for key in MEASURES},
            "max_peak_excess_adc": max(int(row["peak_excess_adc"]) for row in group),
        }


def write_csv(path, rows):
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys(), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def plot(summary):
    os.environ["MPLCONFIGDIR"] = str(BUILD / "matplotlib")
    import matplotlib

    matplotlib.use("Agg")
    from matplotlib import pyplot as plt
    from matplotlib.ticker import MaxNLocator

    ink, muted = "#152D3C", "#455E6B"
    colors = ("#465D74", "#007F73")
    plt.rcParams.update({"font.size": 9, "text.color": ink, "axes.labelcolor": muted,
                         "xtick.color": muted, "ytick.color": muted, "pdf.fonttype": 42})
    fig, axes = plt.subplots(1, 2, figsize=(8.9, 4.15))
    fig.subplots_adjust(left=.085, right=.985, bottom=.23, top=.735, wspace=.29)
    fig.text(.025, .93, "Controller response", fontweight="bold", fontsize=15)
    fig.text(.025, .87, "Delayed spring model predictions", color=muted, fontsize=10)
    panels = [
        ("(a)   Time to 90% of target", "mean_t90_ms", "Mean time (ms)", "%.0f"),
        ("(b)   Peak overshoot", "mean_peak_excess_adc", "Mean excess (ADC counts)", "%.2f"),
    ]
    for ax, (title, metric, label, fmt) in zip(axes, panels):
        ax.set_title(title, loc="left", fontweight="bold", fontsize=10, pad=9, color=ink)
        ax.set_axisbelow(True)
        ax.grid(axis="y", color="#DDE6E9", linewidth=.65)
        ax.spines[["top", "left", "right"]].set_visible(False)
        ax.spines["bottom"].set_color("#98ADB7")
        ax.tick_params(length=0, pad=5)
        ax.yaxis.set_major_locator(MaxNLocator(nbins=5, integer=True))
        ax.set_ylabel(label, labelpad=6)
        ax.set_xlabel("Target above sensor zero (ADC counts)", labelpad=7)
        ax.set_xticks(range(len(DEMANDS)), DEMANDS)
        for controller, color, offset in zip(CONTROLLERS, colors, (-.19, .19)):
            means = [row[metric] for row in summary
                     if row["controller"] == controller and row["scope"] == "per_demand"]
            bars = ax.bar([i + offset for i in range(len(means))], means, width=.345,
                          color=color, label=controller)
            ax.bar_label(bars, fmt=fmt, fontsize=8, color=color, padding=3,
                         bbox={"facecolor": "white", "edgecolor": "none", "pad": .3})
        ax.set_ylim(0, ax.get_ylim()[1] * 1.10)
    fig.legend(*axes[0].get_legend_handles_labels(), loc="upper right",
               bbox_to_anchor=(.99, .96), ncol=2, frameon=False, handlelength=1.2)
    fig.text(.025, .037, "Each bar averages 27 matched combinations of stiffness, delay and contact offset.",
             color=muted, fontsize=8.5)
    figures = HERE / "figures"
    figures.mkdir(exist_ok=True)
    fig.savefig(figures / "controller_model.png", dpi=450)
    fig.savefig(figures / "controller_model.pdf", metadata={"CreationDate": None})
    plt.close(fig)


def main():
    BUILD.mkdir(exist_ok=True)
    trials, summary = [], []
    with TemporaryDirectory(dir=BUILD, prefix="controller_benchmark_") as directory:
        for controller in CONTROLLERS:
            rows = simulate(controller, Path(directory))
            trials.extend(rows)
            summary.extend(summarize(controller, rows))
    benchmarks = HERE / "benchmarks"
    benchmarks.mkdir(exist_ok=True)
    write_csv(benchmarks / "controller_model_trials.csv", trials)
    write_csv(benchmarks / "controller_model_summary.csv", summary)
    plot(summary)
    for row in summary:
        if row["scope"] == "overall":
            print(f"{row['controller']} model predictions over {row['conditions']} conditions, "
                  f"mean t90 {row['mean_t90_ms']:.2f} ms, mean excess {row['mean_peak_excess_adc']:.3f} ADC counts")


if __name__ == "__main__":
    main()
