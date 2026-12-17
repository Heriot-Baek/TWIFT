"""Plot the scripted MuJoCo cup pilot from its saved 100 Hz traces and summary."""

import csv
import os
from pathlib import Path

HERE = Path(__file__).resolve().parent
os.environ["MPLCONFIGDIR"] = str(HERE.parent / "firmware/build/matplotlib")

import matplotlib

matplotlib.use("Agg")
from matplotlib import pyplot as plt


INK = "#152D3C"
MUTED = "#455E6B"
STYLES = {
    "lifted": ("Lifted", "#007F73", "o"),
    "crushed": ("Crushed", "#BA492E", "X"),
    "running": ("Incomplete", "#405E92", "D"),
}
LABEL_BOX = dict(facecolor="white", edgecolor="none", pad=0.5)


def read_rows(name):
    path = HERE / "benchmarks" / f"cup_pilot_{name}.csv"
    with path.open(encoding="utf-8", newline="") as stream:
        records = list(csv.DictReader(stream))
    if not records or any(r["dataset"] != "scripted_mujoco_cup_pilot" for r in records):
        raise ValueError(f"Expected scripted simulation records in {path}")
    return records


def plot_peaks(ax, summary):
    ax.set_title("(a)   Peak pad force by closure", loc="left", fontweight="bold", fontsize=10, pad=10)
    ax.set_xlabel("Commanded gripper closure (%)", labelpad=6)
    ax.set_ylabel("Mean of left and right peaks (N)", labelpad=6)
    ax.set(xlim=(18.5, 41.5), ylim=(-0.55, 15), yticks=range(0, 15, 2))
    closure = [100 * float(r["closure_fraction"]) for r in summary if r["profile"] == "standard"]
    ax.set_xticks(closure, [f"{x:g}" for x in closure])
    for row in summary:
        if row["profile"] != "standard":
            continue
        x = float(row["closure_fraction"]) * 100
        y = (float(row["peak_left_N"]) + float(row["peak_right_N"])) / 2
        _, color, marker = STYLES[row["task_outcome"]]
        ax.vlines(x, 0, y, color=color, linewidth=1.1, alpha=.45)
        ax.plot(x, y, marker, color=color, markeredgecolor="white", markersize=7)
        ax.annotate(f"{y:.2f}", (x, y), xytext=(0, 7), textcoords="offset points",
                    color=color, ha="center", fontsize=8, fontweight="bold", bbox=LABEL_BOX)
    for label, color, marker in STYLES.values():
        ax.plot([], [], marker, label=label, color=color, markersize=6)
    ax.legend(loc="upper left", frameon=True, framealpha=1, edgecolor="none", fontsize=8.5,
              handlelength=1, labelspacing=.55)


def plot_lift(ax, summary, traces):
    ax.set_title("(b)   Release timing at 30% closure", loc="left", fontweight="bold", fontsize=10, pad=10)
    ax.set_xlabel("Elapsed simulation time (s)", labelpad=6)
    ax.set_ylabel("Cup height above stand (cm)", labelpad=6)
    ax.set(xlim=(3.8, 7.45), ylim=(-.4, 13.4), xticks=(4, 4.5, 5, 5.5, 6, 6.5, 7), yticks=range(0, 14, 2))
    ax.axhline(8, linestyle=(0, (3, 3)), color=MUTED, lw=.9)
    ax.text(7.39, 8.3, "8 cm", color=MUTED, fontsize=8, ha="right")
    for row in summary:
        if float(row["closure_fraction"]) != .30:
            continue
        profile = row["profile"]
        data = [r for r in traces if r["profile"] == profile and float(r["closure_fraction"]) == .30]
        time = [float(r["elapsed_s"]) for r in data]
        height = [100 * float(r["lift_m"]) for r in data]
        label, color, marker = STYLES[row["task_outcome"]]
        standard = profile == "standard"
        ax.plot(time, height, color=color, lw=2 if standard else 1.55,
                linestyle="solid" if standard else (0, (3, 2)))
        t = float(row["terminal_s"] if standard else row["release_start_s"])
        y = height[time.index(t)]
        ax.plot(t, y, marker, color=color, markeredgecolor="white", markersize=6)
        if standard:
            ax.text(5.95, 11.75, f"{label} at {t:.2f} s", fontsize=8.5, color=color,
                    fontweight="bold", ha="center", bbox=LABEL_BOX)
        else:
            ax.annotate(f"Release\nat {t:.2f} s", (t, y), xytext=(3.93, 10.6),
                        arrowprops=dict(arrowstyle="-", color=color, lw=.9), fontsize=8.5, color=color)
            ax.text(5.28, 1.05, label, fontsize=8.5, color=color, fontweight="bold")


def main():
    summary, traces = read_rows("summary"), read_rows("traces")
    plt.rcParams.update({"font.size": 9, "text.color": INK, "axes.labelcolor": MUTED,
                         "xtick.color": MUTED, "ytick.color": MUTED, "pdf.fonttype": 42})
    fig, axes = plt.subplots(1, 2, figsize=(9.2, 4.6))
    fig.subplots_adjust(left=.081, right=.98, bottom=.265, top=.744, wspace=.28)
    fig.text(.025, .915, "Paper cup lifting in MuJoCo", fontweight="bold", fontsize=15)
    fig.text(.025, .852, "Scripted UR5e and 2F-85 pilot   ·   Eight closure settings and one early release",
             color=MUTED, fontsize=10)
    for ax in axes:
        ax.set_axisbelow(True)
        ax.grid(axis="y", color="#DDE6E9", linewidth=.65)
        ax.spines[["top", "left", "right"]].set_visible(False)
        ax.spines["bottom"].set_color("#98ADB7")
        ax.tick_params(length=0, pad=5, labelsize=8)
    plot_peaks(axes[0], summary)
    plot_lift(axes[1], summary, traces)
    fig.text(.025, .087, "A successful lift requires an upright cup held by both pads at least 8 cm above the stand for 0.5 s.",
             color=MUTED, fontsize=8.5)
    fig.text(.025, .042, f"MuJoCo {summary[0]['mujoco_version']} simulation   ·   100 Hz sampling   ·   One run per condition",
             color=MUTED, fontsize=8.5)
    figures = HERE / "figures"
    figures.mkdir(exist_ok=True)
    fig.savefig(figures / "cup_pilot.png", dpi=400)
    fig.savefig(figures / "cup_pilot.pdf", metadata={"CreationDate": None})
    plt.close(fig)


if __name__ == "__main__":
    main()
