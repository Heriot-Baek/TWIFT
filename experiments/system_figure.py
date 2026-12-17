"""Draw the two force paths for the report as a vector PDF and a 450 dpi PNG."""

import os
from pathlib import Path

HERE = Path(__file__).resolve().parent
os.environ["MPLCONFIGDIR"] = str(HERE.parent / "firmware/build/matplotlib")

import matplotlib

matplotlib.use("Agg")
from matplotlib import pyplot as plt
from matplotlib.patches import Arc, Circle, FancyArrowPatch, FancyBboxPatch

INK, MUTED, RULE = "#15191F", "#495362", "#D9DFE7"
BLUE, GREEN = "#1757D6", "#007762"


def plot():
    # Coordinates are typographic points. Keep the same proportions for print.
    width, height = 660, 342
    plt.rcParams.update({"font.family": "DejaVu Sans", "pdf.fonttype": 42})
    fig = plt.figure(figsize=(width / 72, height / 72))
    ax = fig.add_axes((0, 0, 1, 1), xlim=(0, width), ylim=(height, 0))
    ax.set_axis_off()

    def text(x, y, label, size=10, color=MUTED, bold=False, align="center"):
        ax.text(x, y, label, ha=align, va="center", color=color, fontsize=size,
                fontweight="bold" if bold else "normal")

    def line(xs, ys, color, weight=1.4):
        ax.plot(xs, ys, color=color, linewidth=weight, solid_capstyle="round")

    def arrow(x, y, end_x, end_y, color=BLUE):
        ax.add_patch(FancyArrowPatch((x, y), (end_x, end_y), arrowstyle="-|>",
                                     mutation_scale=10, linewidth=1.3, shrinkA=0, shrinkB=0, color=color))

    def panel(x, y, w, h, color):
        ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=9",
                                    facecolor=color, edgecolor="none"))

    def dot(x, y, radius, color):
        ax.add_patch(Circle((x, y), radius, color=color, lw=0))

    text(16, 24, "From grip to fingertip", 17, INK, True, "left")
    text(644, 24, "One loop per finger", 10, MUTED, align="right")
    line([16, 644], [48, 48], RULE, .7)

    # The host chooses a single source. GELLO supplies motion in both modes.
    panel(16, 66, 132, 67, "#F3F5F8")
    panel(16, 149, 132, 67, "#F3F5F8")
    for row in range(4):
        for col in range(7):
            dot(70 + col * 4, 78 + row * 4, 1.28, BLUE)
    text(82, 104, "TSF-85", 11, INK, True)
    text(82, 119, "Physical pad")
    for sign in (-1, 1):
        line([82 + sign * 5, 82 + sign * 10, 82 + sign * 10, 82 + sign * 6],
             [161, 161, 174, 174], BLUE, 1.9)
    dot(82, 168, 3, BLUE)
    text(82, 188, "MuJoCo", 11, INK, True)
    text(82, 203, "Simulated pad")
    arrow(82, 242, 82, 221, MUTED)
    text(82, 257, "GELLO", 11, INK, True)
    text(82, 273, "Motion and grip")
    for y in (99, 182):
        arrow(153, y, 188, y)

    # Only the Uno closes the feedback loop. The browser plots a scaled estimate.
    panel(193, 66, 128, 150, "#EDF3FF")
    for i, length in enumerate((4, 9, 6, 12, 6)):
        line([245 + i * 6] * 2, [98 - length, 98 + length], BLUE, 2.5)
    text(257, 130, "Host", 12, INK, True)
    text(257, 153, "Select one source")
    text(257, 171, "Divide by D")
    text(257, 189, "Cap the target")
    arrow(326, 141, 380, 141)
    text(353, 129, "Target", 9, BLUE)
    panel(385, 66, 260, 150, "#EBF7F4")
    line([515, 515], [87, 194], "#CBDFDC", .8)
    for i in (-1, 1):
        for offset in (-6, 0, 6):
            line([450 + offset] * 2, [98 + i * 9, 98 + i * 13], GREEN)
            line([450 + i * 9, 450 + i * 13], [98 + offset] * 2, GREEN)
    ax.add_patch(FancyBboxPatch((441, 89), 18, 18, boxstyle="round,pad=0,rounding_size=2",
                                facecolor="none", edgecolor=GREEN, lw=1.7))
    dot(450, 98, 3.2, GREEN)
    text(450, 130, "Arduino Uno", 11.5, INK, True)
    text(450, 153, "Compare forces")
    text(450, 171, "Adjust travel")
    text(450, 189, "Every 20 ms")
    arrow(473, 98, 556, 98, GREEN)
    text(515, 87, "I²C", 9, GREEN, True)
    for r in (6, 11, 16):
        ax.add_patch(Arc((580, 101), r * 1.6, r * 1.7, theta1=180, theta2=360, color=GREEN, lw=1.65))
    line([568, 592], [106, 106], GREEN, 2)
    text(580, 130, "Wearable", 11.5, INK, True)
    text(580, 153, "PCA9685 driver")
    text(580, 171, "Servo and cable")
    text(580, 189, "Contact pad")

    arrow(580, 221, 580, 241, GREEN)
    text(580, 257, "Fingertip FSR", 10.5, GREEN, True)
    text(580, 274, "Force estimate")
    line([532, 482], [260, 260], GREEN)
    arrow(482, 260, 482, 221, GREEN)
    line([418, 418], [221, 260], MUTED)
    arrow(418, 260, 327, 260, MUTED)
    text(372, 248, "Serial", 9)
    text(257, 257, "Trial record", 11, INK, True)
    text(257, 274, "Target and estimate")
    line([16, 644], [298, 298], RULE, .7)
    text(16, 319, "Display", 9.5, INK, True, "left")
    text(67, 319, "The panel multiplies the wearable estimate by D. The trial log keeps the original estimate.",
         9.5, align="left")
    figures = HERE / "figures"
    figures.mkdir(exist_ok=True)
    fig.savefig(figures / "system_overview.png", dpi=450)
    fig.savefig(figures / "system_overview.pdf", metadata={"CreationDate": None})
    plt.close(fig)


if __name__ == "__main__":
    plot()
