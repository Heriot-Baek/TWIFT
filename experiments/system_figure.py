"""Render the wearable feedback loop as a vector PDF and a 450 dpi PNG."""

import os
from pathlib import Path

HERE = Path(__file__).resolve().parent
os.environ["MPLCONFIGDIR"] = str(HERE.parent / "firmware/build/matplotlib")

import matplotlib

matplotlib.use("Agg")
from matplotlib import pyplot as plt
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch

INK = "#152D3C"
MUTED = "#455E6B"
FLOW = "#465D74"
SENSE = "#00786C"
LOG = "#804B8A"
RULE = "#C1D0D7"


def plot():
    # Lay out the figure in typographic points to preserve print sizes.
    width, height = 642, 313
    plt.rcParams.update({"font.family": "DejaVu Sans", "pdf.fonttype": 42})
    fig = plt.figure(figsize=(width / 72, height / 72))
    ax = fig.add_axes((0, 0, 1, 1), xlim=(0, width), ylim=(height, 0))
    ax.set_axis_off()

    def text(x, y, label, size=9, color=MUTED, bold=False, align="center"):
        ax.text(x, y, label, ha=align, va="center", color=color, fontsize=size,
                fontweight="bold" if bold else "normal")

    def box(x, y, w, h, fill="white", edge=RULE):
        ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=4",
                                    facecolor=fill, edgecolor=edge, linewidth=0.9))

    def arrow(start, end, color=FLOW):
        ax.add_patch(FancyArrowPatch(start, end, arrowstyle="-|>", mutation_scale=10,
                                     linewidth=1.4, shrinkA=0, shrinkB=1.2, color=color))

    text(16, 21, "Two-channel force feedback", 15, INK, True, "left")
    text(626, 22, "Thumb and forefinger", 10, MUTED, align="right")
    ax.hlines([41, 275], 16, 626, color=RULE, linewidth=.7)
    for x, heading in [(16, "FORCE SOURCES"), (178, "HOST COMPUTER"),
                       (342, "CONTROLLER"), (501, "WEARABLE")]:
        text(x, 57, heading, 8.4, FLOW, True, "left")

    # Either input may supply the reference. GELLO controls only the simulation.
    box(16, 72, 126, 47, "#F3F6F9")
    text(79, 88, "TSF-85", 10.5, INK, True)
    text(79, 104, "Tactile sensor arrays")
    box(16, 134, 126, 58, "#F3F6F9")
    text(79, 149, "MuJoCo", 10.5, INK, True)
    text(79, 165, "UR5e and 2F-85")
    text(79, 179, "Pad contact forces")
    box(16, 218, 126, 44)
    text(79, 232, "GELLO", 10.5, INK, True)
    text(79, 248, "Joint and grip inputs")
    arrow((79, 218), (79, 192))
    arrow((142, 96), (178, 96))
    arrow((142, 163), (178, 163))

    box(178, 85, 124, 89, "#F3F6F9", FLOW)
    text(240, 101, r"Select input $F$", 10.1, INK, True)
    text(240, 117, "Scale and limit", 9.4)
    text(240, 138, r"$F_{\mathrm{ref}}=\min(F/D,\,F_{\mathrm{lim}})$", 11, INK)
    text(240, 159, "Per-finger limit")
    arrow((302, 130), (342, 130))
    text(322, 120, "Target", 8, FLOW)

    box(342, 85, 119, 89, "#EAF6F4", SENSE)
    text(401.5, 103, "Arduino Uno", 10.5, INK, True)
    text(401.5, 122, "Adaptive control", 9.6, SENSE, True)
    text(401.5, 139, "50 Hz feedback")
    text(401.5, 155, "Predictive damping")
    arrow((461, 130), (501, 130))
    text(481, 120, "I²C", 8.5, FLOW)

    box(501, 85, 125, 89, "#EAF6F4", SENSE)
    text(563.5, 103, "PCA9685", 10.5, INK, True)
    text(563.5, 122, "PWM driver")
    text(563.5, 139, "Two servos")
    text(563.5, 155, "Cable-driven pads")

    # Route measured signals back to the controller, separately from logging.
    arrow((563.5, 174), (563.5, 218), SENSE)
    text(573, 196, "Contact", 8.4, SENSE, align="left")
    box(501, 218, 125, 44, "#EAF6F4", SENSE)
    text(563.5, 232, "Fingertip sensors", 10, INK, True)
    text(563.5, 248, "Two FSRs")
    ax.plot([501, 421], [240, 240], color=SENSE, linewidth=1.4)
    arrow((421, 240), (421, 174), SENSE)
    text(461, 229, "Feedback", 8.5, SENSE, True)
    text(461, 251, "Analog signal", 8.5, SENSE)

    box(178, 218, 124, 44, "#F8F3F9", LOG)
    text(240, 232, "Data log", 10.5, INK, True)
    text(240, 248, "Target and response")
    ax.plot([362, 362], [174, 240], color=LOG, linewidth=1.4)
    arrow((362, 240), (302, 240), LOG)
    text(332, 229, "Serial", 8.5, LOG)

    text(16, 294, "Display", 9, INK, True, "left")
    text(62, 294, r"The graph multiplies the estimated wearable force by the divisor $D$ and leaves the source unchanged.",
         8.6, align="left")
    figures = HERE / "figures"
    figures.mkdir(exist_ok=True)
    fig.savefig(figures / "system_overview.png", dpi=450)
    fig.savefig(figures / "system_overview.pdf", metadata={"CreationDate": None})
    plt.close(fig)


if __name__ == "__main__":
    plot()
