"""Render the README's two theme variants from the recorded cup lift."""

import csv
from pathlib import Path

HERE = Path(__file__).resolve().parent
TRIAL = "20261217_225106_179970_mujoco"
OUT = HERE.parent / "docs" / "assets"
START, END = 5, 18  # Elapsed Uno seconds, including approach and release.


def render(rows, dark):
    paper, ink, muted, grid, blue, teal = (
        ("#161b22", "#f0f3f9", "#adb7c4", "#353e4b", "#78a7ff", "#55dbbc")
        if dark else ("#f6f8fa", "#15191f", "#525e6f", "#dce2e9", "#185bec", "#00856b")
    )
    def x(t):
        return 92 + 840 * (t - START) / (END - START)

    def height(cm):
        return 200 - 6.6 * cm

    def force(n):
        return 446 - 29 * n

    t = [float(r["elapsed_ms"]) / 1000 for r in rows]
    cm = [float(r["cup_height_m"]) * 100 for r in rows]
    lift = next(i for i, row in enumerate(rows) if row["outcome"] == "lifted")
    peak = cm.index(max(cm))
    assert START <= t[lift] <= t[peak] <= END
    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1000 520" width="1000" height="520">',
        '<title>Cup height and wearable force during one GELLO trial</title>',
        f'<desc>From {START} to {END} seconds. The first lift flag occurs at {t[lift]:.3f} seconds. '
        f'Cup height peaks at {cm[peak]:.2f} cm. Both force estimates return close to zero after release.</desc>',
        f'<rect width="1000" height="520" rx="20" fill="{paper}"/>',
        '<g font-family="Inter, -apple-system, BlinkMacSystemFont, Helvetica, Arial, sans-serif">',
    ]

    def label(left, top, text, size=21, color=muted, weight=400, anchor="start"):
        svg.append(f'<text x="{left:.1f}" y="{top:.1f}" font-size="{size}" fill="{color}" '
                   f'font-weight="{weight}" text-anchor="{anchor}">{text}</text>')

    def line(x0, y0, x1, y1, color, width=1, dash="none"):
        svg.append(f'<path d="M{x0:.1f} {y0:.1f} L{x1:.1f} {y1:.1f}" fill="none" stroke="{color}" '
                   f'stroke-width="{width}" stroke-dasharray="{dash}" stroke-linecap="round"/>')

    def trace(values, y, color, width):
        points = " ".join(f"{x(s):.1f},{y(v):.1f}" for s, v in zip(t, values) if START <= s <= END)
        svg.append(f'<polyline fill="none" points="{points}" stroke="{color}" stroke-width="{width}" '
                   'stroke-linejoin="round" stroke-linecap="round"/>')

    label(42, 44, "Cup height", 26, ink, 600)
    label(205, 44, "cm", 21)
    label(42, 275, "Wearable force", 26, ink, 600)
    label(252, 275, "N", 21)
    for scale, ticks in [(height, (0, 10, 20)), (force, (0, 2, 4))]:
        for tick in ticks:
            y = scale(tick)
            label(69, y + 6, tick, anchor="end")
            line(x(START), y, x(END), y, grid, 1.3)
    for tick in (5, 7, 9, 11, 13, 15, 17):
        label(x(tick), 487, tick, anchor="middle")
    label(x(END), 487, "s", 21, anchor="end")
    for left, name, color in [(557, "Thumb", blue), (720, "Forefinger", teal)]:
        line(left, 268, left + 28, 268, color, 4)
        label(left + 40, 275, name, 22, ink, 500)
    trace(cm, height, ink, 3.4)
    for idx, msg in ((lift, f"Lift · {t[lift]:.2f} s"), (peak, f"Peak · {cm[peak]:.2f} cm")):
        xx, yy = x(t[idx]), height(cm[idx])
        label(xx, 44, msg, 22, ink, 500, "middle")
        line(xx, 56, xx, yy, muted, 1.3, "3 5")
        svg.append(f'<circle cx="{xx:.1f}" cy="{yy:.1f}" r="6" fill="{ink}" stroke="{paper}" stroke-width="2"/>')
    for finger, color in (("thumb", blue), ("forefinger", teal)):
        trace([float(r[finger + "_measured_n"]) for r in rows], force, color, 2.2)
    svg += ["</g>", "</svg>"]
    return "\n".join(svg) + "\n"


if __name__ == "__main__":
    with (HERE / "raw" / TRIAL / "samples.csv").open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    OUT.mkdir(parents=True, exist_ok=True)
    for theme in ("light", "dark"):
        (OUT / f"lift-{theme}.svg").write_text(render(rows, theme == "dark"), encoding="utf-8")
