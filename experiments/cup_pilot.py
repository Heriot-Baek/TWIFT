"""Scripted UR5e cup-lift pilot in MuJoCo, independent of human or hardware trials.

Each run starts from the normal cups reset and uses Jenga.step throughout. Only
the arm and gripper commands are scripted. No cup state, contact forces or task
thresholds are overridden. Record both summed normal pad forces at the 100 Hz
control rate, before any panel scaling or decimation to the 50 Hz stream.
"""

import csv
from pathlib import Path
import sys

import mujoco
import numpy as np
from scipy.optimize import least_squares

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

from jenga import CONTROL_PERIOD, Jenga
from paper_cups import PICKUP_XY, PLATFORM_TOP

DATASET = "scripted_mujoco_cup_pilot"
CLOSURES = (0.20, 0.25, 0.275, 0.30, 0.325, 0.35, 0.375, 0.40)


def waypoint(sim, height):
    """Solve the horizontal side grasp in scratch data and compensate gravity."""
    model = sim.model
    data = mujoco.MjData(model)
    data.qpos[:] = sim.data.qpos
    pinch = data.site("arm_grip_pinch")
    # The pinch site is 15 mm ahead of the middle of the open pads.
    position = [PICKUP_XY[0] + 0.015, PICKUP_XY[1], PLATFORM_TOP + height]
    orientation = [0, 0, 1, 0, -1, 0, 1, 0, 0]

    def residual(q):
        data.qpos[sim.qpos] = q
        mujoco.mj_forward(model, data)
        return np.r_[pinch.xpos - position, 0.1 * (pinch.xmat - orientation)]

    solution = least_squares(residual, sim.home)
    if not solution.success or np.linalg.norm(residual(solution.x)) > 1e-6:
        raise RuntimeError("Could not solve cup grasp waypoint")
    bias = data.qfrc_bias[model.jnt_dofadr[sim.joints]]
    command = solution.x + bias / model.actuator_gainprm[sim.arm, 0]
    if np.any(command < sim.limits[:, 0]) or np.any(command > sim.limits[:, 1]):
        raise RuntimeError("Cup waypoint outside arm actuator limits")
    return command


def ramp(t, start, duration):
    u = min(1., max(0., (t - start) / duration))
    return u * u * (3 - 2 * u)


def run_trial(sim, points, closure, early_release=False):
    above, grasp, raised = points
    sim.reset()
    release = 4.90 if early_release else 7.40
    terminal = None
    records = []
    run = dict(dataset=DATASET, mujoco_version=mujoco.__version__,
               profile="early_release" if early_release else "standard", closure_fraction=closure)
    for i in range(round(8.10 / CONTROL_PERIOD)):
        t = i * CONTROL_PERIOD
        command = (sim.home + (above - sim.home) * ramp(t, 0., 1.)
                   + (grasp - above) * ramp(t, 1.50, 1.)
                   + (raised - grasp) * (ramp(t, 3.85, 1.10) - ramp(t, 6., 0.95)))
        if sim.cups.outcome == "crushed":
            command = grasp
        sim.step(command, closure * (ramp(t, 2.75, 0.60) - ramp(t, release, 0.30)))
        elapsed = round(t + CONTROL_PERIOD, 6)
        outcome = sim.cups.outcome
        if terminal is None and outcome != "running":
            terminal = elapsed
            if outcome == "crushed":
                # Stop the approach and open the gripper after a failed trial.
                release = elapsed
        records.append(dict(
            **run, elapsed_s=elapsed, command_fraction=round(sim.data.ctrl[sim.fingers] / 255., 8),
            left_N=round(sim.forces[0], 9), right_N=round(sim.forces[1], 9),
            lift_m=round(sim.cups.height, 9),
            wall_inward_m=round(sim.data.qpos[sim.cups.wall_qpos].max(), 9),
            task_outcome=outcome,
        ))
        if outcome == "crushed" and elapsed >= release + 0.70:
            break

    summary = dict(**run, samples=len(records), period_s=CONTROL_PERIOD,
                   task_outcome=outcome, terminal_s=terminal, release_start_s=release)
    for name in ("left_N", "right_N", "lift_m", "wall_inward_m"):
        summary["peak_" + name] = max(row[name] for row in records)
    for name in ("left_N", "right_N"):
        summary["final_" + name] = records[-1][name]
    return records, summary


def main():
    sim = Jenga("cups")
    points = [waypoint(sim, z) for z in (0.187, 0.058, 0.168)]
    traces, results = [], []
    trials = [(c, False) for c in CLOSURES] + [(0.30, True)]
    for closure, early in trials:
        rows, summary = run_trial(sim, points, closure, early)
        traces.extend(rows)
        results.append(summary)
        print(f"{summary['profile']:13} {closure:5.1%}  {summary['task_outcome']:8}  "
              f"peak {summary['peak_left_N']:.3f} / {summary['peak_right_N']:.3f} N")
    output = HERE / "benchmarks"
    output.mkdir(exist_ok=True)
    for suffix, rows in (("traces", traces), ("summary", results)):
        with (output / f"cup_pilot_{suffix}.csv").open("w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=rows[0].keys(), lineterminator="\n")
            writer.writeheader()
            writer.writerows(rows)


if __name__ == "__main__":
    main()
