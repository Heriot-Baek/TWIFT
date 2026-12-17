<p align="center">
<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/assets/cover-dark.png">
  <img alt="TWIFT — A Tendon-Driven Wearable Interface for Fingertip Pressure Feedback in Robot Teleoperation. A simulated Robotiq gripper lifts a paper cup." src="docs/assets/cover-light.png" width="100%">
</picture>
</p>

<p align="center">
  <a href="docs/simulation.md">Simulation</a> ·
  <a href="firmware/README.md">Wearable</a> ·
  <a href="experiments/README.md">Trials</a> ·
  <a href="experiments/paper.md">Report</a>
</p>

**How gently can a robot lift a paper cup?** Too little grip and it slips. Too much and it buckles.

TWIFT translates a robot’s grip into pressure on two fingertips. Guide a virtual UR5e with GELLO, then choose where the force comes from. MuJoCo calculates contact as the gripper closes. A physical TSF-85 lets you press the pads yourself.

On a mannequin hand, two servos tension separate cables for the thumb and forefinger. Every **20 ms**, the controller reads both fingertip sensors and adjusts the pull.

## Inside one lift

MuJoCo confirmed the lift at **9.52 s**, after the gripper held the cup at least 8 cm above the stand for half a second. Both fingertip forces peaked while the cup was still rising. The cup reached **17.58 cm** at 14.4 s.

<p align="center">
<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/assets/lift-dark.svg">
  <img alt="One recorded GELLO trial. The thumb and forefinger force estimates peak around 12.5 seconds. The cup reaches 17.58 cm at 14.4 seconds." src="docs/assets/lift-light.svg" width="100%">
</picture>
</p>

In [this trial](experiments/raw/20261217_225106_179970_mujoco/samples.csv), the controller divided each pad’s force by three and applied a separate limit to each finger. The [full recording](experiments/figures/tracking_20261217_225106_179970_mujoco.png) compares each target with the wearable’s sensor estimate.

Of [six preliminary recordings](experiments/results/attempts.csv), four passed the signal checks. Two had [out-of-range readings](experiments/diagnostics/session_qc.png). The [20-trial study](experiments/README.md#collect-a-trial-series) is still ahead.

## Try TWIFT

### Explore the recordings

With Python 3.10 or later, NumPy and Matplotlib, you can rebuild the [tables](experiments/results/) and [plots](experiments/figures/) without a robot or wearable.

```bash
git clone https://github.com/Heriot-Baek/TWIFT.git
cd TWIFT
python3 -B experiments/analyze.py
```

### Run the bench setup

Start with the [wiring and installation guide](firmware/README.md#set-up-a-new-computer). On a configured Linux desktop, run the panel from the project root.

```bash
python3 -u firmware/servo_panel.py
```

Open [Wearable Control](http://127.0.0.1:8765/), choose **TSF-85** or **MuJoCo**, and set **Feedback divisor** to **3**. With the input unloaded, select **Calibrate**. Then use **Start Control** and **Stop Control** to record a trial.

Choose **Exit** when finished, or run the command below from a second terminal. Keep the Uno connected until firmware restoration finishes.

```bash
python3 firmware/servo_panel.py --stop
```

[Simulation without hardware](docs/simulation.md#preview-the-scene) · [Restart the panel](firmware/README.md#shut-down-and-recover-the-uno) · [Original design notes](docs/TWIFT_HANDOFF.md)

---

**TWIFT** &nbsp; · &nbsp; ChungAng University &nbsp; · &nbsp; 2026<br>
[Cover render and model credits](docs/simulation.md#model-credits)
