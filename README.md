<p align="center">
  <a href="hardware/README.md"><img src="docs/assets/twift-wearable.png" width="100%" alt="TWIFT. Two wrist servos pull tendons to press sensor pads against the thumb and forefinger of a mannequin hand."></a>
</p>

<p align="center">
  <a href="hardware/README.md">CAD &amp; STL</a> ·
  <a href="https://github.com/Heriot-Baek/TWIFT/raw/refs/heads/main/docs/assets/twift-assembly-and-lift.mp4">Animation ↓ 49.5 s</a> ·
  <a href="https://github.com/Heriot-Baek/TWIFT/releases">Releases</a> ?
  <a href="firmware/README.md">Firmware</a> ·
  <a href="docs/simulation.md">Simulation</a> ·
  <a href="experiments/README.md">Trials</a> ·
  <a href="experiments/paper.md">Report</a> ·
  <a href="START_HERE.md">Research guide</a>
</p>

**TWIFT turns a robot’s grip into pressure on two fingertips.** A servo at the wrist winds a tendon for each finger. As the tendon tightens, a hinged pad presses against the thumb or forefinger. Every **20 ms**, the controller reads both fingertip sensors and adjusts each pull independently.

In the bench experiments, the wearable sat on a mannequin hand. The operator either pressed two physical TSF-85 pads by hand or used GELLO to guide a simulated UR5e as it gripped a paper cup in MuJoCo.

## From the wrist to the fingertips

<p align="center">
  <a href="docs/assets/finger-exploded.png"><img src="docs/assets/finger-exploded.png" width="38%" alt="Exploded view of the forefinger frame, rotating pressure pad and fasteners"></a>
  <a href="docs/assets/tendon-path.png"><img src="docs/assets/tendon-path.png" width="59%" alt="Cutaway showing where the tendon enters the finger module and wraps around the wheel"></a>
</p>

The [hardware guide](hardware/README.md) pairs each printed part with its role in the assembly. The [Fusion model](hardware/cad/TWIFT_12_Studio_Assembly.f3d) shows both fingers, the wrist electronics and the cable routes.

**[Download the assembly animation](https://github.com/Heriot-Baek/TWIFT/raw/refs/heads/main/docs/assets/twift-assembly-and-lift.mp4)** · MP4 · 1080p · 23.6 MB. The first 40 seconds show the wearable coming together. At 0:40 the camera pulls back to show GELLO and the UR5e lifting the cup. The trial results below come from separate recordings.

## At the controls

<p align="center">
  <a href="docs/assets/wearable-control.png"><img src="docs/assets/wearable-control.png" width="41%" alt="TWIFT control panel with live TSF-85 and wearable readings"></a>
  <a href="docs/assets/mujoco-viewer.png"><img src="docs/assets/mujoco-viewer.png" width="56%" alt="MuJoCo cup task with the arm overview and wrist camera side by side"></a>
</p>

The panel shows both fingertips at rest in **TSF-85** mode. The **MuJoCo** window keeps tracking GELLO in this mode. Its wrist camera shows the gap between the gripper pads. Select either original screenshot to see it at full size.

## Inside one lift

MuJoCo confirmed the lift at **9.52 s**, after the gripper held the cup at least 8 cm above the stand for half a second. Both fingertip forces peaked while the cup was still rising. The cup reached **17.58 cm** at 14.4 s.

<p align="center">
<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/assets/lift-dark.svg">
  <img alt="One recorded GELLO trial. The thumb and forefinger force estimates peak around 12.5 seconds. The cup reaches 17.58 cm at 14.4 seconds." src="docs/assets/lift-light.svg" width="100%">
</picture>
</p>

In [this trial](experiments/raw/20261217_225106_179970_mujoco/samples.csv), the controller divided each pad’s force by three and applied a separate limit to each finger. The [full recording](experiments/figures/tracking_20261217_225106_179970_mujoco.png) compares each target with the wearable’s sensor estimate.

## Across 39 recordings

Of [39 recordings](experiments/results/attempts.csv) from 17–18 December 2026, **20 passed the signal checks**. Ten used the physical TSF-85 pads and ten used simulated contact. In the ten retained cup attempts the gripper lifted seven cups, crushed two and left one attempt incomplete. Six lifts occurred within 30 seconds.

Nineteen recordings contained [out-of-range sensor values](experiments/results/recording_audit.csv). The analysis includes pilot runs and variable recording times. The [report](experiments/paper.md#recorded-trials) explains how these affect interpretation. [View the results figure](experiments/figures/recordings_overview.png) · [Reproduce the analysis](START_HERE.md)

## Try TWIFT

### Explore the recordings

With Python 3.10 or later and NumPy, you can verify the [tables](experiments/results/) without a robot or wearable. The [research guide](START_HERE.md) includes commands to regenerate the figures.

```bash
git clone https://github.com/Heriot-Baek/TWIFT.git
cd TWIFT
python3 -B experiments/verify_snapshot.py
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
[Wearable CAD and render credits](hardware/README.md#model-credits) · [Simulation credits](docs/simulation.md#model-credits)
