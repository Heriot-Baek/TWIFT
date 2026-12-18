[← TWIFT](../README.md) · [Wearable setup](../firmware/README.md) · [Experiment protocol](../experiments/README.md)

# A cup and a tower

The same UR5e and Robotiq 2F-85 face two different challenges. The paper cup rewards a light grip. The tower rewards a straight pull. GELLO drives the simulated arm in both scenes. The container runs without network access and sends no commands to a physical UR robot.

## Preview the scene

On Linux, use Docker with access to the GELLO base image. The graphical viewer also requires a local X11 session and `xauth`. From the repository root, build the simulator and open the cup scene without USB devices.

```bash
docker pull baewooyeol/gello:latest
./run.sh build
./run.sh --task cups --demo
```

The [Dockerfile](../Dockerfile) pins its base image by digest. Rebuild after changing the simulation or its models. The demo holds the starting pose. For a quick check without a display, run `./run.sh --task cups --demo --headless --steps 100`. To replay the scripted grasps and render both scenes, run [the reproduction script](../experiments/reproduce.sh) with the [analysis dependencies](../experiments/README.md#reproduce-the-supporting-evidence) installed.

## Lift a paper cup

<p>
  <img src="../experiments/figures/cups_overview.png" alt="UR5e, gripper and paper cup at reset" width="49%">
  <img src="../experiments/figures/cups_wrist.png" alt="The cup seen from the wrist camera at reset" width="49%">
</p>

Approach the cup from the side. Close the gripper just enough to hold both walls and raise the cup at least **8 cm**. Keep it upright and in contact with both pads for **0.5 s**. Twelve spring-loaded panels let the [cup model](../paper_cups.py) deform under pressure. A sustained 4 mm indentation for 60 ms counts as a crush.

**With GELLO** &nbsp; `./run.sh --task cups`<br>
**With the wearable** &nbsp; `python3 -u firmware/servo_panel.py`

In the panel, select **MuJoCo** for simulated contact forces. **Start Control** resets the virtual arm, opens the gripper and restores the cup before recording begins. If the cup falls, finish the trial with **Stop Control** and start a new one.

## Pull a block

<p>
  <img src="../experiments/figures/jenga_overview.png" alt="UR5e facing a twelve-layer tower" width="49%">
  <img src="../experiments/figures/jenga_wrist.png" alt="Green target block from the wrist camera" width="49%">
</p>

Grip the protruding green block and pull it lengthwise out of the twelve-layer tower. Hold it clear with both gripper pads for **0.5 s** while the other blocks stay within 3.5 cm of their starting positions. The tower was placed using an offset of +15 cm in world X and −15 cm in world Z from the recorded tool center point.

**With GELLO** &nbsp; `./run.sh --task jenga`<br>
**With the wearable** &nbsp; `TWIFT_MUJOCO_TASK=jenga python3 -u firmware/servo_panel.py`

## Controls

The viewer renders the overview and wrist camera on the same physics step. Mouse controls apply to the overview on the left.

| Focus | Input | Action |
| --- | --- | --- |
| Browser panel | <kbd>Space</kbd> | Start or stop control and recording |
| Viewer | <kbd>Space</kbd> | Pause or resume GELLO tracking |
| Viewer | <kbd>R</kbd> | Reset the scene at the current arm pose between trials |
| Viewer | <kbd>J</kbd> | Print joint angles and the offset from the gripper to the object |
| Overview | Left drag / right drag / scroll | Orbit / pan / zoom |
| Viewer | <kbd>Esc</kbd> | Close the simulation window |

Use one launcher at a time. The standalone viewer and the panel share the same GELLO device and Docker container name. [Stop the panel](../firmware/README.md#shut-down-and-recover-the-uno) before starting the standalone viewer.

## Leader calibration

For the original GELLO, verify the USB path in [the setup guide](../firmware/README.md#set-up-a-new-computer) before copying the [example calibration](../config/leader.example.json). A different arm needs its own calibration. The [wrist mapping](../jenga.py) routes GELLO channel 6 to wrist 2 and reverses channel 5 for wrist 3. The base offset is −45° and the wrist 1 offset is −90°.

## Model credits

The UR5e and 2F-85 models come from [MuJoCo Menagerie at revision 526cc49](https://github.com/google-deepmind/mujoco_menagerie/tree/526cc497b73413ecd990200b926be9357c6e6b26). See the [UR5e license](../models/ur5e/LICENSE) and [2F-85 license](../models/2f85/LICENSE).

The [light](assets/cover-light.png) and [dark](assets/cover-dark.png) cup illustrations use the geometry of the [scripted cup lift](../experiments/cup_pilot.py) at 30% closure and 5.49 seconds. The studio lighting and blue cup are specific to the illustrations. The [force chart](../experiments/plot_lift.py) comes from a separate [GELLO-operated recording](../experiments/raw/20261217_225106_179970_mujoco/).

The [wearable cover and assembly animation](../hardware/README.md#model-credits) use the Fusion assembly. Its robot models have separate source records.
