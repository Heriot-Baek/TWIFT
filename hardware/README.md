# TWIFT hardware

[Project](../README.md) · [Wiring and firmware](../firmware/README.md) · [Simulation](../docs/simulation.md) · [Trial protocol](../experiments/README.md)

## Assembly animation

[![TWIFT worn by the GELLO operator, with a UR5e lifting the paper cup above a box](../docs/assets/twift-cup-lift.png)](https://github.com/Heriot-Baek/TWIFT/raw/refs/heads/main/docs/assets/twift-assembly-and-lift.mp4)

[Download the MP4](https://github.com/Heriot-Baek/TWIFT/raw/refs/heads/main/docs/assets/twift-assembly-and-lift.mp4) · [Open the local copy](../docs/assets/twift-assembly-and-lift.mp4) · [View the 4K still](../docs/assets/twift-cup-lift.png)

| Time | What to look for |
| --- | --- |
| 0:00 | The wrist electronics, two servos and spools come together. |
| 0:13 | One fingertip module shows how the fixed frame and pressure wheel fit together. |
| 0:22 | Both fingertip modules and the wrist assembly meet the mannequin hand. |
| 0:26 | The wiring and tendon guides connect the hand to the wrist. |
| 0:40 | The view widens to the operator, GELLO, the laptop and the UR5e. |
| 0:47 | The gripper lifts the paper cup clear of the box. |

This is a CAD animation. The [experimental recordings](../experiments/README.md) use a physical wearable on a mannequin and either manually pressed TSF-85 pads or contact forces from MuJoCo.

## Print the wearable

Use millimetres and 100% scale. The two fingers share the same frame and pressure wheel. Print **six parts from four files**, plus one guide stop if needed.

| STL | Quantity | Function |
| --- | ---: | --- |
| [Fixed frame](stl/01_Finger_Fixed_Frame_4mm.stl) | 2 | Holds the fingertip module and supports the 4 mm pivot. |
| [Pressure wheel](stl/02_Finger_Pressure_Wheel_4mm.stl) | 2 | Rotates about the 4 mm hole to press the sensor pad toward the finger. |
| [Forefinger spool](stl/05_Index_Cord_Spool.stl) | 1 | Winds the forefinger tendon at the wrist. |
| [Thumb spool](stl/06_Thumb_Cord_Spool.stl) | 1 | Winds the thumb tendon independently. |
| [Guide stop](stl/Guide_Stop.stl) | 1 optional | Holds both flexible guides at the breadboard edge. |

Both spools are 20 mm in diameter and 6 mm wide. Check that each wheel rotates freely in its frame before attaching the tendon. The mannequin and stand are display pieces.

## Follow the tendon

[![Exploded forefinger module](../docs/assets/finger-exploded.png)](../docs/assets/finger-exploded.png)

The fixed frame stays on the fingertip. A short cable connects the pressure sensor to a connector secured on the frame. The black elastic loop returns the moving pad as the servo releases tension.

[![Tendon route through the side guide and around the rotating pad](../docs/assets/tendon-path.png)](../docs/assets/tendon-path.png)

The tendon leaves the wheel through the side tube. A flexible conduit guides it back to the wrist, where the corresponding servo pulls it onto a spool.

## Wrist assembly

<p align="center">
  <a href="../docs/assets/wrist-exploded.png"><img width="60%" src="../docs/assets/wrist-exploded.png" alt="Exploded view of the wrist servos, electronics, breadboard and straps"></a>
</p>

The prototype uses an 830-point breadboard (about 165 × 55 mm) as the wrist mount. Pink paper tape covers the unused holes under the servos. Hot glue secures the servos, Arduino Uno R3 and PCA9685 driver. The driver sits above the Uno. Hook-and-loop straps wrap under the board. This build needs no printed wrist housing.

See the [bench setup](../firmware/README.md) for the electrical connections and control software.

## Fusion files

| File | Use |
| --- | --- |
| [Wearable assembly](cad/TWIFT_12_Studio_Assembly.f3d) | Open the hand, fingertip mechanisms, wrist electronics and cable routing together in Autodesk Fusion. |
| [Joint reference](cad/TWIFT_24_Joints.csv) | Inspect the six GELLO channel assignments, offsets and UR5e home angles used in the system model. The column headings are in Korean. |

For the complete workstation and full-resolution video, look for `TWIFT_24_Teleoperation.f3d` and `TWIFT_27_Assembly_and_Teleoperation_4K60.mp4` under [GitHub Releases](https://github.com/Heriot-Baek/TWIFT/releases). These large files are distributed separately from the Git checkout.

The joint table records one setup. Use the [calibration instructions](../docs/simulation.md) for another arm. The full system CAD shows the cup at rest on the box. The animation shows the subsequent grasp and lift.

## Model credits

The cover is an AI-assisted edit of the [original TWIFT Fusion render](../docs/assets/twift-wearable.png). Use the [wearable assembly](cad/TWIFT_12_Studio_Assembly.f3d) for mechanical details. The display hand is adapted from *Jewelry + key organizer hand with tray*. The display base, wearable modules and routing reflect the TWIFT prototype.

| Model in the system scene | Source records |
| --- | --- |
| UR5e | [Universal Robots ROS 2 description](sources/UR5e/SOURCE.txt) · [License](sources/UR5e/LICENSE) |
| Robotiq 2F-85 | [MuJoCo Menagerie](sources/2F85/SOURCE.txt) · [License](sources/2F85/LICENSE) |
| GELLO | [GELLO mechanical design](sources/GELLO/SOURCE.txt) · [License](sources/GELLO/LICENSE) |
| DYNAMIXEL XL330 | [ROBOTIS model references](sources/ROBOTIS_XL330.txt) |
| Joint mapping and laptop display | [TWIFT source revision](sources/TWIFT.txt) |

The [simulation credits](../docs/simulation.md#model-credits) document the geometry used for the MuJoCo trials.
