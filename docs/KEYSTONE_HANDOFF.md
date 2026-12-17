# Fingertip feedback · Early design notes

[Project overview](../README.md) · [Current Uno R3 wiring and firmware](../firmware/README.md) · [Experiment protocol](../experiments/README.md)

**Design record from December 9, 2026.** These notes capture the Week 15 presentation and the team's account of the prototype. The board on the original perfboard was a **Teensy 4.1**. The working system later moved to an **Arduino Uno R3**. Use the [firmware guide](../firmware/README.md) for today's pin assignments, supply voltages and operating procedure.

At the time of this handoff, the team had revised the CAD, reprinted and sanded the parts, and demonstrated a circuit simulation. Mounting the fingertip sensors, assembling the mechanism, connecting the physical TSF-85 and testing the force controller were still open tasks.

## What the wearer should feel

The design conveys contact at the robot gripper to the pads of the **right thumb and forefinger**. Each finger has its own cable and contact plate. Both plates should clear the skin when the gripper is open. Contact on one gripper finger should engage only its corresponding plate.

| Stage | Design intent for each finger |
| --- | --- |
| Input | Read the corresponding tactile pad on the Robotiq TSF-85. |
| Target | Convert the reading to a desired fingertip force. The conversion and upper limit were still open questions. |
| Actuation | A wrist-mounted servo winds a cable that turns a wheel and rotates the contact plate toward the fingertip. |
| Feedback | A sensor on the plate estimates the contact force. The controller adjusts cable tension using the difference between the target and the estimate. |
| Release | As the servo unwinds the cable, a torsion spring should return the plate to its open position. Spring return still needed a physical test. |

The mechanism represents **one contact force per fingertip**. Reproducing the full pressure map, shear forces or vibration was outside its scope. The wearable provided feedback to the operator. Gripper motion was a separate control task.

## Mechanical design

The Autodesk Fusion 360 model called for two wrist servos and one cable, wheel, contact plate and torsion spring per finger. The target travel of approximately **90°** referred to the fingertip mechanism. Servo shaft travel, pulse limits, the direction of opening and the first point of contact all needed separate measurements.

The first print had too little clearance between mating parts. The team revised the model, printed it again and sanded the contact surfaces. Friction, backlash and output force had yet to be quantified.

For the next CAD revision, the team planned to use the original model and printed parts as references.

- Measure the sensor, servo, shaft and spring before sizing recesses. Use the actual print tolerances and wheel radius.
- Keep the finger mounts compact and smooth. Center each sensing area under the load and check for clearance with the plate open.
- Route the sensor tail and cable clear of moving parts throughout the full travel.
- Fit one torsion spring per finger. The team preferred a small order of two to five springs. The two [candidate listings](#design-references) were still under review. Part number, winding direction, spring rate and installation were unconfirmed.

## Hardware at the time of the handoff

| Component | What the team had established | What still needed verification |
| --- | --- | --- |
| Teensy 4.1 | Mounted on perfboard. The team planned a new Arduino-compatible sketch. | Existing firmware and actual power path. |
| PCA9685 | The design used I²C from the Teensy and PWM to two servos. | I²C address and physical channel mapping. |
| Two numbered servos | One readable label identified a TowerPro MG92B. The cited specifications were 5.0–6.6 V, 22.8 × 12 × 31 mm and about 3.1 kgf·cm stall torque at 5 V. | Second servo model, pulse limits, direction and loaded current. Stall torque alone cannot establish a permissible fingertip load. |
| Two round film sensors | Photos appeared to show two overlapping sensors, one intended for each plate. A two-terminal force-sensitive resistor (FSR) was the working assumption. | Exact part, terminal count, resistance under load and mounted calibration. |
| BNO055 | The nine-axis orientation sensor was already soldered to the board. The team chose to leave it in place and omit initialization. | No software integration was planned. |
| Power and wiring | The team had breadboard rails, jumpers, perfboard and a multimeter. It proposed a regulated 5 V, 3 A supply for the servos. | Supply rating, polarity and any connection between the breadboard and VIN. |
| Robotiq TSF-85 | The tactile pads belonged to the robot gripper. The wearable had separate fingertip sensors. | Hardware and SDK versions, sample captures and the mapping from pad IDs to fingers. |

The team had seen the original motor circuit operate but had no copy of its Arduino sketch. A battery may previously have fed the breadboard. The wiring path was unknown. The Uno was still an alternative under consideration in December's initial design review.

## Historical Teensy wiring

This table records what the team inferred from presentation slides and photographs. No continuity or voltage measurements had verified the connections. **These are the old Teensy connections.** The current Uno build uses different logic levels and a different FSR circuit.

| Connection in the original design | Evidence from the review | Check proposed at the time |
| --- | --- | --- |
| Teensy 18 → PCA9685 SDA | Default I²C data pin. Both ends appeared purple. | Check continuity between pin 18 and SDA. |
| Teensy 19 → PCA9685 SCL | Default I²C clock pin. The Teensy end appeared white and the driver end gray. | Check pin 19 against SCL across any intermediate jumper. |
| Teensy 3.3 V → PCA9685 VCC | Proposed logic supply. The red wire at VCC appeared loose in an earlier photograph. | Trace the wire and verify the logic voltage. |
| Teensy GND ↔ PCA9685 GND | The driver ground wire also appeared purple. | Check ground continuity independently of wire color. |
| Teensy A0 (14) and A1 (15) | Candidate fingertip sensor inputs. | Check pin availability and record which finger uses each input. |
| PCA9685 OE | Appeared unconnected. | Verify the output-enable state. |
| PCA9685 green screw terminal | Yellow and orange wires ran toward the breadboard. The side V+ pin appeared unused. | Identify + and GND from the board markings and trace the breadboard connections. |
| PCA9685 servo outputs | The two plugs occupied adjacent channels. The simulation assigned CH0 to the forefinger and CH1 to the thumb. | Identify each physical channel separately with the cables detached. |

The proposed supply arrangement used USB for the Teensy, its 3.3 V rail for PCA9685 logic and the sensor dividers, and an external regulated 5 V supply at the driver's green servo terminal. Both supplies shared ground. The 3 A figure described the supply's current capacity. The team had yet to confirm that the existing circuit followed this layout.

The review called for documenting jumpers and solder joints before making changes. With USB, adapter and battery disconnected and residual voltage cleared, the team would trace the terminal polarity, common ground, VCC and V+ separation, and any servo supply connection to VIN. The proposed circuit kept motor +5 V away from Teensy 3.3 V, analog and I²C pins and the driver's 3.3 V logic supply. The stock Teensy 4.1 links VIN and USB power, so the plan avoided powering both at once.

## Proposed sensing and control

The team wanted independent closed-loop force control for each finger. A positive error would increase cable tension, a negative error would reduce it and loss of contact would return the plate to its open position.

**Robot input.** The TSF-85 fingertips for the Robotiq 2F-85 provide a 4 × 7 sensing array on each pad. The proposed path ran from the acquisition module over USB to the manufacturer's SDK on the PC. The PC would derive two targets and send them to the Teensy over serial. The message format was undecided.

**Units.** The review distinguished raw TSF counts, simulated pressure in kPa, wearable ADC counts and force in newtons. Converting a pressure map to force requires a calibrated pressure scale and effective area. Until the team could establish units and offsets for both fingers, it planned to report relative contact signals.

**Fingertip measurements.** For a two-terminal FSR, the proposed Teensy divider ran from 3.3 V through the FSR to A0 or A1, then through a fixed resistor to ground. The resistor value would depend on the measured resistance over the operating range. Each mounted sensor would need a zero point and calibration curve from known loads during both loading and unloading. Contact threshold, resolution, maximum measurable force and controller ceiling were separate quantities.

**Control and faults.** The plan was to keep per-finger settings for channel, direction, open and closed pulse widths, and calibration. It called for measuring the useful travel and confirming the controller timing, address, gains and load limits. A broken sensor lead can resemble an unloaded fingertip. The proposed controller would limit travel, monitor the response and stop pulling on stale commands, communication loss, sensor faults or excessive load. The team planned to verify release and manual disengagement on a fixture. Cutting servo power alone might leave the gears and cable under tension.

## Test sequence proposed in Week 15

1. Compare the original CAD, pin table and physical firmware with the Wokwi demonstration. The simulation showed separate inputs and servo motion. Its substitute board and wiring needed verification against the bench hardware.
2. Trace the unpowered board. With servo power disconnected, check the controller, I²C device and both raw fingertip readings.
3. With the cables detached, move one unloaded servo at a time and record its channel and direction. On a fixture, connect the cables and check the open position, first tension, friction and spring return.
4. Calibrate both mounted sensors with known loads. Use synthetic targets to test the thumb alone, forefinger alone, both together, release, disconnected sensors and communication loss. Record the physical TSF stream separately on the PC.
5. Apply the measured force and travel limits before connecting the live TSF stream. Log timestamps, targets, measured forces, servo commands and state for each channel. Evaluate steady-state error, peak excess, onset and release delays, and unintended response in the other finger.

These were planned tests at the time of the handoff. The [experiment guide](../experiments/README.md) describes the later protocol and analysis.

## Materials and documentation

The original handoff requested the Fusion 360 or STEP model, measured part dimensions, the Wokwi project previously named `fingertip-wokwi.zip` and sample TSF captures. Those materials were separate from these notes.

The team preferred pin-to-pin wiring instructions and short English summaries for weekly reports. It wanted existing solder joints preserved and the BNO055 left unused. The broader course included AI applications, but no model or training dataset had been selected for force control.

The first engineering review was to separate confirmed connections from assumptions, identify probe points for continuity checks and outline a two-sensor test with the motors disabled. The team could develop simulation, logging and acquisition code while awaiting measurements.

## Design references

- [PJRC Teensy 4.1 power and I/O](https://www.pjrc.com/store/teensy41.html) and [default I²C pins](https://www.pjrc.com/teensy/td_libs_Wire.html)
- [Adafruit PCA9685 pinout and VCC / V+ rails](https://learn.adafruit.com/16-channel-pwm-servo-driver/pinouts)
- [TowerPro MG92B specifications](https://towerpro.com.tw/product/mg92b/)
- [Robotiq TSF User Guide v2.2](https://blog.robotiq.com/hubfs/support-files/Tactile%20Sensors%20TSF_User%20Guide_V2.2.pdf) and [Robotiq SDK](https://github.com/robotiq/robotiq-sdk)
- [Adafruit FSR divider example](https://learn.adafruit.com/force-sensitive-resistor-fsr/using-an-fsr) and [candidate FSR UX 402 Short Solder Tabs, 34-00143](https://www.devicemart.co.kr/goods/view?no=14430751). The installed sensor model was unconfirmed.
- [Torsion spring candidate 1](https://www.aliexpress.com/item/1005012520544391.html) and [candidate 2](https://www.aliexpress.com/item/1005012550993269.html)
