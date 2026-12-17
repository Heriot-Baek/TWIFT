# Wearable firmware and bench setup

[Project overview](../README.md) · [Experiment protocol](../experiments/README.md) · [Original design notes](../docs/KEYSTONE_HANDOFF.md)

The wearable uses an **Arduino Uno R3** and a **PCA9685** servo driver. The Uno measures force at each fingertip and adjusts the two servos independently. The host supplies targets from either the physical TSF-85 pads or the simulated gripper. Use the [setup instructions](#set-up-a-new-computer) before running the panel on a new computer.

## Run a trial

From a terminal on the Linux desktop, start the panel and open [Wearable Control](http://127.0.0.1:8765/).

```bash
cd ~/Keystone
python3 -u firmware/servo_panel.py
```

1. Keep the Uno connected over USB. Wait for the panel to back up the existing sketch, upload the control firmware and show both wearable readings. Running the command a second time reports the existing panel address and mode.
2. Choose **TSF-85** or **MuJoCo**. The default is TSF-85. GELLO can move the simulated arm in either mode. In TSF-85 mode, only the physical pads supply the force targets. Selecting MuJoCo closes the TSF-85 reader.
3. Set **Feedback divisor** to **3** for the experiment. The browser remembers the previous value and defaults to 1 on a fresh profile.
4. Mount the wearable on the mannequin and leave the input pads unloaded. Select **Calibrate**. The servos move one at a time. Wait for confirmation that both contact positions were recorded. In TSF-85 mode, check that both source channels respond to a light press, then release them before recording.
5. Select **Start Control**. In MuJoCo mode the panel resets the scene and waits for fresh force data before recording. In TSF-85 mode it leaves the scene alone.
6. Select **Stop Control** to finish the trial. Both servos receive PWM 205. After about 600 ms the Uno disables PWM and acknowledges release. The acknowledgement confirms the commands. The system has no independent measurement of shaft angle or cable tension.

With the browser focused, **Space** toggles control and recording. In the MuJoCo window, **Space** pauses or resumes GELLO tracking. Stop control before switching sources. After a USB reconnect, select **Reconnect**, wait for data and calibrate again.

The manual buttons show the **next** command. **Push** winds the cable toward PWM 410. **Release** returns to PWM 205. Manual commands disable output after about 600 ms. These values are PCA9685 pulse counts at 50 Hz.

## Shut down and recover the Uno

Use **Stop Control** followed by **Exit**. Closing the browser tab can leave the server running. To end the session from a second terminal, run the following command from the project root.

```bash
python3 firmware/servo_panel.py --stop
```

If control is active, `--stop` requests release and checks the response for both channels. It then requests **Exit** and waits for the server port to close. Use the original `--port` value if you changed it. If calibration, reconnection or release is in progress, let it finish and retry. To restart only after a successful shutdown, use the following command.

```bash
python3 firmware/servo_panel.py --stop && python3 -u firmware/servo_panel.py
```

**Keep USB connected until the original Uno program has been restored and verified.** Interrupting the server with Ctrl+C initiates shutdown. Ending the session during control without the normal release sequence can mark the trial as interrupted.

The panel runs [servo_check.sh](servo_check.sh) with `--panel`. The script builds the sketch, saves the original flash under `firmware/backups/uno-servo-panel-XXXXXXXX/` and verifies the 32,768-byte image before uploading. On exit it rewrites the original 32,256-byte application region and verifies the full flash image. The serial link runs at 115200 baud.

If restoration fails, close the panel and disconnect servo power. Keep the Uno on USB. Replace the placeholder below with the **exact backup directory printed for that session**.

```bash
./firmware/servo_check.sh --restore-panel firmware/backups/uno-servo-panel-XXXXXXXX
```

## Wiring and channel order

| Panel | PCA9685 | Uno sensor | TSF-85 | MuJoCo | Target ceiling above baseline |
| --- | --- | --- | --- | --- | --- |
| Thumb · Motor 2 | CH1 | A1 | Finger 0 | Left pad | 129 counts ≈ 4.74 N |
| Forefinger · Motor 1 | CH0 | A0 | Finger 1 | Right pad | 374 counts ≈ 13.75 N |

- Connect Uno **A4 → SDA**, **A5 → SCL**, **5V → VCC** and **GND → GND** on the driver. The PCA9685 address is `0x40`.
- Connect the separate 5 V servo supply to the driver's **V+** and **GND** terminals. The two supplies share ground. Keep their positive rails separate.
- Connect each force-sensitive resistor (FSR) between its analog input and ground. The Uno enables internal pull-ups. After switching inputs, it discards the first conversion and records `1023 - analogRead(pin)` so the logged value rises with load.

The December 15 mounted tests used the opposite finger labels in the local `firmware/logs/pressure-*.csv` files. The table follows the **pin numbers** from those tests. The observed maxima set software limits on the requested force. They do not establish sensor capacity or permissible loads for a person.

## Calibration and control

The [Uno sketch](uno_servo_check/uno_servo_check.ino) reads both sensors before updating either motor. It samples every 20 ms during tracking and reports idle readings every 80 ms. It writes only the channels that need a new command.

**Wearable calibration.** Starting with CH0, the Uno releases the cable, waits 600 ms and averages ten readings for the baseline. It advances by two PWM counts every 60 ms until two consecutive readings reach at least eight ADC counts above baseline. It records the contact position, releases the cable and repeats for CH1. The [controller](uno_servo_check/force_follow.h) updates each contact estimate on subsequent touches. It uses recent PWM commands and the measured rise in force to adjust approach speed and damping.

**TSF-85 calibration.** The [reader](tsf_stream.py) uses the static 4 × 7 array on each pad. During the 1.2 s zeroing window, the [panel](servo_panel.py) averages each sensing element separately. It sums positive deviations from those baselines, subtracts 1.5 times the largest unloaded sum and clips the result at zero. The conversion uses 0.011 N per count, the typical sensitivity for an evenly loaded pad in [Robotiq's TSF User Guide v2.2, Table 5](https://blog.robotiq.com/hubfs/support-files/Tactile%20Sensors%20TSF_User%20Guide_V2.2.pdf#page=12).

**Force estimates.** The project assumes a linear wearable scale of 800 ADC counts per 3 kgf, or about 0.036775 N per count. The panel divides source force by the feedback divisor, applies the channel ceiling and converts to integer ADC counts. The Uno treats targets up to three counts above baseline as zero. The graph multiplies the wearable estimate by the divisor. [Recorded measurements](trial_log.py) retain the signed, zeroed estimate before this display scaling. Both force scales need independent reference loads for absolute validation.

**Timing and faults.** The host skips repeated calculations for unchanged inputs and refreshes unchanged targets every 100 ms. It stops tracking when a required source or wearable reading is at least 450 ms old. The Uno stops after 750 ms without a new target, a driver write failure or 12 consecutive readings below three counts on an enabled channel. The [offline analysis](../experiments/analyze.py) excludes a recording even if only one ADC sample falls below three. After a fault, check the recorded status and actual cable release separately.

The [trial logger](trial_log.py) writes the Uno timestamp, effective target, measured ADC, PWM and contact position from the same frame on a separate thread. Each trial has a folder under `experiments/raw/`. See the [experiment protocol](../experiments/README.md) for units and analysis criteria.

## Set up a new computer

The lab machine uses Linux, a local X11 session with `xauth`, Docker, Python 3.10 or later, Arduino CLI 1.6.0, the Arduino AVR core 1.8.8 and avrdude 8.0.0-arduino1. The repository excludes the local `.toolchain/` directory, session backups, build products and device-specific `config/leader.json`.

On a fresh clone, place the Arduino CLI executable at `.toolchain/bin/arduino-cli`. From the project root, install the pinned core, Robotiq SDK and pyserial. Skip the installation on an already configured lab machine.

```bash
cd ~/Keystone
export ARDUINO_DIRECTORIES_DATA="$PWD/.toolchain/data"
export ARDUINO_DIRECTORIES_DOWNLOADS="$PWD/.toolchain/downloads"
export ARDUINO_DIRECTORIES_USER="$PWD/.toolchain/user"
.toolchain/bin/arduino-cli core update-index
.toolchain/bin/arduino-cli core install arduino:avr@1.8.8
git clone https://github.com/robotiq/robotiq-sdk.git .toolchain/robotiq-sdk
git -C .toolchain/robotiq-sdk checkout 35e9356acea2f06330026bc7a1c5bffee3f7609c
python3 -m pip install --target .toolchain/tsf-python pyserial==3.5
docker pull baewooyeol/gello:latest
./run.sh build
```

The Uno wrapper expects avrdude under `.toolchain/data/packages/arduino/tools/avrdude/8.0.0-arduino1/`. The TSF reader mounts the SDK's `tsf/sensor_quickstart/` and `.toolchain/tsf-python/` into Docker. Both helpers use the local `baewooyeol/gello:latest` image with automatic pulls disabled. The simulator uses the separate `gello-jenga:local` image built by [run.sh](../run.sh).

Check `/dev/serial/by-id/` on the new host. Match the Uno path in [servo_check.sh](servo_check.sh) and [servo_panel.py](servo_panel.py), and the GELLO path in [run.sh](../run.sh), the panel and the leader calibration. For another TSF hub, pass `--tsf-port /dev/serial/by-id/DEVICE` at startup. For the original GELLO only, check the USB path in the [calibration example](../config/leader.example.json) and copy it with `cp -n config/leader.example.json config/leader.json`. Use the matching calibration for a different leader.

## Check the build without opening USB devices

The benchmark compiles the current controller and [historical baseline](tests/legacy.h) with a C++17 compiler. It uses a simulated load. See the [experiment dependencies](../experiments/README.md) for plotting and analysis.

```bash
cd ~/Keystone
./firmware/build.sh uno-servo
python3 -B -m unittest discover -s firmware/tests
python3 -B experiments/benchmark.py
```
