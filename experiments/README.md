[← TWIFT](../README.md) · [Technical report](paper.md) · [Trial ledger](results/attempts.csv)

# Force tracking experiments

One trial runs from **Start Control** to **Stop Control**. The Uno records both fingers every 20 ms. The TSF-85 task measures each finger’s response to manual pad presses. The MuJoCo task tests force tracking during a GELLO-operated cup lift.

**Archived dataset** · The [raw archive](raw/) contains 39 recordings from 17–18 December 2026. Ten of 22 MuJoCo attempts and ten of 17 TSF-85 attempts passed the technical checks. This exploratory set includes four accepted pilot runs from 17 December. The [timing audit](results/recording_audit.csv) and [report](paper.md#recorded-trials) describe departures from the protocol below. See the [research guide](../START_HERE.md) before drafting a manuscript.

## Inspect the recordings

From the project root, rebuild the tables and tracking figures with Python 3.10+, NumPy and Matplotlib. This step requires no hardware.

```bash
python3 -B experiments/analyze.py
python3 -B experiments/audit_recordings.py
python3 -B experiments/plot_recordings.py
```

The default selection covers every trial directory in `experiments/raw/`. Use `--first` and `--last` with full directory names to select an inclusive range in lexicographic order. For example, this selects the last two recordings from 17 December.

```bash
python3 -B experiments/analyze.py --no-figures \
  --first 20261217_225049_461394_tsf \
  --last 20261217_225106_179970_mujoco
```

Each analyzer run rewrites the three primary tables. After a subset analysis, rerun all three commands above to restore the complete results. The audit requires the full archive. `--no-figures` skips plotting. The analyzer leaves raw data and previously generated plots in place.

| Output | What to read |
| --- | --- |
| [attempts.csv](results/attempts.csv) | One row per recording, including exclusions, elapsed time, task outcome and peak cup height |
| [per_trial.csv](results/per_trial.csv) | One row per accepted attempt and finger, with tracking errors, delays, detection counts and saturation |
| [summary.csv](results/summary.csv) | Counts, means and sample standard deviations grouped by mode, task, divisor, ADC conversion, firmware hash and finger |
| [Tracking plots](figures/) | `tracking_<ID>.png` and `.pdf` compare each effective target with the signed wearable estimate when at least one finger can be scored |
| [Recording audit](results/recording_audit.csv) | Frame counts, time limits, channel-specific ADC issues, peak readings, terminal times and raw file SHA-256 hashes for all attempts |
| [Cup windows](results/cup_windows.csv) | Secondary comparisons of full-run tracking, the first 30 seconds and the period strictly before terminal status |
| [TSF phases](results/tsf_phases.csv) | Observed source forces within the seven intended cue windows, aligned to the first logged Uno sample |
| [Diagnostics](diagnostics/) | Two examples of excluded recordings from 17 December |
| [Overview](figures/recordings_overview.pdf) | Inclusion counts, cup outcomes and individual tracking errors |
| [Benchmarks](benchmarks/) | Idle stream captures, synthetic model comparisons and scripted simulation runs |

## Collect a trial series

This is the intended procedure. The archived recordings vary in length and input sequence. Technical acceptance is independent of adherence to these instructions.

Use one operator and one mannequin. Keep the wearable mount, cable tension, sensor positions, servo supply and feedback divisor fixed. Complete practice runs before the first study ID. Rest for one minute after each block of five trials. Between attempts, check that both fingers return close to zero.

1. Follow [project setup](../firmware/README.md#set-up-a-new-computer) and check the [hardware connections](../firmware/README.md). Stop control before changing the source. Select **TSF-85** or **MuJoCo** and set **Feedback divisor** to **3**.
2. Release the cables and remove external loads from the pads and cup. Press **Calibrate**. The servos move in sequence. Confirm that both contact positions were recorded. Recalibrate after changing modes, reconnecting hardware or remounting the wearable. Leave automatic contact updates enabled between trials.
3. Enable **Trial cues** before starting. The browser shows the current action and remaining time. The cues provide timing guidance only. The operator must press **Stop Control** at the end.
4. Record the first and last study IDs from **Recording** or **Last trial** below the graph. Note any changes in zero, sensor placement or cable mounting. Keep the page open throughout the attempt.
5. Use **Space** with the browser focused to toggle control. In the MuJoCo window, **Space** pauses or resumes GELLO tracking. Finish each trial with **Stop Control** and wait for the release acknowledgement.

### A · TSF-85 pad tracking

Run **10 trials of 17 seconds** each. Watch the dashed TSF Thumb and TSF Forefinger traces. Aim for **3 N per active pad** within a 2.7–3.3 N band. Keep trials with off-target presses. Scoring uses the command the Uno received, so hand pressure need not reproduce a perfect step.

| Elapsed time | Thumb | Forefinger |
| --- | --- | --- |
| 0–2 s | Released | Released |
| 2–5 s | 3 N | Released |
| 5–7 s | Released | Released |
| 7–10 s | Released | 3 N |
| 10–12 s | Released | Released |
| 12–15 s | 3 N | 3 N |
| 15–17 s | Released | Released |

Stop at 17 s. The single-pad phases let us measure force on the inactive finger. The two-pad phase tests simultaneous tracking.

### B · GELLO cup lift

Run **10 attempts of up to 30 seconds** each. Begin with the GELLO gripper open and the leader at the same starting pose.

1. Select **Start Control**. The panel requests a reset to the saved arm and cup positions. It waits for confirmation and fresh simulation data before recording. If the reset fails, control stays off.
2. Approach the cup, grasp it once and lift vertically. Keep the simulator running. Do not press **R** during a trial.
3. After a terminal result appears, allow about 0.5 s for the panel to receive it. Press **Stop Control** by 30 s even if the task remains undecided. Check `duration_ms` afterward.

| Outcome | Rule in the [cup model](../paper_cups.py) |
| --- | --- |
| `lifted` | For 0.5 s of simulation time, the cup base stays at least 8 cm above the stand, each pad exceeds 0.05 N and the cup's up axis has a dot product above 0.8 with world vertical. |
| `crushed` | Maximum inward wall displacement stays at or above 4 mm for 60 ms. |
| `dropped` | The base falls more than 25 mm below the stand, or it is less than 14 mm above the stand with an up-axis dot product below 0.55. |
| `incomplete` | The recording ends with no terminal result. The simulator still reports `running`. |

Count each technically valid cup attempt once, including missed grasps and failed lifts. The two finger rows share the same outcome. Keep failures in the success-rate denominator.

## Read the data

The [trial logger](../firmware/trial_log.py) writes `raw/<ID>/metadata.json` and `samples.csv`. Metadata includes timestamps, completion status, routing, calibration, force conversion, dropped rows and a SHA-256 digest of the controller header and sketch. The sample stream is independent of browser refresh.

### Time and channels

| Field | Meaning |
| --- | --- |
| `uno_ms`, `elapsed_ms` | Board clock in milliseconds and elapsed time from the first Uno sample, with 32-bit rollover handling |
| `host_ms` | Time from host recording start to receipt of the frame |
| `sim_time_s`, `cup_height_m` | Simulator clock and height above the stand, clamped to zero below the stand |
| `source_n`, `source_age_ms` | Latest source force available at frame receipt and its age on the host |
| `target_adc`, `target_n` | Target echoed by the Uno and its effective force after the deadband |
| `adc`, `measured_n` | Inverted ADC reading and signed force estimate relative to the unloaded baseline |
| `pwm`, `contact_pwm` | Servo position command and current estimate of first contact, both in PWM counts |
| `saturated` | The latest observed source force divided by the divisor exceeds the enabled channel's target limit |

The last five rows use the prefixes `thumb_` and `forefinger_`. Compute delay within the Uno clock. The host and simulation clocks have separate origins. The latest source at packet reception can differ from the input that generated the echoed target.

| Finger | TSF-85 | MuJoCo | Servo / ADC | Target cap |
| --- | --- | --- | --- | ---: |
| Thumb | Finger 0 | Left pad | CH1 / A1 | 129 counts ≈ 4.74 N |
| Forefinger | Finger 1 | Right pad | CH0 / A0 | 374 counts ≈ 13.75 N |

In metadata, `baseline_adc` follows pin order A0, A1. The `contact_pwm` array follows thumb, forefinger order.

### Force scale

The project assumes 800 counts above zero correspond to 3 kgf. One count therefore represents an estimated $k=3 \times 9.80665/800=0.0367749375$ N. The host divides source force by the feedback divisor, caps the result per finger and truncates to whole counts.

With a divisor of 3, a 3 N input requests 1 N. The Uno receives a target 27 counts above baseline, equivalent to approximately 0.993 N. Commands at most three counts above zero and the disabled code `1024` yield an effective target of zero. The live chart multiplies the wearable estimate by the divisor for visual alignment. The CSV and tracking figures use the unscaled wearable estimate.

### Checks and scoring

The [analyzer](analyze.py) distinguishes a technical exclusion from a task failure. It requires a completed, calibrated device recording with both contact positions, a valid ID and metadata, no dropped rows and at least five samples. Completion follows the normal stop and release acknowledgement. The analyzer checks row counts, signal ranges, target conversion where available, and 15–35 ms spacing between Uno samples. Accepted ADC readings span 3–1023 and PWM commands span 205–410. A supplied source sample must be younger than 450 ms when its age is recorded. Simulation attempts must start in `running` and retain a consistent timeline and outcome. Report exclusions and their reasons.

- **Tracking** uses samples with an effective target of at least four counts. A finger needs five active samples for tracking scores. A technically valid cup attempt remains in the task count even if neither finger qualifies.
- **Error** is measured force minus effective target on the same Uno tick. Report mean absolute error, root mean square error and the largest positive error, floored at zero. This last metric also captures excess during a falling target.
- **Saturation** is the percentage of active samples with an observed source that exceeded the channel's target limit after division.
- **Onset and release** use the four-count threshold for both target and measurement. Both must match the previous state for the two samples before a target transition. The new target phase must last at least two samples. Measure to the first of two consecutive samples in the new measured state during that phase. Report eligible and detected event counts. Leave missing delays blank.
- **Inactive force** uses TSF-85 phases when only the other target is active. Drop the first 300 ms of each such phase and average the absolute force over the remaining samples. Require at least five retained samples.
- **Aggregation** gives each trial equal weight. Report the contributing trial count for each metric and the sample standard deviation where at least two values exist. Check adherence to the timing and input instructions separately from the automated filters.

## Reproduce the supporting evidence

The saved analysis used NumPy 2.2.6 and Matplotlib 3.10.5. The model comparison needs a C++17 compiler (`g++`). The headless simulation uses Docker and the local `gello-jenga:local` image built with `./run.sh build`. The [firmware setup](../firmware/README.md) covers the Robotiq SDK and serial dependencies for the tests.

| Run from the repository root | Purpose |
| --- | --- |
| `python3 -B -m unittest discover -s firmware/tests` | Test firmware interfaces and control logic |
| `python3 -B -m unittest discover -s experiments` | Check the analysis rules |
| `python3 -B experiments/benchmark.py` | Compare controllers in the delayed-spring model |
| `./experiments/reproduce.sh` | Render cup and Jenga views, run the scripted cup pilot and plot its results |
| `python3 -B experiments/profile_panel.py` | Repeat the synthetic JSON timing test and replace `benchmarks/panel_cost.csv` with local timings |
| `python3 -B experiments/plot_lift.py` | Render the light and dark README charts for the December 17 cup lift |
| `python3 -B experiments/system_figure.py` | Redraw the signal path |
| `python3 -B experiments/plot_stream.py` | Plot the archived idle stream captures |
| `python3 -B experiments/diagnostics/session_qc.py` | Rebuild the diagnostic tables and figure for two excluded pilot recordings |

For a **live idle check**, connect the panel, select one source and leave calibration and control off for at least 12 s. In another terminal run `python3 -B experiments/preflight.py`. It reads the panel without commanding the motors and writes a new `benchmarks/check_<timestamp>_<mode>/` directory. The Uno reports at about 12.5 Hz when idle and 50 Hz under control. Before TSF calibration, use `input_preview_n` only to check stream timing.
