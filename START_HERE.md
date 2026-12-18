# TWIFT · Research guide

**A Tendon-Driven Wearable Interface for Fingertip Pressure Feedback in Robot Teleoperation**

[Project](README.md) · [CAD and printing](hardware/README.md) · [Engineering report](experiments/paper.md) · [Protocol](experiments/README.md) · [Overview figure](experiments/figures/recordings_overview.pdf) · [References](experiments/references.bib)

## What the evidence supports

The question is how closely two tendon-driven pads on a mannequin follow the thumb and forefinger commands. The wearable and its two force-sensitive resistors are physical in both modes. The operator either presses real TSF-85 pads or guides a simulated UR5e and 2F-85 with GELLO to lift a simulated cup. The two inputs differ in both task and stimulus. Compare their tracking descriptively.

| 17–18 December 2026, Korea time | Recordings | Retained | Excluded | Retained frames |
| --- | ---: | ---: | ---: | ---: |
| MuJoCo cup lift | 22 | 10 | 12 | 17,919 |
| TSF-85 manual input | 17 | 10 | 7 | 19,271 |
| Total | 39 | 20 | 19 | 37,190 |

All 39 directories contain a completed recording. The 20 retained recordings include four pilots from 17 December. Each contributes two paired traces. Recording times and inputs varied. Describe the results as an **exploratory bench evaluation**.

## Prompt for a research assistant

> Read this guide and the engineering report first. Inspect the CSVs and analysis code before drafting. If Python is available, run the offline verification below and report any discrepancies. If you cannot execute code, say what you inspected and which checks remain unverified.
>
> Draft a concise English robotics paper with an abstract, motivation, related work, apparatus and controller, experiment design, analysis, results, limitations and conclusion. Explain how contact calibration, tendon approach, adaptive damping and target clipping interact. Separate measured results from proposed work. Use one row per recording for counts and paired finger observations for tracking. For each reported estimate give units, the number of contributing trials, the analysis window and the source file. Include a selection table, a force error table, the cup outcomes and a timing sensitivity check. Explain the alternative interpretations of excluded data and missing events. Supply proposed captions, a claim-to-source table and the questions the authors must resolve before submission.
>
> Use the actual data even when it differs from the intended procedure. Never fill missing values with zeros, suppress exclusions, infer human benefit, or invent participants, authors, statistics, references or equipment specifications. Keep unresolved details in an author checklist. Use the included BibTeX as a starting point and independently verify each new citation. Work offline on files only. No hardware, browser panel, Docker, network or firmware installation is required to check the data.

## Verify the archive

From the extracted project root, run the commands below. The recorded analysis environment used Python 3.10.12, NumPy 2.2.6 and Matplotlib 3.10.5. The verification script needs only Python and NumPy. Install the pinned packages in a separate environment if needed.

```bash
python3 -m pip install -r experiments/analysis-requirements.txt
python3 -B experiments/verify_snapshot.py
```

The script checks SHA-256 hashes for 78 raw files and the two concatenated controller sources. It rebuilds all six analysis tables in a temporary directory and compares each byte with the archived version. Expect 71,636 paired frames, 20/39 retained runs and 40 scored traces. The [firmware hash function](firmware/trial_log.py) covers the controller header and sketch. The host commit and compiled firmware were not logged per trial. Use the included host code to understand the design, with that limitation in mind.

To rebuild the full set of tables and plots in a **working copy**, run the commands below. They overwrite generated outputs. Keep the original ZIP unchanged.

```bash
python3 -B experiments/analyze.py
python3 -B experiments/audit_recordings.py
python3 -B experiments/plot_recordings.py
```

## Evidence map

| Question | Start here | How to use it |
| --- | --- | --- |
| Which attempts count? | [attempts.csv](experiments/results/attempts.csv) | One row per recording. An empty exclusion field means technical acceptance. A failed grasp can still pass. |
| Which channels failed and when did the cup result occur? | [recording_audit.csv](experiments/results/recording_audit.csv) | All 39 attempts, both ADC channels, recorded duration, first task flag in Uno time, first simulator time and input hashes. The primary analyzer records only the first reason it encounters. |
| How well did each finger track? | [per_trial.csv](experiments/results/per_trial.csv) | Join on `trial_id`. Each accepted trial has one row for each finger. Count the shared cup outcome once. |
| What are the report values? | [summary.csv](experiments/results/summary.csv) | Four rows, grouped by mode and finger for this configuration. For each metric use its own n, mean and sample SD. Event counts are totals. |
| Does the scoring interval matter? | [cup_windows.csv](experiments/results/cup_windows.csv) | Ten accepted cups × two fingers × three overlapping windows. Compare full record, elapsed time ≤30 s and samples strictly before the first terminal flag. Never stack these as separate trials. |
| Did the pads follow the intended cues? | [tsf_phases.csv](experiments/results/tsf_phases.csv) | Ten accepted runs × seven planned intervals × two fingers. Windows start at the first Uno sample and exclude their right endpoint. Observed active-pad samples in 2.7–3.3 N determine the in-band percentage. Empty cells mean unavailable or inapplicable. |
| How were values recorded? | [Raw files](experiments/raw/) · [Columns](experiments/README.md#read-the-data) · [Logger](firmware/trial_log.py) | Each directory pairs metadata.json with samples.csv. Keep the original ADC readings and the sign of baseline-corrected force. |
| How are scores computed? | [Primary analysis](experiments/analyze.py) · [Secondary audit](experiments/audit_recordings.py) | Keep full-record outcomes and metrics separate from the post hoc timing checks. |
| Which hardware and control law? | [Bench setup](firmware/README.md) · [Sketch](firmware/uno_servo_check/uno_servo_check.ino) · [Controller](firmware/uno_servo_check/force_follow.h) · [Host](firmware/servo_panel.py) | Arduino Uno R3, PCA9685, two servos and two FSRs. The earlier [design notes](docs/TWIFT_HANDOFF.md) describe a prototype that used a different board. |
| Which settings and geometry? | [Setup readings](experiments/calibration/README.md) · [GELLO mapping](docs/simulation.md) · [Cup model](paper_cups.py) · [Arm and contacts](jenga.py) | Use the per-trial metadata for the recorded baseline and channels. The included leader example is specific to the original device. |
| What belongs outside the sample size? | [Benchmarks](experiments/benchmarks/) · [Diagnostic examples](experiments/diagnostics/) | Synthetic controller tests, scripted grasps, stream captures, setup checks and two reanalysed pilot exclusions contribute no additional device trials. |

## Interpretation checklist

1. **Selection.** The quality rule rejects an entire recording for one ADC sample outside 3–1023. Of 19 exclusions, 14 affected the forefinger alone, one the thumb alone and four both. Keep all raw files. Do not silently change this rule. Report the four included pilot recordings explicitly. Using only 18 December leaves eight retained runs per mode.
2. **Force.** Thumb maps to CH1/A1 and forefinger to CH0/A0. A source value in N is divided by 3, capped, quantized and subject to a deadband. Use `*_target_n` versus `*_measured_n`. The interface scales the latter by three for display. The plotted 14.22 N and 41.25 N labels are display limits. The underlying requested increments are capped at 129 and 374 counts. An estimated measurement can exceed a command cap.
3. **Calibration.** The FSR conversion assumes 800 counts per 3 kgf. The TSF conversion uses the typical 0.011 N/count for even pad loading from [Robotiq Table 5](https://blog.robotiq.com/hubfs/support-files/Tactile%20Sensors%20TSF_User%20Guide_V2.2.pdf#page=12). Independent load validation and contact area measurements are unavailable. Report estimated normal force in N. The data do not support pressure in Pa.
4. **Time.** Use Uno elapsed time for threshold delays. The most recent host-side source may differ from the one that produced the echoed target. Detection counts and the number of trials contributing to each delay differ. These delays omit transmission before the target reaches the Uno.
5. **Outcomes.** The simulator latches the first terminal flag. Seven of ten retained cups reached the lift criterion, six by 30 s. Three retained recordings ended within 30 s. Peak height can occur later. No retained TSF recording lasted exactly the planned 17 s. Cue display and actual contact onset were not synchronized in the log.
6. **Scope.** There is no feedback-off arm of the experiment, physical UR5e cup trial, known-load calibration curve, human psychophysics or comfort data. The archive cannot establish that feedback improved task success. Confirm authorship, funding, hardware model numbers, operator count and any applicable ethics statements with the team.

## Figures and sources

- [System architecture](experiments/figures/system_overview.pdf) and [experimental overview](experiments/figures/recordings_overview.pdf) are vector PDFs with matching PNGs. For each retained ID, `experiments/figures/tracking_<trial_id>.pdf` and its PNG show the two targets and responses. Use the complete ID in captions.
- [Wearable Control](docs/assets/wearable-control.png) and [MuJoCo viewer](docs/assets/mujoco-viewer.png) are direct, unedited interface captures. The control panel shows an idle physical TSF-85 stream. The viewer shows the two cameras after a lift. Screenshots document the interface. They are independent of the quantitative trial evidence.
- [Engineering checks](experiments/paper.md#engineering-checks) label the timing captures, synthetic spring comparison and scripted cup example separately. [Model credits](docs/simulation.md#model-credits) identify the source geometry. The cover is an edited [studio render](docs/assets/twift-wearable.png).
- [BibTeX](experiments/references.bib) includes the GELLO and MuJoCo papers, two wearable haptics references and the sensor manual. Cite the [repository](https://github.com/Heriot-Baek/TWIFT) at the specific commit used for the analysis.
