[← TWIFT](../README.md) · [Experiment protocol](README.md) · [Results](results/)

# TWIFT

**A Tendon-Driven Wearable Interface for Fingertip Pressure Feedback in Robot Teleoperation**

ChungAng University · 2026

Engineering report · Exploratory bench recordings from 17–18 December 2026

## Abstract

TWIFT maps forces from two gripper pads to a cable-driven wearable on a mannequin's thumb and forefinger. The operator selects either a Robotiq TSF-85 or simulated gripper contacts in MuJoCo. An Arduino Uno reads two force-sensitive resistors (FSRs) and updates each servo every 20 ms.

Of 39 recordings, 20 passed the signal checks. Mean trial-level absolute errors for the thumb and forefinger were 0.223 and 0.394 N during simulated cup manipulation and 0.564 and 1.049 N during manual pad presses. The simulator registered seven lifts in ten retained attempts. Six occurred within 30 seconds. These descriptive estimates pool pilot and later recordings with different input patterns and durations. The rig tests force tracking on a mannequin. The experiment did not measure human perception or the benefit of feedback relative to a control condition.

## Research questions

1. How quickly does each finger respond to a single-pad press, and how much force appears on the inactive finger?
2. How closely does each channel follow a changing target, and how far above the target does its force rise?
3. During a GELLO-operated cup lift, when do delay and saturation occur, and which attempts end in a lift, a crushed cup, a drop or an incomplete grasp?

## Context

[Wearable fingertip interfaces](https://doi.org/10.1109/TOH.2017.2689006) can apply local contact cues through different mechanisms. A [three-degree-of-freedom fingertip device](https://doi.org/10.1109/TOH.2013.53) provides one example of cutaneous force feedback. TWIFT studies two scalar force targets, one per finger. [GELLO](https://doi.org/10.1109/IROS58592.2024.10801581) supplies arm and gripper motion to [MuJoCo](https://doi.org/10.1109/IROS.2012.6386109). The bench test asks how closely two physical contact pads follow their commands when the input comes from a tactile sensor or the simulator.

## System and measurement

![GELLO controls the virtual arm while the selected source supplies two wearable force targets.](figures/system_overview.png)

**Figure 1 · Signal path.** GELLO drives the simulated UR5e and 2F-85. The host divides each pad force by the feedback divisor $D$ and limits the result for that finger. Each Uno frame pairs the applied targets with sensor readings and PWM commands. [Vector figure](figures/system_overview.pdf)

### Force input

**TSF-85.** Each pad has 28 sensing elements. During a 1.2 s unloaded calibration, the host estimates each element's baseline. It sums positive deviations from those baselines and subtracts a noise allowance of 1.5 times the largest unloaded sum, rounded to whole counts. The host clips negative totals to zero and applies 0.011 N/count, the project's conversion for an evenly distributed load. [TSF guide, Table 5](https://blog.robotiq.com/hubfs/support-files/Tactile%20Sensors%20TSF_User%20Guide_V2.2.pdf#page=12)

**MuJoCo.** The simulator sums the positive normal component returned by [`mj_contactForce`](https://mujoco.readthedocs.io/en/stable/APIreference/APIfunctions.html#mj-contactforce) for each pad. In the cup task, only contacts with the base or wall panels contribute. The left pad and TSF Finger 0 map to the thumb (CH1, A1). The right pad and Finger 1 map to the forefinger (CH0, A0).

### Wearable control

For finger $i$, the host converts source force $F_i$ to a requested wearable force $T_i$ with divisor $D=3$ and channel limit $L_i$.

$$
T_i = \min(F_i/D, L_i), \qquad k = \frac{3 \times 9.80665}{800} = 0.0367749375 \, \text{N/count}
$$

The value of $k$ assumes an FSR rise of 800 counts corresponds to 3 kgf. [Earlier mounting tests](calibration/README.md) supplied software limits of 129 counts for the thumb and 374 for the forefinger. The host truncates $T_i/k$ to whole counts. Commands of three counts or fewer above baseline produce a zero target. A 3 N source input therefore produces an effective target of 27 counts, or about 0.993 N.

The contact area was not measured. The reported unit is estimated normal force in newtons. Calculating pressure in pascals would require an area measurement.

The [controller](../firmware/uno_servo_check/force_follow.h) takes up cable slack quickly, slows near the calibrated contact position and updates that position independently for each finger. Under load, it estimates stiffness in ADC counts per PWM count. Recent travel and the rate of force change help it brake before applying another correction. Rising excess force temporarily increases damping.

### Scoring

The [analysis](analyze.py) pairs the signed, zeroed wearable estimate with the effective target echoed in the same Uno frame. It uses the wearable force scale before the display multiplier. For active targets of at least four counts, the error is the estimate minus the target. We report mean absolute error (MAE), root mean square error (RMSE) and the largest positive error, which can occur as the target falls. Saturation is the fraction of active samples with observed input for which the divided source force exceeds the channel limit.

Onset and release delays begin when the target changes state on the Uno. The response time is the first of two consecutive measurements on the new side of the four-count threshold. This interval excludes sensor processing and transmission before the target reaches the board. Each delay estimate is accompanied by detected and eligible event counts. The [protocol](README.md#checks-and-scoring) defines event eligibility, inactive-finger scoring and technical exclusions.

## Recorded trials

The [trial ledger](results/attempts.csv) covers every logged attempt from the first recording on 17 December through 17:33:40 KST on 18 December. All 39 finished normally. The logger reported zero dropped rows. The archive contains 71,636 paired Uno frames, of which 37,190 belong to retained recordings. Each retained attempt contributes two related finger traces.

| Source | Recorded | Excluded | Retained | Retained duration range | Retained frames |
| --- | ---: | ---: | ---: | ---: | ---: |
| MuJoCo cups | 22 | 12 | 10 | 16.101–61.740 s | 17,919 |
| TSF-85 pads | 17 | 7 | 10 | 14.141–63.641 s | 19,271 |

All 19 exclusions followed the same signal rule. A single reading below 3 counts on either channel excludes the entire recording. The [audit](results/recording_audit.csv) finds 53 affected frames. Fourteen recordings had low values on the forefinger only, one on the thumb only and four on both channels. Eight recordings had a single affected frame. The logs do not establish the cause. This selection can bias tracking estimates. The [diagnostic figure](diagnostics/session_qc.png) illustrates cases from 17 December.

The 17 December pilot contributed two retained recordings per mode. The 18 December recordings alone contributed eight per mode. The two earliest simulated recordings began at simulator times of 680.47 and 983.59 s. The other 20 began at 0.52–0.54 s. The current reset behavior cannot be assumed for every historical trial.

![Technical inclusion, simulated cup outcomes and paired fingertip tracking errors](figures/recordings_overview.png)

**Figure 2 · Recording quality and tracking.** Each point in panel C represents one finger in one retained recording. Spacing along the horizontal axis is logarithmic. The numbers at right are arithmetic means and sample standard deviations. [Vector figure](figures/recordings_overview.pdf) · [Source data](results/per_trial.csv)

### Tracking and response

The following summaries weight each trial equally. Each error column shows mean ± sample SD across ten trials. Each peak is the largest positive tracking error within the active target samples of a single trial. Delay columns show mean latency in milliseconds, the number of contributing trials, and detected/eligible transitions. Missing detections contribute no delay.

| Input and finger | MAE (N) | RMSE (N) | Peak excess (N) | Onset (ms · n · events) | Release (ms · n · events) |
| --- | ---: | ---: | ---: | ---: | ---: |
| MuJoCo thumb | 0.223 ± 0.138 | 0.355 ± 0.301 | 1.283 ± 1.172 | 177.2 · 10 · 15/17 | 138.9 · 7 · 12/13 |
| MuJoCo forefinger | 0.394 ± 0.340 | 0.620 ± 0.646 | 2.401 ± 2.841 | 310.0 · 8 · 8/9 | 96.7 · 6 · 6/7 |
| TSF-85 thumb | 0.564 ± 0.192 | 0.874 ± 0.291 | 3.769 ± 1.007 | 168.8 · 10 · 44/55 | 125.6 · 10 · 43/44 |
| TSF-85 forefinger | 1.049 ± 0.921 | 1.472 ± 1.044 | 4.373 ± 2.421 | 174.9 · 9 · 26/37 | 98.1 · 9 · 28/35 |

During eligible TSF-85 phases with only the opposite finger active, the mean absolute inactive estimate was 0.042 N for the thumb (9 trials) and 0.113 N for the forefinger (10 trials). Input limits were active on average in 4.05% and 0.39% of active MuJoCo thumb and forefinger samples per trial, respectively. The corresponding TSF-85 rates were 6.18% and 0%. The [grouped results](results/summary.csv) give each metric’s denominator and dispersion.

### Task outcomes and timing

Of ten retained cup attempts, seven reached the lift criterion, two reached the crush criterion and one ended without a decision. No retained cup was classified as dropped. The simulator fixes the first terminal result. In the unfiltered 22 logs, the last raw states were 14 lifted, seven crushed and one still running. The latter breakdown is a check on selection, separate from the primary analysis.

Only three retained cup recordings stopped by 30 s. Six lifts were registered by that time. The seventh first appeared at 55.940 s on the Uno clock. Recording continued after the terminal flag in several attempts. Of 17,919 retained cup frames, 7,106 occurred at or after that flag. A peak height can follow a crush.

The full record is the primary scoring window. The [secondary windows](results/cup_windows.csv) below illustrate how its choice affects the result. Shorter windows can leave fewer than five active samples for a finger. The incomplete attempt contributes its observed data to each applicable window.

| Window | Thumb MAE (N), mean ± SD (n) | Forefinger MAE (N), mean ± SD (n) |
| --- | ---: | ---: |
| Full record | 0.223 ± 0.138 (10) | 0.394 ± 0.340 (10) |
| Through 30 s | 0.185 ± 0.086 (9) | 0.304 ± 0.296 (9) |
| Strictly before the first terminal flag | 0.433 ± 0.847 (10) | 0.257 ± 0.240 (9) |

The intended TSF pattern lasted 17 s. One retained recording stopped earlier and nine continued longer. Both input pads exceeded 9 N at some point in every retained recording. The [phase table](results/tsf_phases.csv) aligns planned cues to the first logged sample. Actual cue presentation times were not saved. The varied inputs support a description of tracking under manual presses. They cannot establish performance under a standardized 3 N step.

## Engineering checks

### Host reception and processing

![Distribution of intervals between thumb-channel arrivals in three idle configurations.](figures/stream_timing.png)

**Figure 3 · Host reception.** Each configuration contributed one idle window of about 12 s with motors off. The plot uses the thumb stream to avoid counting a paired update twice. Sample ages were rounded to 1 ms. [Vector figure](figures/stream_timing.pdf) · [Original captures](benchmarks/stream_preflight_summary.csv) · [Separate rendering](benchmarks/stream_threaded_summary.csv)

| Input and processing | Samples | Rate | Median interval | Longest interval |
| --- | ---: | ---: | ---: | ---: |
| TSF-85 | 720 | 60.00 Hz | 17 ms | 20 ms |
| MuJoCo, rendering in the simulation loop | 316 | 26.34 Hz | 43 ms | 63 ms |
| MuJoCo, separate rendering | 600 | 50.00 Hz | 20 ms | 24 ms |

MuJoCo integrates five 2 ms steps per 10 ms command update and publishes force every second update. Separating rendering from physics allows the simulation to advance while the viewer draws the overview and wrist views. Both channels reached the intended 50 Hz in the separate-rendering capture. Loaded motor response requires a separate measurement.

A [synthetic panel benchmark](benchmarks/panel_cost.csv) measured response construction and JSON serialization over 200 repetitions per condition. The full window took a median 985.63 µs for 40,875 bytes. Sending only the latest 75 ms took 13.33 µs for 362 bytes. These timings exclude browser rendering and device response.

### Controller comparison in a delayed spring model

![Mean time to 90 percent of target and peak overshoot at four target levels for both controllers.](figures/controller_model.png)

**Figure 4 · Model predictions.** Each bar averages 27 combinations of spring stiffness, delay and contact offset at one target level. [Vector figure](figures/controller_model.pdf) · [All conditions](benchmarks/controller_model_trials.csv) · [Summary](benchmarks/controller_model_summary.csv)

The [test harness](../firmware/tests/follow_response.cpp) ran the [baseline](../firmware/tests/legacy.h) and [adaptive controller](../firmware/uno_servo_check/force_follow.h) across 108 matched conditions each. Targets were 12, 30, 60 and 120 counts above zero. Stiffnesses were 1, 2.5 and 5 ADC counts per PWM count. Delays were 20, 40 and 60 ms, with contact offsets of −10, 0 and +10 PWM counts.

| Mean across 108 conditions | Baseline | Adaptive |
| --- | ---: | ---: |
| Time to 90% of target | 573.70 ms | 424.81 ms |
| Peak excess above target | 4.78 counts | 1.42 counts |
| Hold MAE | 2.16 counts | 0.30 counts |
| Time to 10% of target after release | 83.89 ms | 63.33 ms |

The adaptive controller reached the target sooner with less overshoot in this model. The wearable's load-dependent stiffness, friction and backlash have yet to be characterized. These averages cannot establish the size of any hardware improvement.

### Scripted cup lifts

![The virtual UR5e and open 2F-85 face a paper cup on a raised stand.](figures/cups_overview.png)

**Figure 5 · Initial pose.** The [wrist camera](figures/cups_wrist.png) shows the same scene at reset.

![Peak pad forces at eight closure settings and lift height after normal and early release.](figures/cup_pilot.png)

**Figure 6 · Grasp and release.** A [scripted trajectory](cup_pilot.py) in MuJoCo 3.6.0 tested eight closure settings and one early release, once each. The simulator recorded each pad's force at 100 Hz. The left panel averages the two individual pad peaks. [Vector figure](figures/cup_pilot.pdf) · [Run summary](benchmarks/cup_pilot_summary.csv) · [Time series](benchmarks/cup_pilot_traces.csv)

The gripper missed the cup at 20% closure. It lifted the cup at 25%, 27.5%, 30%, 32.5% and 35%, and crushed it at 37.5% and 40%. At 30%, each pad peaked near 1.91 N and the cup rose 11.07 cm. Opening at 4.90 s with the same closure allowed the cup to reach 10.09 cm but ended the grasp before the required 0.5 s hold. These observations apply to this simulated cup and trajectory. No operator or wearable participated in the scripted runs.

## Limits and proposed replication

| Task | Planned trials | Outcomes to report |
| --- | --- | --- |
| Manual TSF-85 input | 10 × 17 s | Finger-level MAE, RMSE, peak positive error, onset and release delays, detection counts and mean absolute inactive-finger force |
| GELLO cup lift | 10 × up to 30 s | Counts of lifted, crushed, dropped and incomplete attempts, success rate, peak height, tracking errors and saturation |

For a prospective replication, distinguish practice from test recordings before collection. Log cue timestamps, verify the starting pose and record an explicit stop time. Select the study interval by its first and last recording IDs. Give each trial equal weight and report the number of available trials, mean and sample standard deviation for each metric. Count each technically valid cup attempt once, whether it succeeds or fails. The two tasks use different input patterns, so their statistics cannot isolate a sensor effect.

The wearable's linear force conversion and the TSF taxel sum still need validation against independent reference loads across contact geometries. The logs contain no participant-level data or measures of perception or comfort. Without a feedback-off comparison, the study cannot attribute a change in task success to the wearable.

[Reproduction commands](README.md#reproduce-the-supporting-evidence) · [All figures](figures/) · [References](references.bib) · [Writing guide](../START_HERE.md)
