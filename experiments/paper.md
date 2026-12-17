[← TWIFT](../README.md) · [Experiment protocol](README.md) · [Results](results/)

# TWIFT

**A Tendon-Driven Wearable Interface for Fingertip Pressure Feedback in Robot Teleoperation**

ChungAng University · 2026

Engineering report · Preliminary results from 17 December 2026

## Abstract

TWIFT maps forces from two gripper pads to a cable-driven wearable on a mannequin's thumb and forefinger. The operator selects either a Robotiq TSF-85 or simulated gripper contacts in MuJoCo. An Arduino Uno reads two force-sensitive resistors (FSRs) and updates each servo every 20 ms.

Four of six initial device recordings passed the technical checks. In one accepted cup trial, the simulator registered a successful lift 9.522 s after the first Uno sample. Separate engineering tests examined host timing, controller behavior in a spring model and grasp conditions in simulation. The planned 20-trial study remains open.

## Research questions

1. How quickly does each finger respond to a single-pad press, and how much force appears on the inactive finger?
2. How closely does each channel follow a changing target, and how far above the target does its force rise?
3. During a GELLO-operated cup lift, when do delay and saturation occur, and which attempts end in a lift, a crushed cup, a drop or an incomplete grasp?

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

The value of $k$ assumes an FSR rise of 800 counts corresponds to 3 kgf. Earlier mounting tests supplied software limits of 129 counts for the thumb and 374 for the forefinger. The host truncates $T_i/k$ to whole counts. Commands of three counts or fewer above baseline produce a zero target. A 3 N source input therefore produces an effective target of 27 counts, or about 0.993 N.

The [controller](../firmware/uno_servo_check/force_follow.h) takes up cable slack quickly, slows near the calibrated contact position and updates that position independently for each finger. Under load, it estimates stiffness in ADC counts per PWM count. Recent travel and the rate of force change help it brake before applying another correction. Rising excess force temporarily increases damping.

### Scoring

The [analysis](analyze.py) pairs the signed, zeroed wearable estimate with the effective target echoed in the same Uno frame. It uses the wearable force scale before the display multiplier. For active targets of at least four counts, the error is the estimate minus the target. We report mean absolute error (MAE), root mean square error (RMSE) and the largest positive error, which can occur as the target falls. Saturation is the fraction of active samples with observed input for which the divided source force exceeds the channel limit.

Onset and release delays begin when the target changes state on the Uno. The response time is the first of two consecutive measurements on the new side of the four-count threshold. This interval excludes sensor processing and transmission before the target reaches the board. Each delay estimate is accompanied by detected and eligible event counts. The [protocol](README.md#checks-and-scoring) defines event eligibility, inactive-finger scoring and technical exclusions.

## Initial device recordings

The [trial ledger](results/attempts.csv) contains three TSF-85 sessions and three GELLO-operated MuJoCo sessions. The first and third recordings in each mode passed the technical checks. Two sessions contained isolated ADC readings below the minimum accepted value of three counts. The MuJoCo recording had one affected sample and the TSF-85 recording had eight. Both sessions remain in the [raw archive](raw/) and [diagnostic table](diagnostics/session_qc.csv).

| Accepted session · local start | Duration | Thumb MAE | Forefinger MAE | Cup result |
| --- | ---: | ---: | ---: | --- |
| [MuJoCo · 21:47:58](figures/tracking_20261217_214758_362829_mujoco.png) | 35.42 s | 0.091 N | 0.072 N | Incomplete |
| [TSF-85 · 21:48:52](figures/tracking_20261217_214852_100622_tsf.png) | 32.12 s | 0.488 N | 0.390 N | — |
| [TSF-85 · 22:50:49](figures/tracking_20261217_225049_461394_tsf.png) | 14.14 s | 1.002 N | 3.280 N | — |
| [MuJoCo · 22:51:06](figures/tracking_20261217_225106_179970_mujoco.png) | 32.48 s | 0.298 N | 0.299 N | Lifted |

These recordings vary in duration and active input. For example, the last TSF-85 forefinger estimate covers only 38 active samples. The last MuJoCo recording reached a peak height of 17.58 cm. Its first successful lift flag appeared at 9.522 s on the Uno elapsed clock. The first MuJoCo recording reached 8.05 cm without meeting all lift criteria. Technical acceptance alone does not establish compliance with the planned timing protocol.

[Per-finger metrics](results/per_trial.csv) · [Grouped results](results/summary.csv) · [Excluded-session diagnostics](diagnostics/session_qc.png)

## Engineering checks

### Host reception and processing

![Distribution of intervals between thumb-channel arrivals in three idle configurations.](figures/stream_timing.png)

**Figure 2 · Host reception.** Each configuration contributed one idle window of about 12 s with motors off. The plot uses the thumb stream to avoid counting a paired update twice. Sample ages were rounded to 1 ms. [Vector figure](figures/stream_timing.pdf) · [Original captures](benchmarks/stream_preflight_summary.csv) · [Separate rendering](benchmarks/stream_threaded_summary.csv)

| Input and processing | Samples | Rate | Median interval | Longest interval |
| --- | ---: | ---: | ---: | ---: |
| TSF-85 | 720 | 60.00 Hz | 17 ms | 20 ms |
| MuJoCo, rendering in the simulation loop | 316 | 26.34 Hz | 43 ms | 63 ms |
| MuJoCo, separate rendering | 600 | 50.00 Hz | 20 ms | 24 ms |

MuJoCo integrates five 2 ms steps per 10 ms command update and publishes force every second update. Separating rendering from physics allows the simulation to advance while the viewer draws the overview and wrist views. Both channels reached the intended 50 Hz in the separate-rendering capture. Loaded motor response requires a separate measurement.

A [synthetic panel benchmark](benchmarks/panel_cost.csv) measured response construction and JSON serialization over 200 repetitions per condition. The full window took a median 985.63 µs for 40,875 bytes. Sending only the latest 75 ms took 13.33 µs for 362 bytes. These timings exclude browser rendering and device response.

### Controller comparison in a delayed spring model

![Mean time to 90 percent of target and peak overshoot at four target levels for both controllers.](figures/controller_model.png)

**Figure 3 · Model predictions.** Each bar averages 27 combinations of spring stiffness, delay and contact offset at one target level. [Vector figure](figures/controller_model.pdf) · [All conditions](benchmarks/controller_model_trials.csv) · [Summary](benchmarks/controller_model_summary.csv)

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

**Figure 4 · Initial pose.** The [wrist camera](figures/cups_wrist.png) shows the same scene at reset.

![Peak pad forces at eight closure settings and lift height after normal and early release.](figures/cup_pilot.png)

**Figure 5 · Grasp and release.** A [scripted trajectory](cup_pilot.py) in MuJoCo 3.6.0 tested eight closure settings and one early release, once each. The simulator recorded each pad's force at 100 Hz. The left panel averages the two individual pad peaks. [Vector figure](figures/cup_pilot.pdf) · [Run summary](benchmarks/cup_pilot_summary.csv) · [Time series](benchmarks/cup_pilot_traces.csv)

The gripper missed the cup at 20% closure. It lifted the cup at 25%, 27.5%, 30%, 32.5% and 35%, and crushed it at 37.5% and 40%. At 30%, each pad peaked near 1.91 N and the cup rose 11.07 cm. Opening at 4.90 s with the same closure allowed the cup to reach 10.09 cm but ended the grasp before the required 0.5 s hold. These observations apply to this simulated cup and trajectory. No operator or wearable participated in the scripted runs.

## Planned study and limits

| Task | Planned trials | Outcomes to report |
| --- | --- | --- |
| Manual TSF-85 input | 10 × 17 s | Finger-level MAE, RMSE, peak positive error, onset and release delays, detection counts and mean absolute inactive-finger force |
| GELLO cup lift | 10 × up to 30 s | Counts of lifted, crushed, dropped and incomplete attempts, success rate, peak height, tracking errors and saturation |

Select the study interval by its first and last recording IDs. Give each trial equal weight and report the number of available trials, mean and sample standard deviation for each metric. Count each technically valid cup attempt once, whether it succeeds or fails. The two tasks use different input patterns, so their statistics cannot isolate a sensor effect.

The wearable's linear force conversion and the TSF taxel sum still need validation against independent reference loads across contact geometries. One mannequin and one operator provide no evidence about human perception or comfort. Without a feedback-off comparison, the study cannot attribute a change in task success to the wearable.

[Reproduction commands](README.md#reproduce-the-supporting-evidence) · [All figures](figures/)
