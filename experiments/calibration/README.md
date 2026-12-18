# Force scale and channel history

[Research guide](../../START_HERE.md) · [Wearable setup](../../firmware/README.md) · [Study data](../raw/)

These six short CSVs came from setup checks on 15 December 2026. They document the choice of software limits. Keep them outside the 39 trial recordings.

**Follow the pin in each header.** The preliminary logger used earlier finger labels. In the final wiring, `index_a1_raw` supplies A1, the thumb (Motor 2, CH1). The column `thumb_a0_raw` supplies A0, the forefinger (Motor 1, CH0). Each relative column duplicates its corresponding raw column in these captures. File names and CSV headers remain as recorded.

| Capture | Rows | Peak A1 counts | Peak A0 counts |
| --- | ---: | ---: | ---: |
| [Manual 1](pressure-261215_153050_213418-hand-thumb.csv) | 37 | 713 | 14 |
| [Manual 2](pressure-261215_153106_952673-hand-index.csv) | 38 | 18 | 791 |
| [Manual 3](pressure-261215_153143_056169-hand-thumb.csv) | 37 | 723 | 17 |
| [Mounted 1](pressure-261215_153155_610715-mounted-thumb.csv) | 37 | 129 | 12 |
| [Mounted 2](pressure-261215_153203_708516-mounted-thumb.csv) | 37 | 90 | 13 |
| [Mounted 3](pressure-261215_153227_476302-mounted-index.csv) | 37 | 15 | 374 |

The host reuses the mounted peaks of **129** and **374** as limits on the requested increment above the current baseline. With the project's assumed conversion of 800 counts per 3 kgf, those limits correspond to about 4.74 and 13.75 N. A peak observed under hand pressure does not establish the applied load. In particular, the 791-count observation has no known reference weight.

The [panel](../../firmware/servo_panel.py) uses the limits in A0, A1 order. It stores contact positions in thumb, forefinger order. Each trial's metadata specifies the actual baseline and routing. The force plots in the report use the unscaled estimate. The panel multiplies the estimate and target limits by the feedback divisor for display. Neither the cap nor the observed estimate establishes a physical or physiological limit.
