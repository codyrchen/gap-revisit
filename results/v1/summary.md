## Main benchmark

| Variant | Coverage % (95% CI) | Edge-zone coverage % | Missed m2 | Gaps >= 54 cm2 | Extra time % vs baseline | Calibrated min | Homes over one charge % |
|---|---|---|---|---|---|---|---|
| baseline | 96.03 (95.81-96.23) | 87.1 (86.7-87.6) | 2.11 | 48.3 | +0.0 (+0.0 to +0.0) | 104 | 0 |
| axis_best | 95.92 (95.71-96.12) | 86.9 (86.4-87.3) | 2.17 | 47.2 | -1.3 (-1.8 to -0.9) | 103 | 0 |
| redo | 99.01 (98.93-99.07) | 94.9 (94.6-95.2) | 0.53 | 26.0 | +95.5 (+94.9 to +96.1) | 204 | 95 |
| revisit_end_tau0 | 99.86 (99.84-99.88) | 99.1 (99.0-99.2) | 0.08 | 1.8 | +35.6 (+34.5 to +36.8) | 141 | 33 |
| revisit_room_tau0 | 99.88 (99.86-99.89) | 99.2 (99.2-99.3) | 0.06 | 0.3 | +33.5 (+32.3 to +34.6) | 139 | 28 |
| revisit_room_tau0.025 | 99.85 (99.83-99.86) | 99.0 (98.9-99.1) | 0.08 | 2.6 | +31.7 (+30.5 to +32.9) | 137 | 28 |
| revisit_room_tau0.05 | 99.70 (99.68-99.72) | 98.1 (98.0-98.3) | 0.16 | 11.3 | +28.0 (+26.8 to +29.3) | 133 | 24 |
| revisit_room_tau0.1 | 99.03 (98.98-99.09) | 94.7 (94.4-94.9) | 0.53 | 29.9 | +18.1 (+17.0 to +19.3) | 123 | 14 |
| revisit_room_tau0.2 | 97.49 (97.38-97.59) | 89.0 (88.6-89.4) | 1.36 | 45.4 | +5.0 (+4.4 to +5.6) | 109 | 1 |
| revisit_room_tau0.4 | 96.52 (96.35-96.67) | 87.8 (87.4-88.2) | 1.86 | 47.8 | +1.2 (+0.8 to +1.6) | 105 | 0 |

- Homes: 100. Cleanable floor per home: mean 54.1 m2 (range 33.3-74.2).
- Time calibration: nominal baseline efficiency 1.384 m2/min; all times multiplied by 2.66 so the baseline equals Vacuum Wars' measured 0.52 m2/min.
- Baseline missed floor by cause: 23% under clutter picked up mid-run; 44% within 9 cm of a wall or furniture.
- Baseline time split: stroke 45%, transit 27%, turn 16%, stopstart 11%.

## Sensitivity (default revisit, tau=0.05)

| Setting | Baseline coverage % | Revisit coverage % | Baseline edge % | Revisit edge % | Extra time % |
|---|---|---|---|---|---|
| noise_x0.5 | 97.21 | 99.69 | 92.7 | 98.0 | +16.1 |
| noise_x1 | 96.02 | 99.72 | 87.2 | 98.1 | +28.5 |
| noise_x1.5 | 94.61 | 99.74 | 79.8 | 98.3 | +39.4 |
| noise_x2 | 93.55 | 99.75 | 74.1 | 98.3 | +48.6 |
| turn_45dps | 96.02 | 99.67 | 87.2 | 97.8 | +26.7 |
| turn_180dps | 96.02 | 99.74 | 87.2 | 98.2 | +29.0 |
| speed_0.15 | 96.02 | 99.74 | 87.2 | 98.3 | +29.4 |
| speed_0.6 | 96.02 | 99.67 | 87.2 | 97.8 | +26.3 |
| min_gap_3 | 96.02 | 99.72 | 87.2 | 98.1 | +28.6 |
| min_gap_12 | 96.02 | 99.63 | 87.2 | 97.6 | +26.7 |
| no_clutter | 97.14 | 99.66 | 87.8 | 97.5 | +23.1 |
