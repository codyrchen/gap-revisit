## Main benchmark

| Variant | Coverage % (95% CI) | Edge-zone coverage % | Missed m2 | Of which the robot thinks is clean, m2 | Freed floor cleaned % | Extra time % vs baseline | Calibrated min | Homes over one charge % |
|---|---|---|---|---|---|---|---|---|
| baseline | 96.17 (95.95-96.37) | 87.2 (86.7-87.7) | 2.04 | 0.24 | 12 | +0.0 (+0.0 to +0.0) | 104 | 0 |
| redo | 98.69 (98.56-98.81) | 94.5 (94.1-94.8) | 0.70 | 0.14 | 75 | +96.5 (+96.0 to +97.0) | 204 | 95 |
| ideal_tau0.05 | 99.70 (99.68-99.72) | 98.1 (98.0-98.2) | 0.16 | 0.00 | 100 | +26.5 (+25.3 to +27.7) | 131 | 20 |
| no_edge_weight_tau0.05 | 98.76 (98.59-98.92) | 95.7 (95.1-96.2) | 0.72 | 0.21 | 65 | +27.9 (+25.9 to +30.0) | 131 | 2 |
| no_battery_limit_tau0.05 | 99.38 (99.31-99.43) | 97.7 (97.5-97.8) | 0.33 | 0.22 | 90 | +36.6 (+35.3 to +37.8) | 141 | 37 |
| no_clutter_recheck_tau0.05 | 98.51 (98.34-98.67) | 95.8 (95.2-96.3) | 0.85 | 0.23 | 39 | +27.6 (+25.6 to +29.5) | 131 | 2 |
| perfect_knowledge_tau0.05 | 99.28 (99.09-99.45) | 97.4 (96.8-98.0) | 0.45 | 0.00 | 75 | +25.5 (+23.6 to +27.2) | 129 | 1 |
| revisit_tau0 | 98.73 (98.54-98.90) | 96.0 (95.4-96.5) | 0.74 | 0.22 | 54 | +31.7 (+29.2 to +34.1) | 134 | 3 |
| revisit_tau0.05 | 98.75 (98.57-98.92) | 96.0 (95.4-96.5) | 0.73 | 0.23 | 59 | +29.3 (+27.1 to +31.5) | 132 | 2 |
| revisit_tau0.1 | 98.69 (98.51-98.85) | 95.6 (95.0-96.0) | 0.76 | 0.22 | 63 | +26.0 (+24.0 to +27.9) | 129 | 1 |
| revisit_tau0.2 | 98.02 (97.89-98.14) | 92.8 (92.4-93.2) | 1.10 | 0.25 | 79 | +13.5 (+12.2 to +14.7) | 117 | 0 |

- Homes: 100. Cleanable floor per home: mean 54.1 m2 (range 33.3-74.2).
- Time calibration: nominal baseline efficiency 1.390 m2/min; all times multiplied by 2.66 so the baseline equals Vacuum Wars' measured 0.52 m2/min.
- Baseline missed floor: 46% within 9 cm of a wall or furniture.

## Sensitivity (default revisit, tau=0.05)

| Setting | Baseline coverage % | Revisit coverage % | Baseline edge % | Revisit edge % | Extra time % |
|---|---|---|---|---|---|
| default | 96.16 | 99.00 | 87.2 | 96.6 | +32.8 |
| noise_x0.5 | 97.36 | 99.34 | 92.8 | 98.3 | +26.8 |
| noise_x2 | 93.75 | 98.08 | 74.3 | 92.4 | +43.1 |
| pose_err_0 | 96.16 | 99.33 | 87.2 | 98.2 | +30.0 |
| pose_err_0.4 | 96.16 | 98.62 | 87.2 | 95.6 | +35.5 |
| sense_1.5m | 96.03 | 99.02 | 87.2 | 96.6 | +33.3 |
| sense_6m | 96.21 | 98.90 | 87.2 | 96.5 | +31.9 |
| turn_45dps | 96.16 | 98.25 | 87.2 | 94.5 | +24.4 |
| turn_180dps | 96.16 | 99.18 | 87.2 | 97.5 | +36.5 |
| no_clutter | 97.14 | 99.36 | 87.8 | 97.1 | +31.7 |
| fov_180deg | 96.14 | 99.00 | 87.2 | 96.6 | +32.9 |
| fov_90deg | 96.13 | 99.02 | 87.2 | 96.6 | +33.1 |

## Planner latency

Planner latency on 9 end-of-clean states, one core, arm. C++ built with g++ -O2; Rust with cargo --release.

| Step | Median | Worst |
|---|---|---|
| Python, 3 cm grid: build config space | 5.6 ms | 7.6 ms |
| Python, 3 cm grid: plan revisit pass | 221.0 ms | 466.0 ms |
| C++, 3 cm grid: build config space | 3.4 ms | 4.7 ms |
| C++, 3 cm grid: plan revisit pass | 3.7 ms | 6.6 ms |
| C++, 1.5 cm grid (8 homes): build config space | 13.5 ms | 17.8 ms |
| C++, 1.5 cm grid (8 homes): plan revisit pass | 16.2 ms | 31.0 ms |
| Rust, 3 cm grid: build config space | 1.9 ms | 2.8 ms |
| Rust, 3 cm grid: plan revisit pass | 3.2 ms | 5.7 ms |
| Rust, 1.5 cm grid (8 homes): build config space | 7.2 ms | 12.0 ms |
| Rust, 1.5 cm grid (8 homes): plan revisit pass | 13.1 ms | 26.6 ms |

C++ vs Python, planning step, 3 cm: 60x faster (median).
Rust vs Python, planning step, 3 cm: 68x faster (median).

Grid: 77k cells mean at 3 cm (308k at 1.5 cm); 55 m2 cleanable; 57 gaps planned per home.
The 1.5 cm rows time the same homes upsampled 2x with the robot at 19 x 16 cells and a 7-cell head; they measure speed only, not plan quality.
