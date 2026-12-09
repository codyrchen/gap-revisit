Planner latency on 9 end-of-clean states, one core, arm. C++ built with g++ -O2; Rust with cargo --release.

| Step | Median | Worst |
|---|---|---|
| Python, 3 cm grid: build config space | 5.4 ms | 7.0 ms |
| Python, 3 cm grid: plan revisit pass | 215.6 ms | 462.6 ms |
| C++, 3 cm grid: build config space | 3.5 ms | 4.6 ms |
| C++, 3 cm grid: plan revisit pass | 3.6 ms | 6.5 ms |
| C++, 1.5 cm grid (8 homes): build config space | 13.1 ms | 17.7 ms |
| C++, 1.5 cm grid (8 homes): plan revisit pass | 16.1 ms | 29.2 ms |
| Rust, 3 cm grid: build config space | 4.3 ms | 5.6 ms |
| Rust, 3 cm grid: plan revisit pass | 4.9 ms | 8.9 ms |
| Rust, 1.5 cm grid (8 homes): build config space | 16.1 ms | 22.0 ms |
| Rust, 1.5 cm grid (8 homes): plan revisit pass | 22.9 ms | 41.5 ms |

C++ vs Python, planning step, 3 cm: 60x faster (median).
Rust vs Python, planning step, 3 cm: 44x faster (median).

Grid: 77k cells mean at 3 cm (308k at 1.5 cm); 55 m2 cleanable; 57 gaps planned per home.
The 1.5 cm rows time the same homes upsampled 2x with the robot at 19 x 16 cells and a 7-cell head; they measure speed only, not plan quality.
