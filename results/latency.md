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
