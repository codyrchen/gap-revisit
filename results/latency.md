Planner latency on 20 end-of-clean states, one core, x86_64. C++ built with g++ -O2.

| Step | Median | Worst |
|---|---|---|
| Python, 3 cm grid: build config space | 7.3 ms | 12.3 ms |
| Python, 3 cm grid: plan revisit pass | 305.2 ms | 1115.5 ms |
| C++, 3 cm grid: build config space | 4.5 ms | 8.1 ms |
| C++, 3 cm grid: plan revisit pass | 8.9 ms | 19.2 ms |
| C++, 1.5 cm grid (19 homes): build config space | 19.3 ms | 33.4 ms |
| C++, 1.5 cm grid (19 homes): plan revisit pass | 38.8 ms | 89.9 ms |

C++ vs Python, planning step, 3 cm: 34x faster (median).

Grid: 80k cells mean at 3 cm (319k at 1.5 cm); 58 m2 cleanable; 54 gaps planned per home.
The 1.5 cm rows time the same homes upsampled 2x with the robot at 19 x 16 cells and a 7-cell head; they measure speed only, not plan quality.
