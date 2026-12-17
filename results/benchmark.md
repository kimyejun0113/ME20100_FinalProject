# Benchmarks (scripts/benchmark.py)

Machine: Intel64 Family 6 Model 170 Stepping 4, GenuineIntel, 18 logical CPUs, Python 3.12.4.

## Integrators: optimized four-bar jump

Error of the jump height against DOP853 at rtol 1e-13 (atol = rtol / 100). Time: best of three runs. The study uses DOP853 at rtol 1e-8.

| Method | rtol | Height error | Right-hand sides | Time [ms] |
|---|---|---|---|---|
| DOP853 | 1e-04 | 1.0e-06 | 302 | 24.2 |
| DOP853 | 1e-05 | 3.6e-07 | 308 | 25.6 |
| DOP853 | 1e-06 | 2.9e-08 | 380 | 29.9 |
| DOP853 | 1e-07 | 2.3e-09 | 467 | 35.0 |
| DOP853 | 1e-08 | 7.8e-11 | 596 | 43.0 |
| DOP853 | 1e-09 | 7.2e-11 | 716 | 50.9 |
| DOP853 | 1e-10 | 9.7e-12 | 908 | 63.6 |
| RK45 | 1e-04 | 1.9e-06 | 152 | 16.6 |
| RK45 | 1e-05 | 2.2e-06 | 206 | 22.5 |
| RK45 | 1e-06 | 3.9e-07 | 278 | 25.8 |
| RK45 | 1e-07 | 1.7e-08 | 422 | 36.6 |
| RK45 | 1e-08 | 1.7e-09 | 638 | 50.7 |
| RK45 | 1e-09 | 2.4e-10 | 1010 | 76.6 |
| RK45 | 1e-10 | 3.7e-11 | 1544 | 126.3 |
| LSODA | 1e-04 | 1.3e-04 | 178 | 24.9 |
| LSODA | 1e-05 | 1.0e-05 | 233 | 31.2 |
| LSODA | 1e-06 | 1.3e-06 | 285 | 30.9 |
| LSODA | 1e-07 | 8.0e-08 | 345 | 39.4 |
| LSODA | 1e-08 | 5.9e-09 | 417 | 50.4 |
| LSODA | 1e-09 | 7.0e-10 | 487 | 52.6 |
| LSODA | 1e-10 | 4.2e-11 | 613 | 59.7 |
| Radau | 1e-04 | 1.5e-06 | 333 | 71.1 |
| Radau | 1e-05 | 1.0e-07 | 520 | 73.0 |
| Radau | 1e-06 | 8.3e-09 | 847 | 101.3 |
| Radau | 1e-07 | 4.4e-10 | 1447 | 159.3 |
| Radau | 1e-08 | 5.0e-11 | 2537 | 256.6 |
| Radau | 1e-09 | 1.3e-12 | 4435 | 456.1 |
| Radau | 1e-10 | 3.9e-13 | 7738 | 767.0 |

## Parallel scaling (a): a fixed batch of feasible four-bar designs

640 designs near the optimum, each checked and simulated. Process start-up not timed. Each evaluation is also timed inside its worker.

| Workers | Time [s] | Speed-up | Efficiency | Time per evaluation [ms] | Workers busy | Same costs as 1 worker |
|---|---|---|---|---|---|---|
| 1 | 31.5 | 1.00 | 100 % | 49.2 | 100 % | yes |
| 2 | 16.4 | 1.91 | 96 % | 51.3 | 100 % | yes |
| 4 | 10.1 | 3.11 | 78 % | 62.6 | 99 % | yes |
| 8 | 6.7 | 4.72 | 59 % | 82.2 | 99 % | yes |
| 12 | 5.7 | 5.54 | 46 % | 100.7 | 95 % | yes |
| 16 | 5.6 | 5.66 | 35 % | 129.0 | 93 % | yes |

Speed-up with 16 workers = 16 x 0.38 (each evaluation slower) x 0.93 (busy) = 5.66.

## Parallel scaling (b): differential evolution of the four-bar

4650 evaluations (30 generations of 150 designs from a random start), seed 0.

| Workers | Time [s] | Speed-up | Efficiency | Same design as 1 worker |
|---|---|---|---|---|
| 1 | 33.4 | 1.00 | 100 % | yes |
| 2 | 19.2 | 1.74 | 87 % | yes |
| 4 | 12.4 | 2.71 | 68 % | yes |
| 8 | 8.9 | 3.77 | 47 % | yes |
| 12 | 7.9 | 4.23 | 35 % | yes |
| 16 | 7.8 | 4.30 | 27 % | yes |
