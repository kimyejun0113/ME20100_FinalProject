# Design study results

Jump height is the rise of the centre of mass after the foot leaves the ground.

| Case | Jump height [mm] | Rise while pushing [mm] | Take-off speed [m/s] | Stance time [ms] | Peak ground force [N] | Motor work [J] | Static force, start / smallest [N] | Stance ends by |
|---|---|---|---|---|---|---|---|---|
| Single link (no size limit) | 34.5 | 95.8 | 0.823 | 192.9 | 17.8 | 1.298 | 17.7 / 17.7 | stroke_end |
| Four-bar, max jump | 43.8 | 161.1 | 0.928 | 213.2 | 100.4 | 2.114 | 132.2 / 19.3 | stroke_end |
| Four-bar, first feasible | 19.7 | 34.5 | 0.621 | 70.9 | 49.3 | 0.567 | 48.9 / 45.6 | stroke_end |
| Four-bar, max force | 2.8 | 33.8 | 0.235 | 114.3 | 183.2 | 0.374 | 190.1 / 102.6 | stroke_end |
| Four-bar + spring | 270.7 | 119.8 | 2.304 | 102.8 | 36.7 | 0.461 | 12.2 / 12.2 | liftoff |
| Six-bar, max jump | 42.7 | 171.8 | 0.915 | 228.2 | 70.5 | 2.260 | 76.9 / 20.5 | stroke_end |

## Verification of the optimized designs

| Case | Seeds feasible | Spread between seeds | Change with 100x tighter tolerance | Energy balance error / motor work | Evaluations | Time [s] |
|---|---|---|---|---|---|---|
| Single link (no size limit) | 3 of 3 | 0.00 % | 4.1e-09 % | 7.6e-12 | 22725 | 116 |
| Four-bar, max jump | 3 of 3 | 0.07 % | 2.7e-08 % | 2.0e-12 | 271350 | 594 |
| Four-bar, max force | 3 of 3 | 1.08 % | 7.2e-07 % | 7.8e-13 | 271350 | 532 |
| Four-bar + spring | 3 of 3 | 8.28 % | 1.5e-07 % | 5.5e-11 | 325620 | 781 |
| Six-bar, max jump | 3 of 3 | 14.07 % | 1.3e-08 % | 1.0e-12 | 920295 | 1991 |

Total computation time: 4015 s on 16 worker processes.
