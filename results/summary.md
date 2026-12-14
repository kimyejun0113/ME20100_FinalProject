# Design study results

Motor: stall torque 2.0 N m, no-load speed 20.0 rad/s (peak power 10.0 W). Trunk 1.0 kg, links 0.1 kg/m.

Jump height = rise of the centre of mass after take-off (= how high the foot clears the ground).

## 1. Jump

| Case | Jump height [mm] | Rise while pushing [mm] | Take-off speed [m/s] | Push time [ms] | Motor work [J] | Peak ground force [N] | Static foot force, start / smallest [N] | Push ends by |
|---|---|---|---|---|---|---|---|---|
| Single link (no size limit) | 34.5 | 95.8 | 0.823 | 193 | 1.298 | 17.8 | 17.7 / 17.7 | stroke_end |
| Four-bar, max jump | 43.9 | 162.0 | 0.928 | 214 | 2.123 | 108.9 | 201.1 / 18.7 | stroke_end |
| Four-bar, max force | 4.0 | 33.8 | 0.279 | 119 | 0.393 | 246.6 | 277.7 / 102.6 | stroke_end |
| Six-bar, max jump | 42.7 | 171.8 | 0.915 | 228 | 2.260 | 70.5 | 76.9 / 20.5 | stroke_end |
| Four-bar + spring | 377.7 | 45.3 | 2.722 | 25 | 0.002 | 625.3 | 335.4 / 90.2 | stroke_end |

## 2. Against the point-mass theory (same mass, same rise while pushing)

Ideal: best possible transmission (motor kept at half its no-load speed). Constant ratio: best gear-and-rack drive. Power limit: no transmission and no stroke can do better. See linkjump/theory.py.

| Case | Jump height [mm] | Constant ratio [mm] | Ideal transmission [mm] | Design / ideal | Power limit [mm] | Leverage start / mean / end [mm/rad] |
|---|---|---|---|---|---|---|
| Single link (no size limit) | 34.5 | 39.6 | 41.1 | 84.0 % | 51.8 | 113.0 / 93.8 / 59.0 |
| Four-bar, max jump | 43.9 | 43.0 | 44.0 | 99.8 % | 48.3 | 9.9 / 77.1 / 107.0 |
| Four-bar, max force | 4.0 | 25.5 | 26.8 | 14.8 % | 47.6 | 7.2 / 15.7 / 15.3 |
| Six-bar, max jump | 42.7 | 42.2 | 43.0 | 99.2 % | 46.5 | 26.0 / 79.2 / 94.8 |
| Four-bar + spring | 377.7 | 29.7 | 31.1 | n/a (spring) | 50.1 | 6.0 / 16.1 / 11.1 |

Designs with a spring store energy before the jump, so the power limit does not apply to them.

| Case | Spring energy at the crouch [J] | Left at take-off [J] | Released [J] | Motor work [J] | Kinetic energy at take-off [J] |
|---|---|---|---|---|---|
| Four-bar + spring | 6.409 | 1.947 | 4.462 | 0.002 | 3.811 |

## 3. What stops each design from being better

Active limits: less than 2 % room left (margins on the scale of the violations; 0 = exactly at the limit).

| Case | Active limits | Margins |
|---|---|---|
| Single link (no size limit) | ground | C0 +2.404, C2 +1.000, C5 +2.212, C6 +0.000, C7 +0.443 |
| Four-bar, max jump | transmission angle, size box, ground | C0 +6.004, C2 +0.003, C3 +0.000, C4 +0.047, C5 +0.989, C6 +0.002, C7 +0.459 |
| Four-bar, max force | transmission angle, foot slide | C0 +6.185, C2 +0.004, C3 +0.026, C4 +0.000, C5 +0.185, C6 +0.317, C7 +0.904 |
| Six-bar, max jump | size box, foot slide, ground | C0 +6.229, C2 +0.170, C3 +0.004, C4 +0.000, C5 +4.205, C6 +0.000, C7 +0.497 |
| Four-bar + spring | foot slide, ground, motor holding torque | C0 +8.358, C2 +0.818, C3 +0.093, C4 +0.001, C5 +0.193, C6 +0.003, C7 +0.006 |
| Four-bar, size x0.5 | size box, ground | C0 +3.206, C2 +0.046, C3 +0.000, C4 +0.046, C5 +1.818, C6 +0.002, C7 +0.580 |
| Four-bar, size x0.75 | size box, foot slide, ground | C0 +4.763, C2 +0.089, C3 +0.001, C4 +0.006, C5 +1.088, C6 +0.001, C7 +0.522 |
| Four-bar, size x1.25 | transmission angle, size box, foot slide, ground | C0 +6.273, C2 +0.012, C3 +0.003, C4 +0.006, C5 +1.399, C6 +0.009, C7 +0.493 |
| Four-bar, size x1.5 | transmission angle, ground | C0 +6.155, C2 +0.001, C3 +0.042, C4 +0.038, C5 +1.536, C6 +0.001, C7 +0.456 |

## 4. Size of the leg (fourbar, box and length ranges scaled)

| Size scale | Box [mm] | Jump height [mm] | Rise while pushing [mm] | Ideal, same rise [mm] | Design / ideal | Power limit [mm] | Leg mass [kg] |
|---|---|---|---|---|---|---|---|
| 0.50 | 75 x 150 | 38.6 | 83.5 | 38.8 | 99.7 % | 50.5 | 0.024 |
| 0.75 | 112 x 225 | 42.6 | 128.2 | 42.8 | 99.6 % | 49.4 | 0.035 |
| 1.00 | 150 x 300 | 43.9 | 162.0 | 44.0 | 99.8 % | 48.3 | 0.047 |
| 1.25 | 188 x 375 | 44.0 | 173.5 | 44.1 | 99.7 % | 47.8 | 0.053 |
| 1.50 | 225 x 450 | 44.0 | 172.6 | 44.2 | 99.6 % | 48.0 | 0.051 |

## 5. Verification of the optimized designs

| Case | Seeds within 1 % of the best | Spread between seeds | Change with 100x tighter tolerance | Energy balance error / motor work | Evaluations | Time [s] |
|---|---|---|---|---|---|---|
| Single link (no size limit) | 5 of 5 | 0.00 % | 4.8e-07 % | 1.1e-12 | 37755 | 190 |
| Four-bar, max jump | 4 of 5 | 24.95 % | 6.7e-09 % | 3.0e-12 | 452250 | 978 |
| Four-bar, max force | 4 of 5 | 1.10 % | 1.0e-05 % | 1.6e-13 | 452250 | 812 |
| Six-bar, max jump | 3 of 5 | 14.07 % | 1.3e-08 % | 1.0e-12 | 1533825 | 2884 |
| Four-bar + spring | 1 of 5 | 9.36 % | 1.5e-07 % | 6.3e-09 | 542700 | 1284 |
| Four-bar, size x0.5 | 2 of 3 | 2.22 % | 7.1e-09 % | 7.6e-12 | 271350 | 717 |
| Four-bar, size x0.75 | 3 of 3 | 0.49 % | 1.6e-08 % | 1.1e-12 | 271350 | 682 |
| Four-bar, size x1.25 | 3 of 3 | 0.18 % | 1.8e-08 % | 2.4e-12 | 271350 | 636 |
| Four-bar, size x1.5 | 3 of 3 | 0.10 % | 1.2e-08 % | 6.8e-13 | 271350 | 622 |

Total computation time: 8810 s on 16 worker processes.
