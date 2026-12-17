# Design study results

Motor: stall torque 2.0 N m, no-load speed 20.0 rad/s (peak power 10.0 W). Trunk 1.0 kg, links 0.1 kg/m.

Jump height = rise of the centre of mass after take-off (the ballistic part of the jump; how high the foot clears the ground also depends on how the leg is held in flight).

## 1. Jump

| Case | Jump height [mm] | Rise while pushing [mm] | Take-off speed [m/s] | Push time [ms] | Motor work [J] | Peak ground force [N] | Static foot force, start / smallest [N] | Push ends by |
|---|---|---|---|---|---|---|---|---|
| Single link (no size limit) | 34.5 | 95.8 | 0.823 | 193 | 1.298 | 17.8 | 17.7 / 17.7 | stroke_end |
| Four-bar, max jump | 43.9 | 162.0 | 0.928 | 214 | 2.123 | 108.9 | 201.1 / 18.7 | stroke_end |
| Four-bar, max force | 4.0 | 33.8 | 0.279 | 119 | 0.393 | 246.6 | 277.7 / 102.6 | stroke_end |
| Six-bar, max jump | 42.7 | 171.8 | 0.915 | 228 | 2.260 | 70.5 | 76.9 / 20.5 | stroke_end |
| Four-bar + spring | 377.7 | 45.3 | 2.722 | 25 | 0.002 | 625.3 | 335.4 / 90.2 | stroke_end |
| Four-bar + spring, braking motor | 291.6 | 159.6 | 2.392 | 127 | 0.365 | 33.5 | 10.8 / 10.8 | stroke_end |
| Four-bar, margins on every limit | 41.5 | 122.0 | 0.902 | 170 | 1.685 | 113.0 | 143.9 / 21.8 | stroke_end |

## 2. Against the point-mass theory (same mass, same rise while pushing)

Ideal: best possible transmission (motor kept at half its no-load speed). Constant ratio: best gear-and-rack drive. Power limit: no transmission and no stroke can do better. See linkjump/theory.py.

| Case | Jump height [mm] | Constant ratio [mm] | Ideal transmission [mm] | Design / ideal | Power limit [mm] | Leverage start / mean / end [mm/rad] |
|---|---|---|---|---|---|---|
| Single link (no size limit) | 34.5 | 39.6 | 41.1 | 84.0 % | 51.8 | 113.0 / 93.8 / 59.0 |
| Four-bar, max jump | 43.9 | 43.0 | 44.0 | 99.8 % | 48.3 | 9.9 / 77.1 / 107.0 |
| Four-bar, max force | 4.0 | 25.5 | 26.8 | 14.8 % | 47.6 | 7.2 / 15.7 / 15.3 |
| Six-bar, max jump | 42.7 | 42.2 | 43.0 | 99.2 % | 46.5 | 26.0 / 79.2 / 94.8 |
| Four-bar + spring | 377.7 | 29.7 | 31.1 | n/a (spring) | 50.1 | 6.0 / 16.1 / 11.1 |
| Four-bar + spring, braking motor | 291.6 | 42.9 | 43.9 | n/a (spring) | 48.3 | 185.1 / 108.8 / 111.0 |
| Four-bar, margins on every limit | 41.5 | 40.4 | 41.6 | 99.7 % | 48.4 | 13.9 / 72.6 / 90.8 |

Designs with a spring store energy before the jump, so the power limit does not apply to them.

| Case | Spring energy at the crouch [J] | Left at take-off [J] | Released [J] | Motor work [J] | Kinetic energy at take-off [J] |
|---|---|---|---|---|---|
| Four-bar + spring | 6.409 | 1.947 | 4.462 | 0.002 | 3.811 |
| Four-bar + spring, braking motor | 9.042 | 4.718 | 4.324 | 0.365 | 2.994 |

## 3. What stops each design from being better

Active limits: less than 2 % room left (margins on the scale of the violations; 0 = exactly at the limit).

| Case | Active limits | Margins |
|---|---|---|
| Single link (no size limit) | ground | C0 +2.405, C2 +1.000, C5a +2.212, C5b +10.800, C6 +0.000, C7 +0.443 |
| Four-bar, max jump | transmission angle, size box, ground | C0 +6.004, C2 +0.003, C3 +0.000, C4 +0.047, C5a +4.570, C5b +0.989, C6 +0.002, C7 +0.459 |
| Four-bar, max force | transmission angle, foot slide | C0 +6.185, C2 +0.004, C3 +0.026, C4 +0.000, C5a +0.185, C5b +0.440, C6 +0.317, C7 +0.904 |
| Six-bar, max jump | size box, foot slide, ground | C0 +6.229, C2 +0.170, C3 +0.004, C4 +0.000, C5a +4.937, C5b +4.205, C6 +0.000, C7 +0.497 |
| Four-bar + spring | foot slide, ground, motor holding torque | C0 +8.358, C2 +0.818, C3 +0.093, C4 +0.001, C5a +0.542, C5b +0.193, C6 +0.003, C7 +0.006 |
| Four-bar + spring, braking motor | size box, ground, motor holding torque | C0 +3.892, C2 +0.022, C3 +0.002, C4 +0.135, C5a +4.462, C5b +17.607, C6 +0.001, C7 +0.007 |
| Four-bar, margins on every limit | size box, foot slide, ground | C0 +4.598, C2 +0.032, C3 +0.001, C4 +0.000, C5a +3.196, C5b +0.069, C6 +0.004, C7 +0.540 |
| Four-bar, size x0.5 | size box, ground | C0 +3.206, C2 +0.046, C3 +0.000, C4 +0.046, C5a +1.818, C5b +2.830, C6 +0.002, C7 +0.580 |
| Four-bar, size x0.75 | size box, foot slide, ground | C0 +4.763, C2 +0.089, C3 +0.001, C4 +0.006, C5a +3.360, C5b +1.088, C6 +0.001, C7 +0.522 |
| Four-bar, size x1.25 | transmission angle, size box, foot slide, ground | C0 +6.273, C2 +0.012, C3 +0.003, C4 +0.006, C5a +4.998, C5b +1.399, C6 +0.009, C7 +0.493 |
| Four-bar, size x1.5 | transmission angle, ground | C0 +6.155, C2 +0.001, C3 +0.042, C4 +0.038, C5a +4.955, C5b +1.536, C6 +0.001, C7 +0.456 |

## 4. Size of the leg (four-bar, box and length ranges scaled)

| Size scale | Box [mm] | Jump height [mm] | Rise while pushing [mm] | Ideal, same rise [mm] | Design / ideal | Power limit [mm] | Leg mass [kg] |
|---|---|---|---|---|---|---|---|
| 0.50 | 75 x 150 | 38.6 | 83.5 | 38.8 | 99.7 % | 50.5 | 0.024 |
| 0.75 | 112 x 225 | 42.6 | 128.2 | 42.8 | 99.6 % | 49.4 | 0.035 |
| 1.00 | 150 x 300 | 43.9 | 162.0 | 44.0 | 99.8 % | 48.3 | 0.047 |
| 1.25 | 188 x 375 | 44.0 | 173.5 | 44.1 | 99.7 % | 47.8 | 0.053 |
| 1.50 | 225 x 450 | 44.0 | 172.6 | 44.2 | 99.6 % | 48.0 | 0.051 |

## 5. Design limits (four-bar, one limit changed at a time)

Main case: slide_ratio = 0.1, transmission_min_deg = 30.

| Case | Changed limit | Jump height [mm] | Rise while pushing [mm] | Design / ideal | Active limits |
|---|---|---|---|---|---|
| Four-bar, max jump | none (main case) | 43.9 | 162.0 | 99.8 % | transmission angle, size box, ground |
| Four-bar, transmission angle >= 20 deg | transmission_min_deg = 20 | 44.1 | 172.0 | 99.2 % | transmission angle, size box, ground |
| Four-bar, transmission angle >= 25 deg | transmission_min_deg = 25 | 44.0 | 166.4 | 99.7 % | transmission angle, size box, ground |
| Four-bar, transmission angle >= 35 deg | transmission_min_deg = 35 | 43.7 | 159.1 | 100.0 % | size box, ground |
| Four-bar, transmission angle >= 40 deg | transmission_min_deg = 40 | 43.5 | 156.1 | 100.0 % | transmission angle, size box, ground |
| Four-bar, foot slide <= 5 % | slide_ratio = 0.05 | 43.1 | 148.5 | 99.5 % | size box, foot slide, ground |
| Four-bar, foot slide <= 20 % | slide_ratio = 0.2 | 43.9 | 162.9 | 99.7 % | transmission angle, size box, ground |

## 6. Motor model: free-wheeling or braking above the no-load speed

The model lets the motor free-wheel above its no-load speed (as with an overrunning clutch). A DC motor that stays connected brakes there instead. Every design simulated with both:

| Case | Optimized with | Highest motor speed [rad/s] | Jump, free-wheeling motor [mm] | Jump, braking motor [mm] |
|---|---|---|---|---|
| Single link (no size limit) | free-wheeling motor | 14.0 | 34.5 | 34.5 |
| Four-bar, max jump | free-wheeling motor | 12.7 | 43.9 | 43.9 |
| Four-bar, max force | free-wheeling motor | 18.8 | 4.0 | 4.0 |
| Six-bar, max jump | free-wheeling motor | 10.1 | 42.7 | 42.7 |
| Four-bar + spring | free-wheeling motor | 252.2 | 377.7 | 20.6 |
| Four-bar + spring, braking motor | braking motor | 24.8 | 313.6 | 291.6 |
| Four-bar, margins on every limit | free-wheeling motor | 12.8 | 41.5 | 41.5 |

## 7. Manufacturing errors

200 legs per design with every length off by up to +-0.5 mm and every angle by up to +-1 deg (uniform, independent). Limits are those of the stated problem (a case's own stricter limits are not applied).

| Case | Nominal jump [mm] | Mean +- std [mm] | 5th percentile [mm] | Meet all limits | Cannot be built | Limits exceeded: how often, worst case |
|---|---|---|---|---|---|---|
| Single link (no size limit) | 34.5 | 34.5 +- 0.1 | 34.3 | 54 % | 0 % | ground 46 %, 1.95 mm |
| Four-bar, max jump | 43.9 | 43.9 +- 0.1 | 43.7 | 20 % | 0 % | transmission angle 59 %, 7.03 deg; size box 52 %, 0.45 mm; ground 44 %, 10.48 mm; foot slide 22 %, 2.73 mm |
| Six-bar, max jump | 42.7 | 42.7 +- 0.1 | 42.5 | 29 % | 0 % | size box 21 %, 2.80 mm; foot slide 48 %, 6.86 mm; ground 47 %, 6.77 mm |
| Four-bar + spring | 377.7 | 377.8 +- 1.3 | 375.5 | 48 % | 0 % | foot slide 48 %, 1.17 mm; ground 3 %, 0.16 mm |
| Four-bar + spring, braking motor | 291.6 | 291.4 +- 1.4 | 289.0 | 10 % | 0 % | transmission angle 58 %, 6.01 deg; foot slide 14 %, 6.79 mm; ground 46 %, 13.09 mm; size box 1 %, 0.70 mm; motor holding torque 32 %, 0.07 N m |
| Four-bar, margins on every limit | 41.5 | 41.5 +- 0.1 | 41.2 | 100 % | 0 % | none |
| Four-bar, transmission angle >= 35 deg | 43.7 | 43.7 +- 0.1 | 43.5 | 27 % | 0 % | size box 44 %, 3.70 mm; ground 43 %, 4.94 mm; foot slide 38 %, 3.16 mm |
| Four-bar, transmission angle >= 40 deg | 43.5 | 43.5 +- 0.1 | 43.3 | 42 % | 0 % | size box 40 %, 1.50 mm; ground 45 %, 5.18 mm; foot slide 2 %, 0.53 mm; minimum leverage 5 %, 0.79 mm/rad |

Sensitivity of the jump height (central differences): mm of jump per mm of length, or per degree of angle. Largest first.

| Case | Most sensitive variables |
|---|---|
| Single link (no size limit) | crank_start -0.213, crank_length +0.000, crank_travel -0.000 |
| Four-bar, max jump | crank_length +0.262, rocker_length -0.210, coupler_length -0.202, rocker_pivot_x +0.166 |
| Six-bar, max jump | link6_length -0.189, crank_length +0.188, attach_y +0.164, link6_pivot_x -0.127 |
| Four-bar + spring | spring_preload +1.513, crank_length -1.199, rocker_length -1.038, crank_start +0.988 |
| Four-bar + spring, braking motor | coupler_length -2.202, crank_travel +1.579, spring_preload +1.150, rocker_pivot_y -1.064 |
| Four-bar, margins on every limit | coupler_length -0.213, rocker_pivot_y -0.182, crank_length +0.181, crank_travel -0.128 |
| Four-bar, transmission angle >= 35 deg | crank_length +0.188, coupler_length -0.156, rocker_length -0.131, rocker_pivot_x -0.116 |
| Four-bar, transmission angle >= 40 deg | crank_length +0.167, coupler_length -0.118, rocker_length -0.103, rocker_pivot_x +0.083 |

Worst case (tolerance stack-up): every error at the end of its band that hurts the limit most. Linear prediction of that corner, checked by simulating it; for designs with at most 10 perturbed variables all 2^n corners are checked too. Room left before each limit (negative: exceeded). Random samples rarely hit these corners.

| Case | Corners | Jump at its worst corner [mm] | transmission angle | size box | foot slide | minimum leverage | ground | motor holding torque |
|---|---|---|---|---|---|---|---|---|
| Single link (no size limit) | 8 | 34.2 (nominal 34.5) | +60.00 -> +60.00 deg | n/a | n/a | +54.00 -> +50.36 mm/rad | +0.00 -> -1.98 mm (4 broken) | +0.89 -> +0.88 N m |
| Four-bar, max jump | 512 | 43.3 (nominal 43.9) | +0.11 -> -10.80 deg (336 broken) | +0.05 -> -0.45 mm (256 broken) | +1.41 -> -7.98 mm (230 broken) | +4.94 -> -2.29 mm/rad (60 broken) | +0.62 -> -17.31 mm (250 broken) | +0.92 -> +0.85 N m |
| Six-bar, max jump | linear only | 40.9 (nominal 42.7) | +5.80 -> -4.89 deg | +1.21 -> -8.45 mm | +0.00 -> -15.95 mm | +21.02 -> +13.47 mm/rad | +0.07 -> -19.84 mm | +0.99 -> +0.91 N m |
| Four-bar + spring | 1024 | 372.2 (nominal 377.7) | +35.38 -> +32.98 deg | +28.03 -> +27.53 mm | +0.04 -> -1.55 mm (508 broken) | +0.96 -> -0.02 mm/rad (4 broken) | +1.00 -> -1.18 mm (136 broken) | +0.01 -> -0.00 N m (38 broken) |
| Four-bar + spring, braking motor | 1024 | 284.2 (nominal 291.6) | +0.72 -> -12.43 deg (704 broken) | +0.74 -> -3.13 mm (126 broken) | +4.04 -> -16.50 mm (290 broken) | +88.04 -> +82.83 mm/rad | +0.24 -> -25.12 mm (508 broken) | +0.01 -> -0.13 N m (398 broken) |
| Four-bar, margins on every limit | 512 | 40.8 (nominal 41.5) | +13.70 -> +7.38 deg | +6.39 -> +5.89 mm | +8.83 -> +3.19 mm | +8.90 -> +3.71 mm/rad | +19.07 -> +8.83 mm | +1.08 -> +1.04 N m |
| Four-bar, transmission angle >= 35 deg | 512 | 43.2 (nominal 43.7) | +5.96 -> -1.08 deg (16 broken) | +0.23 -> -5.72 mm (239 broken) | +0.60 -> -3.75 mm (194 broken) | +10.59 -> +5.03 mm/rad | +0.43 -> -11.55 mm (246 broken) | +0.99 -> +0.94 N m |
| Four-bar, transmission angle >= 40 deg | 512 | 43.0 (nominal 43.5) | +10.02 -> +5.72 deg | +0.15 -> -2.83 mm (264 broken) | +1.87 -> -1.70 mm (92 broken) | +2.50 -> -2.59 mm/rad (140 broken) | +0.33 -> -8.66 mm (244 broken) | +1.06 -> +1.03 N m |

## 8. Verification of the optimized designs

| Case | Seeds within 1 % of the best | Spread between seeds | Change with 100x tighter tolerance | Energy balance error / motor work | Evaluations | Time [s] |
|---|---|---|---|---|---|---|
| Single link (no size limit) | 5 of 5 | 0.00 % | 4.6e-07 % | 7.4e-12 | 38070 | 206 |
| Four-bar, max jump | 4 of 5 | 24.95 % | 6.7e-09 % | 3.0e-12 | 452250 | 817 |
| Four-bar, max force | 4 of 5 | 1.10 % | 1.0e-05 % | 1.6e-13 | 452250 | 670 |
| Six-bar, max jump | 3 of 5 | 14.07 % | 1.3e-08 % | 1.0e-12 | 1533825 | 2229 |
| Four-bar + spring | 1 of 5 | 9.36 % | 1.5e-07 % | 6.3e-09 | 542700 | 922 |
| Four-bar + spring, braking motor | 2 of 3 | 4.77 % | 1.8e-08 % | 2.4e-11 | 325620 | 500 |
| Four-bar, margins on every limit | 3 of 3 | 0.08 % | 1.0e-08 % | 2.8e-12 | 271350 | 454 |
| Four-bar, size x0.5 | 2 of 3 | 2.22 % | 7.1e-09 % | 7.6e-12 | 271350 | 485 |
| Four-bar, size x0.75 | 3 of 3 | 0.49 % | 1.6e-08 % | 1.1e-12 | 271350 | 459 |
| Four-bar, size x1.25 | 3 of 3 | 0.18 % | 1.8e-08 % | 2.4e-12 | 271350 | 474 |
| Four-bar, size x1.5 | 3 of 3 | 0.10 % | 1.2e-08 % | 6.8e-13 | 271350 | 461 |
| Four-bar, transmission angle >= 20 deg | 3 of 3 | 0.53 % | 3.7e-09 % | 9.2e-13 | 271350 | 463 |
| Four-bar, transmission angle >= 25 deg | 3 of 3 | 0.18 % | 4.9e-08 % | 2.3e-12 | 271350 | 480 |
| Four-bar, transmission angle >= 35 deg | 3 of 3 | 0.11 % | 3.0e-08 % | 2.8e-12 | 271350 | 510 |
| Four-bar, transmission angle >= 40 deg | 3 of 3 | 0.07 % | 4.1e-08 % | 1.2e-12 | 271350 | 518 |
| Four-bar, foot slide <= 5 % | 3 of 3 | 0.21 % | 2.0e-08 % | 9.1e-13 | 271350 | 478 |
| Four-bar, foot slide <= 20 % | 3 of 3 | 0.15 % | 7.6e-08 % | 2.8e-12 | 271350 | 547 |

Total computation time: 10679 s on 16 worker processes.
