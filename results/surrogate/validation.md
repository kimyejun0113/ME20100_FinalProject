# Surrogate models of the optimized four-bar

Training robots: 24. Error = relative error of the predicted jump height against the best optimized four-bar of each robot.

## Accuracy on robots the models have not seen

| Model | Train: mean / max | Test (inside the ranges): mean / max | Extrapolation: mean / max | Fit time | Prediction time |
|---|---|---|---|---|---|
| theory only: power limit (no data) | 53.7 % / 253.5 % | 62.8 % / 203.4 % | 81.5 % / 210.3 % | 0 ms | 0.00 ms |
| physics, calibrated on the study's one robot | 2.7 % / 12.1 % | 2.7 % / 6.1 % | 5.3 % / 18.6 % | 0 ms | 0.47 ms |
| physics-based (3 constants) | 1.2 % / 4.4 % | 1.7 % / 3.6 % | 3.2 % / 11.6 % | 240 ms | 0.40 ms |
| power law (5 coefficients) | 11.1 % / 35.9 % | 13.7 % / 31.8 % | 19.9 % / 30.3 % | 0 ms | 0.00 ms |
| quadratic in log inputs (15 coefficients) | 1.2 % / 3.8 % | 1.6 % / 3.1 % | 2.9 % / 6.9 % | 0 ms | 0.01 ms |
| neural network (8 tanh, ensemble of 5) | 0.4 % / 1.6 % | 1.2 % / 2.6 % | 3.5 % / 9.1 % | 6036 ms | 0.06 ms |

Physics-based model constants (fitted to the training robots): mu = 0.0419 kg, c_box = 147 mm, c_crank = 1.67 rad, eta = 1.013.

| Set | Stroke predicted by the physics model: mean / max error |
|---|---|
| extrapolation | 12.4 % / 79.9 % |
| test | 17.2 % / 38.7 % |
| train | 10.8 % / 31.2 % |

## Cost and reliability of the reference data

89 optimizations, 1031 s each on one process (16 at a time), 25.5 hours of process time in all.

Seeds: 40 robots with two or more seeds. The seeds agree within 1 % for 18, within 3 % for 26; for 8 they are more than 10 % apart (largest 56 %). 17 of 86 runs ended more than 3 % below the best run of their robot (stopped in a local optimum).

Detection by the physics model (run below 96.4 % of the prediction): 15 of the 17 stuck runs flagged, 5 good runs flagged by mistake.

The baseline robot (the study's) optimized three times, one seed each: 32.23, 43.56, 43.55 mm (study, five seeds of the full optimizer: 43.90 mm).

## Every robot

| Set | Stall torque [N m] | No-load speed [rad/s] | Trunk mass [kg] | Size | Seeds | Optimized jump [mm] | theory only: power limit [mm] | physics, calibrated on the study's one robot [mm] | physics-based [mm] | power law [mm] | quadratic in log inputs [mm] | neural network [mm] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| train | 1.08 | 13.5 | 0.61 | 0.64 | 2 | 16.8 | 18.9 | 16.8 | 17.0 | 15.5 | 16.8 | 16.8 |
| train | 3.45 | 19.8 | 0.79 | 0.66 | 4 | 101.2 | 244.8 | 106.3 | 103.7 | 113.0 | 103.2 | 101.9 |
| train | 1.51 | 25.5 | 1.61 | 0.74 | 2 | 17.4 | 18.9 | 17.7 | 17.4 | 16.4 | 17.6 | 17.4 |
| train | 2.73 | 31.9 | 1.54 | 1.29 | 2 | 72.9 | 106.7 | 81.0 | 73.8 | 68.1 | 74.1 | 73.6 |
| train | 2.55 | 23.6 | 1.20 | 1.02 | 2 | 62.8 | 83.6 | 63.6 | 62.3 | 54.1 | 61.5 | 62.6 |
| train | 3.83 | 22.3 | 1.47 | 1.16 | 2 | 81.8 | 112.1 | 81.9 | 80.3 | 71.0 | 81.0 | 81.4 |
| train | 3.72 | 25.0 | 0.77 | 0.90 | 2 | 172.8 | 489.3 | 174.1 | 169.6 | 200.6 | 173.9 | 173.1 |
| train | 2.42 | 38.8 | 1.75 | 0.77 | 2 | 61.7 | 94.7 | 65.5 | 62.2 | 56.5 | 61.4 | 61.8 |
| train | 3.27 | 11.4 | 1.85 | 0.70 | 2 | 12.9 | 13.4 | 12.8 | 13.0 | 13.3 | 13.1 | 12.9 |
| train | 2.00 | 14.1 | 1.03 | 0.75 | 2 | 22.6 | 25.2 | 22.6 | 22.9 | 20.6 | 22.3 | 22.5 |
| train | 1.19 | 27.7 | 0.59 | 1.06 | 2 | 67.1 | 102.8 | 70.3 | 68.1 | 59.8 | 67.5 | 67.3 |
| train | 2.09 | 10.4 | 1.16 | 0.61 | 2 | 10.9 | 11.5 | 10.9 | 11.1 | 11.2 | 10.7 | 11.0 |
| train | 1.84 | 13.2 | 0.66 | 0.94 | 2 | 36.5 | 44.9 | 36.7 | 37.0 | 32.7 | 36.0 | 36.5 |
| train | 1.21 | 34.2 | 0.91 | 1.23 | 2 | 48.9 | 68.4 | 54.8 | 48.3 | 45.7 | 49.0 | 48.9 |
| train | 1.27 | 30.3 | 0.52 | 0.69 | 2 | 88.9 | 185.1 | 90.2 | 88.4 | 85.9 | 88.7 | 88.8 |
| train | 1.41 | 15.5 | 1.91 | 0.97 | 2 | 4.3 | 4.4 | 4.2 | 4.2 | 5.8 | 4.2 | 4.3 |
| train | 1.64 | 17.6 | 1.33 | 1.18 | 2 | 14.6 | 15.4 | 14.2 | 14.3 | 15.4 | 14.9 | 14.3 |
| train | 1.01 | 18.8 | 1.07 | 1.40 | 2 | 9.7 | 10.3 | 9.1 | 9.3 | 11.4 | 9.5 | 9.8 |
| train | 1.74 | 20.2 | 0.72 | 1.32 | 2 | 59.4 | 79.5 | 60.6 | 59.6 | 53.0 | 60.1 | 59.7 |
| train | 2.35 | 10.9 | 0.84 | 1.03 | 2 | 26.6 | 30.4 | 26.5 | 27.0 | 25.4 | 26.7 | 26.7 |
| train | 2.93 | 37.5 | 0.68 | 1.13 | 2 | 246.7 | 872.2 | 254.3 | 247.4 | 314.7 | 245.3 | 244.0 |
| train | 2.23 | 29.0 | 0.55 | 0.83 | 2 | 156.2 | 452.9 | 158.3 | 154.4 | 179.4 | 155.2 | 156.1 |
| train | 1.42 | 12.3 | 0.98 | 0.82 | 2 | 9.9 | 10.4 | 9.6 | 9.8 | 10.7 | 10.2 | 9.9 |
| train | 3.09 | 15.9 | 1.34 | 0.86 | 2 | 37.8 | 44.1 | 37.8 | 37.8 | 33.2 | 37.2 | 37.7 |
| test | 3.14 | 16.7 | 0.72 | 0.91 | 2 | 95.1 | 175.7 | 98.4 | 96.8 | 92.8 | 95.0 | 97.6 |
| test | 2.70 | 18.9 | 0.86 | 0.98 | 2 | 78.3 | 117.8 | 78.7 | 77.8 | 69.4 | 76.8 | 79.0 |
| test | 3.47 | 25.5 | 0.62 | 1.24 | 2 | 225.1 | 683.0 | 232.3 | 227.1 | 269.9 | 232.0 | 226.8 |
| test | 1.43 | 34.7 | 0.58 | 0.63 | 2 | 102.4 | 239.8 | 101.7 | 99.3 | 103.5 | 100.5 | 100.0 |
| test | 1.76 | 10.6 | 1.34 | 1.10 | 2 | 6.2 | 6.5 | 6.0 | 6.1 | 8.0 | 6.4 | 6.1 |
| test | 2.24 | 21.9 | 1.64 | 0.69 | 2 | 26.5 | 29.6 | 26.5 | 26.3 | 23.3 | 26.2 | 26.2 |
| test | 1.10 | 13.9 | 1.12 | 1.33 | 2 | 5.9 | 6.2 | 5.5 | 5.7 | 7.8 | 5.9 | 5.9 |
| test | 1.22 | 32.4 | 1.80 | 0.76 | 2 | 14.5 | 15.9 | 15.1 | 14.3 | 14.3 | 14.4 | 14.5 |
| extrapolation | 0.70 | 20.0 | 1.00 | 1.00 | 2 | 6.2 | 6.5 | 5.9 | 6.0 | 7.4 | 6.2 | 6.2 |
| extrapolation | 6.00 | 20.0 | 1.00 | 1.00 | 2 | 175.1 | 476.7 | 182.2 | 177.5 | 207.8 | 187.1 | 181.9 |
| extrapolation | 2.00 | 7.0 | 1.00 | 1.00 | 2 | 6.1 | 6.5 | 5.9 | 6.1 | 8.0 | 6.1 | 6.3 |
| extrapolation | 2.00 | 60.0 | 1.00 | 1.00 | 4 | 153.6 | 476.7 | 182.2 | 171.4 | 192.4 | 159.5 | 167.6 |
| extrapolation | 2.00 | 20.0 | 0.35 | 1.00 | 4 | 148.1 | 432.3 | 159.0 | 156.5 | 177.1 | 155.3 | 156.0 |
| extrapolation | 2.00 | 20.0 | 3.00 | 1.00 | 2 | 5.8 | 5.9 | 5.7 | 5.8 | 7.5 | 5.7 | 5.8 |
| extrapolation | 2.00 | 20.0 | 1.00 | 0.45 | 2 | 36.8 | 53.0 | 37.2 | 36.6 | 32.7 | 35.7 | 35.6 |
| extrapolation | 2.00 | 20.0 | 1.00 | 1.70 | 2 | 43.7 | 53.0 | 44.3 | 42.7 | 41.5 | 45.0 | 44.2 |
