## Signal (cruise gait, left blade, mid-chord)

| segment | p2p Pa | sens Pa/(m/s) | err diff | err abs2 | err abs1 |
|---|---|---|---|---|---|
| 1 | 200 | 255 | 3.2 | 8.5 | 17.5 |
| 2 | 260 | 290 | 3.3 | 10.5 | 20.5 |
| 3 | 330 | 320 | 3.5 | 13.3 | 24.1 |
| 4 | 424 | 333 | 3.7 | 16.4 | 28.0 |
| 5 | 529 | 334 | 4.2 | 20.5 | 32.4 |
| 6 | 649 | 317 | 4.7 | 24.8 | 37.3 |
| 7 | 774 | 338 | 5.0 | 30.0 | 42.9 |
| 8 | 912 | 384 | 5.3 | 36.7 | 48.5 |
| 9 | 1182 | 385 | 6.1 | 45.1 | 57.6 |

## Estimation, ridge (test R2 / OOD R2; RMSE in target units)

| features | v_water | v_lat | v_end | thrust_L | thrust_R | load_L | load_R | log_k | log_drag |
|---|---|---|---|---|---|---|---|---|---|
| proprio | 0.97 / 0.95 (0.00552) | 0.80 / 0.81 (0.00159) | 0.93 / 0.94 (0.00896) | 1.00 / 1.00 (0.0242) | 1.00 / 1.00 (0.0237) | 1.00 / 1.00 (0.0249) | 1.00 / 1.00 (0.0246) | 0.60 / 0.76 (0.188) | 0.80 / 0.91 (0.0887) |
| both:ideal | 0.98 / 0.98 (0.00379) | 0.93 / 0.93 (0.000953) | 0.93 / 0.96 (0.00928) | 1.00 / 1.00 (0.0261) | 1.00 / 1.00 (0.0253) | 1.00 / 1.00 (0.0133) | 1.00 / 1.00 (0.0131) | 0.72 / 0.81 (0.157) | 0.88 / 0.97 (0.0668) |
| both:diff | 0.99 / 0.99 (0.00312) | 0.90 / 0.91 (0.0011) | 0.95 / 0.97 (0.00794) | 1.00 / 1.00 (0.0208) | 1.00 / 1.00 (0.0201) | 1.00 / 1.00 (0.0131) | 1.00 / 1.00 (0.0134) | 0.69 / 0.85 (0.166) | 0.91 / 0.95 (0.0605) |
| both:abs2 | 0.99 / 0.99 (0.00344) | 0.85 / 0.86 (0.0014) | 0.95 / 0.97 (0.00742) | 1.00 / 1.00 (0.0208) | 1.00 / 1.00 (0.0202) | 1.00 / 1.00 (0.0143) | 1.00 / 1.00 (0.0144) | 0.72 / 0.86 (0.156) | 0.89 / 0.95 (0.0664) |
| both:abs1 | 0.98 / 0.98 (0.00382) | 0.64 / 0.65 (0.00214) | 0.95 / 0.97 (0.0075) | 1.00 / 1.00 (0.0223) | 1.00 / 1.00 (0.0219) | 1.00 / 1.00 (0.0187) | 1.00 / 1.00 (0.0168) | 0.91 / 0.87 (0.0899) | 0.86 / 0.94 (0.0746) |
| press:ideal | 0.98 / 0.97 (0.00381) | 0.94 / 0.94 (0.000903) | 0.94 / 0.96 (0.00843) | 0.98 / 0.98 (0.0557) | 0.99 / 0.98 (0.0543) | 1.00 / 1.00 (0.0204) | 1.00 / 1.00 (0.0201) | 0.61 / 0.72 (0.184) | 0.71 / 0.89 (0.105) |
| press:diff | 0.99 / 0.98 (0.00339) | 0.92 / 0.92 (0.000998) | 0.95 / 0.97 (0.00769) | 0.99 / 0.98 (0.0497) | 0.99 / 0.98 (0.0489) | 1.00 / 1.00 (0.0175) | 1.00 / 1.00 (0.0181) | 0.67 / 0.78 (0.17) | 0.80 / 0.90 (0.088) |

## Estimation, mlp (test R2 / OOD R2; RMSE in target units)

| features | v_water | v_lat | v_end | thrust_L | thrust_R | load_L | load_R | log_k | log_drag |
|---|---|---|---|---|---|---|---|---|---|
| proprio | 0.83 / 0.75 (0.0122) | -0.38 / -0.32 (0.00418) | 0.84 / 0.82 (0.0138) | 0.87 / 0.86 (0.161) | 0.89 / 0.89 (0.148) | 0.88 / 0.89 (0.434) | 0.93 / 0.91 (0.327) | -0.26 / 0.06 (0.333) | 0.31 / 0.55 (0.163) |
| both:ideal | 0.86 / 0.84 (0.0111) | -0.49 / -0.43 (0.00434) | 0.88 / 0.91 (0.0119) | 0.87 / 0.85 (0.164) | 0.85 / 0.88 (0.17) | 0.87 / 0.82 (0.454) | 0.89 / 0.86 (0.41) | -0.49 / 0.06 (0.362) | 0.44 / 0.71 (0.147) |
| both:diff | 0.86 / 0.86 (0.0112) | -0.59 / -0.48 (0.00449) | 0.89 / 0.89 (0.0117) | 0.88 / 0.85 (0.157) | 0.88 / 0.86 (0.152) | 0.86 / 0.80 (0.461) | 0.90 / 0.90 (0.386) | -0.50 / 0.03 (0.363) | 0.56 / 0.73 (0.13) |
| both:abs2 | 0.88 / 0.90 (0.01) | -0.40 / -0.69 (0.00421) | 0.85 / 0.90 (0.0134) | 0.87 / 0.87 (0.163) | 0.84 / 0.88 (0.18) | 0.87 / 0.73 (0.439) | 0.93 / 0.89 (0.321) | -0.58 / -0.06 (0.373) | 0.58 / 0.70 (0.128) |
| both:abs1 | 0.76 / 0.75 (0.0146) | -0.82 / -0.75 (0.00481) | 0.79 / 0.79 (0.0159) | 0.82 / 0.82 (0.192) | 0.78 / 0.80 (0.211) | 0.83 / 0.74 (0.515) | 0.82 / 0.82 (0.521) | 0.50 / 0.75 (0.21) | 0.18 / 0.58 (0.178) |
| press:ideal | 0.93 / 0.95 (0.00766) | 0.88 / 0.79 (0.00124) | 0.90 / 0.93 (0.0108) | 0.94 / 0.93 (0.108) | 0.94 / 0.91 (0.113) | 0.93 / 0.82 (0.33) | 0.95 / 0.93 (0.274) | 0.46 / 0.72 (0.218) | 0.65 / 0.81 (0.115) |
| press:diff | 0.92 / 0.95 (0.00836) | 0.74 / 0.71 (0.00181) | 0.93 / 0.94 (0.00933) | 0.94 / 0.93 (0.113) | 0.89 / 0.91 (0.149) | 0.94 / 0.90 (0.308) | 0.94 / 0.90 (0.292) | 0.46 / 0.71 (0.218) | 0.71 / 0.84 (0.105) |

target sd (train): v_water 0.0285, v_lat 0.0036, v_end 0.0347, thrust_L 0.53, thrust_R 0.524, load_L 1.3, load_R 1.28, log_k 0.28, log_drag 0.179

## Greedy placement (differential)

| target | proprio | +1 | +2 | +3 | +4 | sites |
|---|---|---|---|---|---|---|
| v_water | 0.924 | 0.978 | 0.981 | 0.983 | 0.984 | 1A, 1M, 6A, 1P |
| thrust_L | 0.996 | 0.996 | 0.997 | 0.997 | 0.997 | 7A, 7M, 1A, 1P |
| log_k | 0.461 | 0.504 | 0.523 | 0.542 | 0.562 | 5M, 6P, 9A, 1A |
| log_drag | 0.595 | 0.762 | 0.788 | 0.800 | 0.810 | 1A, 7A, 1M, 6A |

## abs1 / blade-stiffness check (ridge, test R2)

| features | v_water | v_lat | v_end | thrust_L | thrust_R | load_L | load_R | log_k | log_drag |
|---|---|---|---|---|---|---|---|---|---|
| proprio | 0.94 | 0.63 | 0.91 | 0.99 | 0.99 | 1.00 | 1.00 | -0.08 | 0.48 |
| + diff | 0.97 | 0.79 | 0.91 | 1.00 | 1.00 | 1.00 | 1.00 | 0.47 | 0.73 |
| + abs1 | 0.96 | 0.38 | 0.94 | 1.00 | 1.00 | 1.00 | 1.00 | 0.93 | 0.60 |
| + abs1, blade shape known | 0.96 | 0.25 | 0.92 | 1.00 | 1.00 | 1.00 | 1.00 | 0.42 | 0.59 |
| + abs1, IMU bias 2 deg | 0.92 | 0.48 | 0.89 | 1.00 | 1.00 | 1.00 | 1.00 | 0.92 | 0.46 |
| + measured blade twist | 0.95 | 0.64 | 0.91 | 0.99 | 0.99 | 1.00 | 1.00 | 0.91 | 0.54 |

## Closed loop: Hold 0.12 m/s through the water (mean +- sd over episodes)

| condition | n | rms | bias | power | ground_speed |
|---|---|---|---|---|---|
| open | 20 | 0.02361 +- 0.0053 | -0.003022 +- 0.024 | 5.648 +- 0.13 | 0.1254 +- 0.11 |
| proprio | 20 | 0.006904 +- 0.0042 | -0.00524 +- 0.0057 | 6.374 +- 2.3 | 0.1218 +- 0.11 |
| pressure | 20 | 0.004798 +- 0.0029 | -0.004268 +- 0.0026 | 6.773 +- 2.8 | 0.1227 +- 0.11 |
| oracle | 20 | 0.003623 +- 0.0031 | -0.002808 +- 0.0029 | 6.945 +- 2.9 | 0.124 +- 0.11 |

paired pressure - proprio, rms: -2.11 +- 0.56 (se, n=20)

## Closed loop: Twist scale from estimated stiffness (mean +- sd over episodes)

| condition | n | speed | power | jpm | lk_err |
|---|---|---|---|---|---|
| open | 20 | 0.1172 +- 0.024 | 5.654 +- 0.13 | 50.04 +- 8.8 | - |
| proprio | 20 | 0.1171 +- 0.024 | 5.66 +- 0.13 | 50.16 +- 8.9 | 0.1757 +- 0.12 |
| pressure | 20 | 0.1171 +- 0.024 | 5.661 +- 0.13 | 50.16 +- 8.9 | 0.1262 +- 0.14 |
| oracle | 20 | 0.1171 +- 0.024 | 5.661 +- 0.13 | 50.16 +- 8.9 | 0 +- 0 |

paired pressure - proprio, jpm: -0.000583 +- 0.0024 (se, n=20)

## Closed loop: Heading hold, one blade 2-4x stiffer (mean +- sd over episodes)

| condition | n | yaw_rms | yaw_max | cross_track_water |
|---|---|---|---|---|
| open | 20 | 9.172 +- 2.3 | 13.74 +- 3.1 | -0.5722 +- 0.15 |
| imu | 20 | 0.6596 +- 0.19 | 1.529 +- 0.53 | -0.0403 +- 0.026 |
| proprio | 20 | 1.173 +- 0.37 | 2.118 +- 0.57 | 0.006464 +- 0.024 |
| pressure | 20 | 0.723 +- 0.2 | 1.469 +- 0.39 | 0.002149 +- 0.025 |
| oracle | 20 | 0.497 +- 0.17 | 1.237 +- 0.41 | -0.01785 +- 0.024 |

paired pressure - proprio, yaw_rms: -0.45 +- 0.058 (se, n=20)

## Robustness: fluid coefficients scaled (ridge test R2)

| fluid | trained on | features | v_water | v_lat | log_k | log_drag | speed RMSE mm/s | speed bias mm/s |
|---|---|---|---|---|---|---|---|---|
| nominal (200 ep) | same fluid | proprio | 0.91 | 0.65 | 0.34 | 0.51 | - | - |
| nominal (200 ep) | same fluid | both:diff | 0.97 | 0.77 | 0.46 | 0.60 | - | - |
| all0.5 | same fluid | proprio | 0.88 | 0.64 | 0.25 | 0.16 | 10.5 | - |
| all0.5 | same fluid | both:diff | 0.97 | 0.83 | 0.69 | 0.49 | 5.3 | - |
| all0.5 | nominal fluid | proprio | -25.81 | 0.67 | -10.19 | -53.54 | 157 | -152 |
| all0.5 | nominal fluid | both:diff | -4.87 | 0.60 | -8.56 | -0.77 | 74 | -70 |
| all1.5 | same fluid | proprio | 0.90 | 0.63 | 0.05 | 0.58 | 8.8 | - |
| all1.5 | same fluid | both:diff | 0.97 | 0.70 | 0.11 | 0.78 | 5.2 | - |
| all1.5 | nominal fluid | proprio | -20.46 | 0.42 | -4.65 | -24.70 | 130 | +126 |
| all1.5 | nominal fluid | both:diff | -4.14 | 0.04 | -6.38 | 0.36 | 64 | +61 |
| lift0.5 | same fluid | proprio | 0.68 | 0.69 | 0.23 | 0.94 | 6.5 | - |
| lift0.5 | same fluid | both:diff | 0.81 | 0.79 | 0.39 | 0.96 | 5.1 | - |
| lift0.5 | nominal fluid | proprio | -188.52 | 0.61 | -29.05 | -86.58 | 158 | +151 |
| lift0.5 | nominal fluid | both:diff | -15.57 | -0.77 | -80.69 | -5.97 | 47 | +45 |
| lift1.5 | same fluid | proprio | 0.99 | 0.30 | -0.25 | 0.66 | 7.0 | - |
| lift1.5 | same fluid | both:diff | 0.99 | 0.19 | 0.13 | 0.62 | 5.4 | - |
| lift1.5 | nominal fluid | proprio | -7.66 | 0.20 | -29.62 | -102.64 | 170 | -167 |
| lift1.5 | nominal fluid | both:diff | -0.35 | -6.46 | -187.86 | -22.40 | 67 | +55 |

speed hold, fluid nominal: open 23.6 +- 5.3 mm/s, proprio 6.9 +- 4.2 mm/s, pressure 4.8 +- 2.9 mm/s, oracle 3.6 +- 3.1 mm/s
speed hold, fluid all0.5: open 23.8 +- 7.7 mm/s, proprio 46.3 +- 35.6 mm/s, pressure 46.5 +- 35.2 mm/s, oracle 3.3 +- 2.9 mm/s
speed hold, fluid all1.5: open 23.3 +- 6.2 mm/s, proprio 49.9 +- 9.8 mm/s, pressure 43.3 +- 2.2 mm/s, oracle 4.5 +- 3.9 mm/s
speed hold, fluid lift0.5: open 78.1 +- 11.0 mm/s, proprio 86.8 +- 9.9 mm/s, pressure 68.8 +- 13.7 mm/s, oracle 72.1 +- 14.9 mm/s
speed hold, fluid lift1.5: open 103.7 +- 37.1 mm/s, proprio 161.5 +- 8.4 mm/s, pressure 17.4 +- 5.5 mm/s, oracle 2.5 +- 3.4 mm/s
speed hold, fluid all0.5, estimators retrained in that fluid: open 23.8 +- 7.7 mm/s, proprio 8.8 +- 5.2 mm/s, pressure 5.1 +- 3.3 mm/s, oracle 3.3 +- 2.9 mm/s
  paired pressure - proprio: -3.7 +- 0.8 mm/s (se, n=20)
speed hold, fluid all1.5, estimators retrained in that fluid: open 23.3 +- 6.2 mm/s, proprio 8.4 +- 4.6 mm/s, pressure 4.9 +- 4.2 mm/s, oracle 4.5 +- 3.9 mm/s
  paired pressure - proprio: -3.6 +- 0.3 mm/s (se, n=20)
speed hold, fluid lift0.5, estimators retrained in that fluid: open 78.1 +- 11.0 mm/s, proprio 72.2 +- 14.6 mm/s, pressure 71.8 +- 14.9 mm/s, oracle 72.1 +- 14.9 mm/s
  paired pressure - proprio: -0.4 +- 0.1 mm/s (se, n=20)
speed hold, fluid lift1.5, estimators retrained in that fluid: open 103.7 +- 37.1 mm/s, proprio 6.5 +- 3.3 mm/s, pressure 5.7 +- 4.3 mm/s, oracle 2.5 +- 3.4 mm/s
  paired pressure - proprio: -0.9 +- 0.9 mm/s (se, n=20)
heading hold, fluid all0.5: open 10.93 deg, imu 0.97 deg, proprio 4.27 deg, pressure 0.80 deg, oracle 0.82 deg
heading hold, fluid all1.5: open 7.66 deg, imu 0.63 deg, proprio 0.78 deg, pressure 0.59 deg, oracle 0.46 deg
heading hold, fluid lift0.5: open 3.10 deg, imu 1.38 deg, proprio 0.86 deg, pressure 1.15 deg, oracle 1.08 deg
heading hold, fluid lift1.5: open 12.65 deg, imu 0.66 deg, proprio 1.25 deg, pressure 0.99 deg, oracle 0.63 deg

## Twist table: speed m/s / J per m at the cruise cadence

| blade stiffness | twist x0.4 | twist x0.6 | twist x0.8 | twist x1.0 | twist x1.2 | twist x1.4 | twist x1.6 |
|---|---|---|---|---|---|---|---|
| 0.35 | 0.111 / 49.8 | 0.117 / 48.6 | 0.118 / 47.5 | 0.119 / 47.3 | 0.118 / 47.5 | 0.115 / 48.1 | 0.111 / 49.1 |
| 0.5 | 0.111 / 49.7 | 0.117 / 48.5 | 0.118 / 47.4 | 0.119 / 47.2 | 0.118 / 47.4 | 0.115 / 48.1 | 0.111 / 49.1 |
| 0.7 | 0.112 / 49.6 | 0.118 / 48.4 | 0.119 / 47.4 | 0.119 / 47.2 | 0.118 / 47.4 | 0.115 / 48.1 | 0.111 / 49.2 |
| 1.0 | 0.112 / 49.5 | 0.118 / 48.4 | 0.119 / 47.4 | 0.120 / 47.2 | 0.118 / 47.5 | 0.115 / 48.1 | 0.111 / 49.3 |
| 1.4 | 0.112 / 49.5 | 0.118 / 48.4 | 0.119 / 47.4 | 0.120 / 47.3 | 0.118 / 47.6 | 0.115 / 48.2 | 0.111 / 49.4 |
| 2.0 | 0.112 / 49.5 | 0.118 / 48.4 | 0.119 / 47.5 | 0.120 / 47.4 | 0.118 / 47.7 | 0.115 / 48.4 | 0.111 / 49.6 |
| 2.8 | 0.113 / 49.5 | 0.119 / 48.5 | 0.119 / 47.7 | 0.120 / 47.5 | 0.118 / 47.9 | 0.115 / 48.6 | 0.111 / 49.8 |

