# Offline simulation results

Synthetic analytic truth only. No new hardware or flight experiment was performed.

Frozen protocol: 100 Hz IMU, 10 Hz position, 35 s stationary before motion, scoring 36–65 s.
Noise per sample: acceleration 0.03 m/s², gyro 0.002 rad/s, position (0.03, 0.03, 0.04) m.
Constant IMU biases: (0.1, -0.2, 0.08) m/s² and (0.005, -0.003, 0.001) rad/s.
All estimators retain source default parameters (including acceleration_model_density=0); this is not the tuned flight configuration.
Only attitude_drift adds upstream yaw drift 0.01 rad/s after motion onset; no time-varying IMU bias is injected.
Spikes: +0.24 m in x at 50, 51, 52, 53, 54 s. Dropouts start at 50 s, end exclusive.
Each method shares exact sensor arrays and timestamps. Stored IMU outputs are predictions before same-stamp position correction.
Challenge/recovery windows are specified in per_run_metrics.csv. Variability is across seeds, not across high-rate samples.

| Scenario | Method | Full horizontal RMSE mean ± SD (m) | Challenge RMSE mean (m) | Coverage |
|---|---|---:|---:|---:|
| straight | legacy_kf | 0.01918 ± 0.00119 | 0.01877 | 100.000% |
| straight | eskf | 0.02165 ± 0.00141 | 0.02097 | 100.000% |
| turn | legacy_kf | 0.01911 ± 0.00119 | 0.01847 | 100.000% |
| turn | eskf | 0.02179 ± 0.00139 | 0.02078 | 100.000% |
| attitude_drift | legacy_kf | 0.02050 ± 0.00115 | 0.01974 | 100.000% |
| attitude_drift | eskf | 0.02179 ± 0.00139 | 0.02078 | 100.000% |
| dropout_0.5s | legacy_kf | 0.01924 ± 0.00134 | 0.01979 | 100.000% |
| dropout_0.5s | eskf | 0.02199 ± 0.00157 | 0.02488 | 100.000% |
| dropout_1s | legacy_kf | 0.01955 ± 0.00156 | 0.02462 | 100.000% |
| dropout_1s | eskf | 0.02260 ± 0.00197 | 0.03342 | 100.000% |
| dropout_2s | legacy_kf | 0.02112 ± 0.00274 | 0.03532 | 100.000% |
| dropout_2s | eskf | 0.02629 ± 0.00478 | 0.05507 | 100.000% |
| spikes | legacy_kf | 0.02322 ± 0.00118 | 0.03682 | 100.000% |
| spikes | eskf | 0.02191 ± 0.00139 | 0.02157 | 100.000% |
| spikes | eskf_no_nis_gate | 0.02595 ± 0.00130 | 0.03984 | 100.000% |

Negative paired differences favor ESKF; all comparisons, including regressions, are retained.
AST loading excludes ROS imports/node wrappers; the legacy numerical function/class bodies are unchanged.
This batch is controlled synthetic evidence, not real-flight accuracy or an exhaustive robustness benchmark.
No significance or real-time claim is made. Elapsed times include desktop execution and process contention.
