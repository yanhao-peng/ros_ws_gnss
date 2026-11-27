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
| straight | legacy_kf | 0.02066 ± 0.00000 | 0.02138 | 100.000% |
| straight | eskf | 0.02347 ± 0.00000 | 0.02353 | 100.000% |
| turn | legacy_kf | 0.02083 ± 0.00000 | 0.02184 | 100.000% |
| turn | eskf | 0.02380 ± 0.00000 | 0.02389 | 100.000% |
| attitude_drift | legacy_kf | 0.02225 ± 0.00000 | 0.02395 | 100.000% |
| attitude_drift | eskf | 0.02380 ± 0.00000 | 0.02389 | 100.000% |
| dropout_0.5s | legacy_kf | 0.02128 ± 0.00000 | 0.03317 | 100.000% |
| dropout_0.5s | eskf | 0.02435 ± 0.00000 | 0.04028 | 100.000% |
| dropout_1s | legacy_kf | 0.02189 ± 0.00000 | 0.03903 | 100.000% |
| dropout_1s | eskf | 0.02543 ± 0.00000 | 0.05052 | 100.000% |
| dropout_2s | legacy_kf | 0.02456 ± 0.00000 | 0.05121 | 100.000% |
| dropout_2s | eskf | 0.03079 ± 0.00000 | 0.07601 | 100.000% |
| spikes | legacy_kf | 0.02568 ± 0.00000 | 0.04273 | 100.000% |
| spikes | eskf | 0.02349 ± 0.00000 | 0.02197 | 100.000% |
| spikes | eskf_no_nis_gate | 0.02870 ± 0.00000 | 0.04583 | 100.000% |

Negative paired differences favor ESKF; all comparisons, including regressions, are retained.
AST loading excludes ROS imports/node wrappers; the legacy numerical function/class bodies are unchanged.
This batch is controlled synthetic evidence, not real-flight accuracy or an exhaustive robustness benchmark.
No significance or real-time claim is made. Elapsed times include desktop execution and process contention.
