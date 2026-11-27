# GNSS position filtering and offline IMU fusion

## Nonlinear inertial ESKF

`imu_position_eskf_node.py` jointly estimates position, velocity, attitude,
body-frame accelerometer bias and gyro bias. Its quaternion nominal model is
nonlinear, with a 15-dimensional local error covariance, analytic prediction
Jacobians and multiplicative attitude correction. It publishes the estimated
orientation as well as position and velocity on `/odom_global_eskf`.

With an existing telemetry bridge and ROS master, run:

```bash
roslaunch gnss_filter imu_position_eskf.launch
rosrun gnss_filter check_ekf_live.py --duration 45 \
  --odom-topic /odom_global_eskf --status-topic /imu_position_eskf/status
```

The first continuous 30 seconds must be stationary. Motion or IMU gaps restart
the calibration window. Upstream attitude is used for calibration and
initialization; subsequent attitude prediction uses the gyro. Delayed local
positions are corrected at their timestamps with bounded IMU replay.
Odometry twist is expressed in its body `child_frame_id`; world velocity is
also provided in the status JSON. Static position alone does not constrain
absolute heading.

See [model and parameters](../../docs/imu_position_eskf.md) and the
[2026-10-22 Pi validation](../../analysis/eskf_20261022/report.md).
The original nine-state node below remains a comparison baseline; given
external attitude, its state and observation models are affine/linear even
though its historical filename contains `ekf`.

`gnss_filter_node.py` is the existing runtime position filter. It rejects
position steps whose implied speed exceeds `~max_speed`, publishes the held
valid position on `/odom_global_filtered`, and publishes a causal moving
average on `/odom_global_smooth`. It does not fuse IMU measurements.

`offline_imu_position_ekf.py` evaluates a first IMU + local-position EKF from
recorded bags. It compares the raw local position, existing outlier hold,
five-point moving average, and EKF. The tool also hides one- and two-second
position windows during steady motion and motion transitions. A position-only
Kalman model is included so an apparent prediction gain is not automatically
attributed to the IMU.

The first `--calibration-seconds` of each bag must be stationary. This period
estimates the accelerometer bias in the body frame before rotating acceleration
into the NWU world frame.

```bash
source /opt/ros/noetic/setup.bash
python3 src/gnss_filter/scripts/offline_imu_position_ekf.py \
  --static-bag "${HOME}/ros_ws_gnss/test_data/fcu_outdoor_static_20260919.bag" \
  --route-bag "${HOME}/ros_ws_gnss/test_data/fcu_outdoor_square_20260919.bag" \
  --output-dir analysis/ekf_v1
```

Outputs are `metrics.json`, `report.md`, `route_comparison.csv`, and
`comparison.png`. The evaluation has no surveyed ground truth, so it supports
claims about smoothing and held-out prediction only. It does not establish
absolute positioning or flight-control accuracy.

## Real-time replay node

`imu_position_ekf_node.py` runs the same nine-state model online. It predicts
at the IMU rate, corrects on local-position messages, and publishes
`/odom_global_ekf`. The output is intentionally separate from
`/odom_global_filtered`, which is currently consumed by flight-control code.
The node must complete a stationary accelerometer calibration before it emits
output. It also stops and waits for a fresh position after an IMU gap, a long
position dropout, or a sensor-time discontinuity.

Replay it without a connected flight controller:

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
roslaunch gnss_filter imu_position_ekf.launch use_sim_time:=true
# In a second terminal:
rosbag play --clock "${HOME}/ros_ws_gnss/test_data/fcu_outdoor_square_20260919.bag"
```

The fused odometry and machine-readable state are available on
`/odom_global_ekf` and `/imu_position_ekf/status`. Keep the first 30 seconds
of every live run motionless. Do not remap flight control to the EKF output
until replay and connected ground tests have passed.

When the flight controller is available, the read-only ground-test launch is:

```bash
roslaunch fcu_core fcu_usb_imu_ekf_ground.launch serial_port:=/dev/ttyACM0
# Keep the aircraft completely still for the first 30 seconds. In terminal 2:
rosrun gnss_filter check_ekf_live.py --duration 45
```

This launch keeps the bridge in `telemetry_only` mode and leaves the fused
output isolated on `/odom_global_ekf`; it does not arm the aircraft or send
flight commands.
