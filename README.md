# ros_ws_gnss

ROS Noetic catkin workspace for the FanciSwarm flight-controller bridge,
messages, RViz/URDF support, GNSS filtering, and the validated read-only
IMU + position EKF chain.

This repository contains source and small analysis artifacts only. Catkin
build products, rosbag recordings, Python caches, credentials, and local
machine configuration are excluded by `.gitignore`. Always rebuild on the
target architecture; the x86_64 `build/` and `devel/` directories must not be
copied to an ARM64 Raspberry Pi.

See [docs/raspberry_pi_migration.md](docs/raspberry_pi_migration.md) for the
complete Raspberry Pi installation, build, test, and read-only launch steps.

The safe flight-controller entry point is:

```bash
roslaunch fcu_core fcu_usb_imu_ekf_ground.launch \
  serial_port:=/dev/serial/by-id/YOUR_DEVICE \
  baud:=460800
```

It uses `telemetry_only=true` and leaves EKF output isolated on
`/odom_global_ekf`. It does not arm the aircraft or send takeoff/motion
commands.
