# ros_ws_gnss

[论文资料与实验复现 · Paper research package](PAPER.md)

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
The measured GPIO UART bring-up, IMU recovery, and guarded serial-arm test are
recorded in
[docs/raspberry_pi_fcu_mavlink_bringup.md](docs/raspberry_pi_fcu_mavlink_bringup.md).

The safe Raspberry Pi GPIO-UART entry point is:

```bash
roslaunch fcu_core fcu_pi_uart_ekf_ground.launch
```

It uses `telemetry_only=true` and leaves EKF output isolated on
`/odom_global_ekf`. It does not arm the aircraft or send takeoff/motion
commands. For Mcontroller-v7 GPIO UART telemetry it identifies as an onboard
controller with MAVLink system ID 253, which enables the firmware's IMU stream
without activating its system-ID-254 force-autonomy path.

An explicit Pi UART takeoff-control launch and Compose override are documented
in [deploy/raspberry-pi/README.md](deploy/raspberry-pi/README.md). Switching to
that mode exposes arm, takeoff, land, and disarm services; it does not issue
those commands automatically.

The tested Pi runs Debian 12, so the deployable ARM64 ROS Noetic environment is
defined in [deploy/raspberry-pi](deploy/raspberry-pi). It maps the host's
`/dev/ttyAMA0` to `/dev/serial0` inside the container and starts the same safe
launch file.
