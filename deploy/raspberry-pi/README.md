# Raspberry Pi 5 deployment

The target is the tested Raspberry Pi 5 running Debian 12 Bookworm on ARM64.
ROS Noetic is built and run in an Ubuntu 20.04 container because Noetic is not
a native Debian 12 binary target. Because Docker Hub is not reachable on the
tested network, the bootstrap script imports Canonical's official ARM64 Focal
OCI root filesystem after verifying its pinned SHA-256 hash. The Dockerfile
then installs ROS from the official frozen Noetic repository.

The container receives only the flight-controller UART device. The project
launches in telemetry-only mode and does not subscribe to arm, takeoff,
mission, motion, or actuator commands.
Docker logs rotate at 10 MiB with three retained files; ROS temporary logs
have a 512 MiB maximum and use only the memory they actually need.

## Host prerequisites

The Debian 12 host uses the `docker.io` and `docker-compose` packages. UART
configuration:

```text
/dev/serial0 -> /dev/ttyAMA0
460800 baud
8 data bits, no parity, 1 stop bit
```

The serial console must remain disabled. Raspberry Pi TX connects to FC RX,
Raspberry Pi RX connects to FC TX, both devices share ground, and GPIO uses
3.3 V logic.

## Build and run

From the repository root on the Raspberry Pi:

```bash
cd deploy/raspberry-pi
sudo bash bootstrap_base_image.sh
sudo env ROS_UID="$(id -u)" ROS_GID="$(id -g)" docker-compose build
sudo docker-compose up -d
sudo docker-compose logs -f
```

Verify the ROS topics:

```bash
sudo docker-compose exec fcu /ros_entrypoint.sh rostopic hz /imu_global_001
sudo docker-compose exec fcu /ros_entrypoint.sh rostopic echo -n 1 /battery_state
sudo docker-compose exec fcu /ros_entrypoint.sh rosrun gnss_filter check_ekf_live.py --duration 45
```

The image builds the three flight packages (`quadrotor_msgs`, `gnss_filter`,
`fcu_core_v2`). The RViz plugin and URDF/Gazebo packages remain in the source
workspace on the Pi, but are not installed in this headless flight runtime.

Stop the stack with:

```bash
sudo docker-compose down
```

## Explicit takeoff-control mode

The normal `compose.yaml` service remains telemetry-only. To expose the
operator-triggered arm, takeoff, land, and disarm services, build the current
source and switch this same service to the separate control launch:

```bash
sudo env ROS_UID="$(id -u)" ROS_GID="$(id -g)" docker-compose build
sudo docker-compose -f compose.yaml -f compose.takeoff.yaml up -d
sudo docker-compose -f compose.yaml -f compose.takeoff.yaml ps
```

The control launch still uses the tested GPIO UART, sender ID 253, FC target
1/1, and the EKF. It does not accept general mission, motion, or legacy
`command` topic input. Its four services are
`/fcu_bridge_001/arm`, `/fcu_bridge_001/takeoff`,
`/fcu_bridge_001/land`, and `/fcu_bridge_001/disarm`.

Arm and takeoff require a flight-controller heartbeat received within three
seconds. Takeoff additionally requires an arm request made through this
service during the preceding 30 seconds; one arm request permits one takeoff
request. A service response of `success: true` means a MAVLink frame was
queued for the serial link, **not** that the flight controller accepted it or
that the aircraft is actually armed. This firmware does not report a reliable
armed state in its heartbeat. The takeoff frame follows the existing VM
project's `MAV_CMD_NAV_TAKEOFF` command with zero/default parameters.

When the aircraft and site are ready for an operator-controlled flight, the
commands are:

```bash
sudo docker-compose -f compose.yaml -f compose.takeoff.yaml exec fcu /ros_entrypoint.sh rosservice call /fcu_bridge_001/arm
sudo docker-compose -f compose.yaml -f compose.takeoff.yaml exec fcu /ros_entrypoint.sh rosservice call /fcu_bridge_001/takeoff
sudo docker-compose -f compose.yaml -f compose.takeoff.yaml exec fcu /ros_entrypoint.sh rosservice call /fcu_bridge_001/land
```

To return to telemetry-only mode:

```bash
sudo docker-compose -f compose.yaml up -d --force-recreate
```

The pseudo-terminal control test does not touch the real UART:

```bash
sudo docker run --rm --entrypoint /bin/bash ros-ws-gnss:pi-arm64 -lc \
  'source /opt/ros/noetic/setup.bash && source /opt/ros_ws_gnss/devel/setup.bash && python3 /opt/ros_ws_gnss/src/fcu_core_v2/test/test_pi_takeoff_control.py'
```

Do not run the standalone serial probe while the container is active; only one
process may own `/dev/ttyAMA0` at a time.

## Native ROS alternative

On an ARM64 Ubuntu 20.04 host with ROS Noetic already installed, build with
`catkin_make` and run directly:

```bash
source devel/setup.bash
roslaunch fcu_core fcu_pi_uart_ekf_ground.launch
```
# 2026-10-23 ESKF 与 5 米方形实验

已部署配置使用 `compose.yaml` 与 `compose.eskf-control.yaml`，启动后保持待命。
ESKF 在待命时完成静止标定；一次实验通过树莓派上的 `~/run_5m_square.sh` 启动，自动录包、起飞、完成 5 米正方形并请求降落。
网页起飞同样自动录包，执行 1 米起飞与悬停。

电压阈值固定配置为 5.1 V；数据保存在 `/home/pi/flight-experiments/`。
详细验证与备份位置见 [控制接入报告](../../analysis/eskf_control_20261023/report.md)。

## 2026-10-24 新 SD 卡迁移（Debian 13）

源码分别放在 `/home/pi/ros_ws_gnss` 和 `/home/pi/uav-web-console`。
飞控 GPIO14/15 使用 `/dev/ttyAMA0`，Compose 将其映射为容器内的
`/dev/serial0`；系统自己的 `/dev/serial0` 当前指向 Pi 5 调试串口
`ttyAMA10`，不能用它替代飞控 GPIO 串口。

本机的 Compose v2 使用 `docker compose`。容器镜像来自本目录的
`Dockerfile`，构建时需要 `--network host` 才能稳定解析 ROS 软件源。
启动待命服务：

```bash
cd /home/pi/ros_ws_gnss/deploy/raspberry-pi
docker compose -f compose.yaml -f compose.eskf-control.yaml up -d --no-build
systemctl --user start uav-console.service
```

网页服务的实验环境变量在 `uav-console-eskf.env`，其中降落阈值为
`5.1 V`、起飞高度为 `1.0 m`。用户服务定义在 `uav-console-user.service`，
通过 `~/.config/systemd/user/uav-console.service` 启用；需启用 pi 用户的
linger 才能在无人登录时开机启动。网页地址为 `http://<树莓派IP>:8000`。

手动执行 5 米方形实验的入口为 `~/run_5m_square.sh`；脚本不会随开机运行。
每次实验的数据仍写入 `/home/pi/flight-experiments/`。

