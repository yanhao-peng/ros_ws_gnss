# Raspberry Pi 5 ARM64 deployment

## 1. Target architecture

The validated hardware path is:

```text
ROS Noetic nodes
  -> fcu_bridge_001
  -> /dev/serial0 (Raspberry Pi GPIO UART, 460800 baud)
  -> MAVLink 1
  -> Mcontroller-v7 (sysid 1, compid 1)
```

The Raspberry Pi is a Pi 5 running ARM64 Debian 12 Bookworm. ROS Noetic targets
Ubuntu 20.04 rather than Debian 12, so the primary deployment is an Ubuntu
20.04 ROS Noetic container. Docker Hub is blocked on the tested network, so
`bootstrap_base_image.sh` downloads Canonical's official
[ARM64 Focal OCI root filesystem](https://partner-images.canonical.com/oci/focal/current/),
verifies its pinned SHA-256 hash, and imports it locally. The Dockerfile then
installs ROS from the official frozen Noetic repository. Native ARM64 Ubuntu
20.04 remains an alternative.

Never copy the Windows/x86 build products to the Pi. ARM64 binaries are built
inside the target container from `src/`.

## 2. Raspberry Pi UART

The tested host configuration is:

```text
/dev/serial0 -> /dev/ttyAMA0
enable_uart=1
dtoverlay=disable-bt
dtoverlay=uart0
serial-getty@ttyAMA0.service: disabled and inactive
pi user: member of dialout
```

Electrical requirements:

- Pi TX connects to flight-controller RX;
- Pi RX connects to flight-controller TX;
- both boards share ground;
- GPIO UART uses 3.3 V logic;
- flight controller and Pi both use 460800 baud.

Check the host before starting ROS:

```bash
readlink -f /dev/serial0
stat -c '%A %U %G' /dev/ttyAMA0
systemctl is-active serial-getty@ttyAMA0.service
fuser -v /dev/ttyAMA0
```

Only one process may own the UART. Stop serial terminals and the standalone
probe before starting the ROS container.

## 3. Raspberry Pi launch files

Two Pi-specific launch files are installed by `fcu_core`:

```text
fcu_pi_uart.launch             serial telemetry and sensor topics
fcu_pi_uart_ekf_ground.launch  serial telemetry plus isolated ground EKF
```

Their important defaults are:

| Parameter | Value | Reason |
| --- | --- | --- |
| `serial_port` | `/dev/serial0` | stable Pi UART alias |
| `baud` | `460800` | value measured on the connected flight controller |
| `channel` | `0` | select the serial transport |
| `telemetry_only` | `true` | do not subscribe to flight-control commands |
| `offboard` | `false` | do not enable the bridge's control path |
| `heartbeat_as_onboard_controller` | `true` | enables Mcontroller UART `SCALED_IMU` output |
| `mavlink_system_id` | `253` | avoids the vendor's sysid-254 force-autonomy path |
| FC target | `1/1` | matches the detected flight controller |
| `heartbeat_armed_state_reliable` | `false` | this firmware always reports `base_mode=0x00` |
| `imu_rate_hz` | `200` | matches the measured UART IMU output rate |

The bridge initializes all outbound command structures and explicitly fills
the target system/component fields. Telemetry-only mode still does not create
arm, takeoff, mission, motion, or actuator subscribers.

## 4. Container build and startup

The deployment files are in `deploy/raspberry-pi/`.

Install the Debian `docker.io` and `docker-compose` packages on the Pi, then
copy or clone this repository onto it. From the repository root:

```bash
cd deploy/raspberry-pi
sudo bash bootstrap_base_image.sh
sudo env ROS_UID="$(id -u)" ROS_GID="$(id -g)" docker-compose build
sudo docker-compose up -d
sudo docker-compose ps
sudo docker-compose logs -f
```

The Compose service:

- maps host `/dev/ttyAMA0` to container `/dev/serial0`;
- uses host networking for ROS 1;
- drops Linux capabilities and enables `no-new-privileges`;
- mounts only temporary writable locations;
- limits Docker JSON logs to three 10 MiB files and gives temporary ROS logs a
  512 MiB ceiling (allocated only as written);
- restarts automatically unless deliberately stopped;
- starts `fcu_pi_uart_ekf_ground.launch` in telemetry-only mode.

Stop it with:

```bash
sudo docker-compose down
```

## 5. Verification

Check node health and topic rates:

```bash
sudo docker-compose exec fcu /ros_entrypoint.sh rosnode list
sudo docker-compose exec fcu /ros_entrypoint.sh rostopic hz /imu_global_001
sudo docker-compose exec fcu /ros_entrypoint.sh rostopic hz /odom_global_001
sudo docker-compose exec fcu /ros_entrypoint.sh rostopic echo -n 1 /battery_state
```

Expected rates on the tested firmware are approximately:

```text
/imu_global_001   200 Hz
/odom_global_001   10 Hz
/battery_state      1 Hz
```

For an end-to-end ground EKF check, keep the aircraft motionless during the
initial calibration and run:

```bash
sudo docker-compose exec fcu \
  /ros_entrypoint.sh rosrun gnss_filter check_ekf_live.py --duration 45
```

Before hardware deployment, the pseudo-terminal integration test can be run
inside a development container or native Noetic environment:

```bash
python3 src/fcu_core_v2/test/test_usb_imu.py
```

Despite its historical filename, this test now starts `fcu_pi_uart.launch` and
checks the Pi defaults, MAVLink target IDs, telemetry-only subscriptions,
reconnection, message requests, IMU units, and attitude conversion.

## 6. Native Ubuntu 20.04 alternative

If the Pi is reimaged with ARM64 Ubuntu 20.04 and ROS Noetic, build natively:

```bash
source /opt/ros/noetic/setup.bash
rosdep install --from-paths src --ignore-src -r -y
catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
roslaunch fcu_core fcu_pi_uart_ekf_ground.launch
```

Do not use Debian 12 host packages as if they were Ubuntu 20.04 ROS Noetic
packages. Keep the container boundary or move the host to a matching ROS
distribution.

## 7. Control boundary

The default Pi launch files intentionally remain telemetry-only. The UART transport is
capable of carrying control frames, and the vendor-specific `SET_MODE` unlock
frame has been verified separately, but this deployment does not arm on boot
and does not expose a command subscription.

The connected firmware also does not report its actual armed state in the
MAVLink heartbeat. Any future control-mode launch needs a separate, reliable
armed-state source and explicit operator safeguards before it is enabled.

## 8. Migration acceptance (2026-09-25)

The project source is at `/home/pi/ros_ws_gnss` on the tested Raspberry Pi 5.
The headless container builds `quadrotor_msgs`, `gnss_filter`, and
`fcu_core_v2`; the RViz plugin and URDF/Gazebo source packages are retained on
the Pi for desktop use but are outside this flight runtime.

The ARM64 image built successfully and the pseudo-terminal bridge integration
test passed. The real UART launch produced `/imu_global_001` at about 200 Hz,
`/odom_global_001` at about 10 Hz, and a battery telemetry message. The bridge
had no ROS subscriptions in telemetry-only mode. A 45-second live EKF check
received 5,227 outputs at 200.0006 Hz, with no invalid outputs, non-monotonic
timestamps, rejected positions, or resets. The container health check was
healthy after correcting the ROS log directory and health command.

The Pi reported 8,063 MiB total memory, 7,359 MiB available, zero swap use,
and `throttled=0x0` during the final check. These observations verify the
current ground telemetry workload, not flight readiness or future GUI loads.

## 9. Operator-triggered takeoff control

The separate `fcu_pi_uart_takeoff.launch` and `compose.takeoff.yaml` enable
four explicit ROS services: arm, takeoff, land, and disarm. The control mode
does not subscribe to the VM project's general motion or mission topics. It
requires a fresh FC heartbeat for arm/takeoff and an arm request from the
current process within 30 seconds before takeoff. A successful service call
confirms only that the serial frame was queued; this firmware's heartbeat
cannot confirm actual armed state or flight response. The default Compose file
remains telemetry-only. On 2026-09-25 the tested Pi was switched to the
takeoff-control override: the service was healthy, IMU telemetry continued,
and `/fcu_bridge_001/arm`, `takeoff`, `land`, and `disarm` were visible with no
ROS subscriptions on the bridge. The pseudo-terminal control test passed for
link rejection, arm gating, target IDs, all four outbound frames, and
duplicate-takeoff rejection. No real-aircraft arm or takeoff service was
called during that acceptance. See `deploy/raspberry-pi/README.md` for
activation and operator commands.

## 10. Outdoor hover attempt (2026-09-25)

An operator-supervised, one-shot test subsequently requested takeoff, a
10-second hover, and landing. The pilot confirmed the aircraft was on the
ground with motors stopped afterward. **The hover objective was not met.** The
flight controller responded to MAVLink takeoff command 22 with numeric ACK 1.
The initial bridge log incorrectly labelled this as standard
`TEMPORARILY_REJECTED`; the inspected vendor firmware defines numeric 1 as
its legacy `MAV_CMD_ACK_OK`, which does not prove liftoff. The test sent a land
frame early. During the attempt, GNSS quality dropped and battery voltage
sagged. A later read-only query measured the controller's saved takeoff-height
parameter as 60 cm, below the requested 1 m. The available telemetry does not
establish whether the aircraft briefly left the ground. Do not infer actual
disarm from a ROS service's `success` response: it means only that a serial
frame was queued.

After explicit operator authorization, vendor parameter 20 was changed from
60 to 100 cm. A separate read-only query verified the stored 100 cm value.
The Pi bridge's vendor-specific ACK labelling was corrected and passed the
pseudo-terminal integration test. The running service remains telemetry-only;
the new height has not yet been verified in flight.

After the attempt, the Pi was returned to the default telemetry-only Compose
configuration. The container was healthy, `/fcu_bridge_001/telemetry_only` was
`true`, and no arm, takeoff, land, or disarm ROS services were exposed. The
test evidence and follow-up checks are in
`docs/raspberry_pi_outdoor_hover_test_2026-09-25.md`. No further takeoff was
attempted.
