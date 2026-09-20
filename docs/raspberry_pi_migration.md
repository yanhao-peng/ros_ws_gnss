# Raspberry Pi ARM64 migration

The workspace targets Ubuntu 20.04 and ROS Noetic. Build it on the Raspberry
Pi itself. Do not copy `build/`, `devel/`, or `install/` from the x86_64
development machine.

## Required packages

Configure the official ROS Noetic apt repository first. The complete workspace
can then be prepared with:

```bash
sudo apt update
sudo apt install -y \
  git build-essential cmake libeigen3-dev \
  python3-rosdep python3-nose python3-numpy python3-matplotlib \
  ros-noetic-catkin ros-noetic-roslaunch \
  ros-noetic-roscpp ros-noetic-rospy ros-noetic-rosbag \
  ros-noetic-geometry-msgs ros-noetic-nav-msgs ros-noetic-sensor-msgs \
  ros-noetic-std-msgs ros-noetic-actionlib-msgs \
  ros-noetic-message-generation ros-noetic-message-runtime \
  ros-noetic-tf ros-noetic-image-transport ros-noetic-serial \
  ros-noetic-octomap ros-noetic-rviz ros-noetic-robot-state-publisher \
  ros-noetic-joint-state-publisher-gui ros-noetic-gazebo-ros
```

`rosdep` remains the authoritative dependency check. Initialize it once per
machine:

```bash
sudo rosdep init
rosdep update
```

If `rosdep init` says it is already initialized, continue with `rosdep update`.

## Clone and build

After this workspace has been pushed to a private or otherwise appropriate
remote repository:

```bash
git clone --branch pi-migration-prep --single-branch \
  git@github.com:yanhao-peng/ros_ws_gnss.git ~/ros_ws_gnss
cd ~/ros_ws_gnss

source /opt/ros/noetic/setup.bash
rosdep install --from-paths src --ignore-src -r -y
catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
```

The repository intentionally does not contain catkin build products or bag
files. `catkin_make` must create ARM64 binaries locally.

## Tests on the Pi

Run the software-only tests before connecting a flight controller:

```bash
cd ~/ros_ws_gnss
source /opt/ros/noetic/setup.bash
source devel/setup.bash
catkin_make run_tests_gnss_filter
catkin_test_results
python3 src/fcu_core_v2/test/test_usb_imu.py
```

The last command uses a virtual serial port and does not arm or command an
aircraft.

## Serial setup

For USB, prefer the persistent name shown by:

```bash
ls -l /dev/serial/by-id/
sudo usermod -aG dialout "$USER"
```

Log out and back in after changing group membership. For the Raspberry Pi GPIO
UART, disable the serial console, enable the hardware UART, verify 3.3 V logic
levels, and use `/dev/serial0`. Confirm the flight controller uses the same
baud rate and MAVLink protocol.

## Read-only ground launch

Keep the aircraft motionless for the first 30 seconds:

```bash
cd ~/ros_ws_gnss
source /opt/ros/noetic/setup.bash
source devel/setup.bash
roslaunch fcu_core fcu_usb_imu_ekf_ground.launch \
  serial_port:=/dev/serial/by-id/YOUR_DEVICE \
  baud:=460800
```

For a configured GPIO UART, replace the serial argument with
`serial_port:=/dev/serial0`. In another terminal, run:

```bash
cd ~/ros_ws_gnss
source /opt/ros/noetic/setup.bash
source devel/setup.bash
rosrun gnss_filter check_ekf_live.py --duration 45
```

This launch keeps `fcu_bridge_001` in `telemetry_only` mode and publishes the
fused result separately on `/odom_global_ekf`. It does not arm the aircraft or
send takeoff/motion commands. Do not remap flight-control odometry to the EKF
output until the ARM64 build, long ground run, serial stability, CPU load, and
temperature checks have passed.
