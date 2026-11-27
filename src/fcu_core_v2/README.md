## 1. Prerequisites
### 1.1 **Ubuntu** and **ROS**
Ubuntu 64-bit 20.04.
ROS Noetic. [ROS Installation](http://wiki.ros.org/ROS/Installation)

### 1.2. **serial**
sudo apt-get install ros-noetic-serial

### 1.3. **eigen**
sudo apt-get install libeigen3-dev

## 2. Build
在工作空间的src文件夹中：
* git clone https://gitee.com/fancinnov/fcu_core_v2.git 
* git clone https://gitee.com/fancinnov/quadrotor_msgs.git 
* git clone https://gitee.com/fancinnov/fcu_core_rviz_swarm_goals_plugin.git 
* git clone https://gitee.com/fancinnov/FanciSwarm_urdf.git

在工作空间：catkin_make

## 3. Source
source devel/setup.bash

## 4. 如果用到串口需要配置权限
把运行 ROS 的用户加入 `dialout` 组，然后注销重新登录或重启：

```bash
sudo usermod -aG dialout "$USER"
```

在虚拟机中，还需要通过 VMware 的“可移动设备”将飞控 USB 连接到虚拟机。
确认 `id` 包含 `dialout`，并且 `ls -l /dev/serial/by-id/` 能看到飞控。
地面站和串口助手应释放同一个串口。

## 5. 运行node
### 5.0 树莓派 GPIO UART（推荐）

树莓派 5 与飞控通过 GPIO UART 连接时，使用专用入口：

```bash
source devel/setup.bash
roslaunch fcu_core fcu_pi_uart.launch
```

默认串口为 `/dev/serial0`，波特率为 `460800`，目标飞控为
`sysid=1/compid=1`。该入口固定使用 `channel=0`、`telemetry_only=true`、
`offboard=false`、发送端 `sysid=253` 和机载电脑类型心跳；同时关闭基于
心跳 `base_mode` 的解锁状态推断，因为当前固件始终上报 `0x00`。

带地面 EKF 的入口为：

```bash
roslaunch fcu_core fcu_pi_uart_ekf_ground.launch
```

Debian 12 树莓派使用仓库 `deploy/raspberry-pi/` 中的 ARM64 Noetic 容器；
完整步骤见 `docs/raspberry_pi_migration.md`。

### 5.1 单机 USB 遥测 / IMU

```bash
source devel/setup.bash
roslaunch fcu_core fcu_usb_imu.launch
```

该入口只启动 `fcu_bridge_001`，使用串口通道 `channel=0`，并设置
`telemetry_only=true`。它发送心跳、PING 和数据流请求，不订阅解锁、起飞、
任务目标或外部里程计等控制输入。它不启动多机网络节点、任务节点或 RViz。

Mcontroller-v7 固件只在识别到“机载电脑”后向非 USB 主通道发送
`SCALED_IMU`。因此该只读入口使用 `MAV_TYPE_ONBOARD_CONTROLLER` 心跳来
开启传感器遥测，但仍保持 `offboard=false` 和 `telemetry_only=true`，不会
订阅或发送飞行控制目标。心跳使用 `sysid=253`，避开厂商固件对 `sysid=254`
启用 `force_autonav` 的特殊逻辑。

发布的话题为 `/imu_global_001`、`/odom_global_001`、`/gnss_global_001`
和 `/battery_state`（相应飞控消息收到后才会发布）。例如：

```bash
rostopic hz /imu_global_001
rostopic echo -n 1 /imu_global_001
```

参数可以在启动时指定：

```bash
roslaunch fcu_core fcu_usb_imu.launch serial_port:=/dev/ttyACM0 baud:=460800 imu_rate_hz:=50
```

如需显式覆盖遥测身份，可使用
`heartbeat_as_onboard_controller` 和 `mavlink_system_id` 参数。对
Mcontroller-v7 的 GPIO UART 不应关闭前者，也不应在只读验证中把后者设为
`254`。

`serial_port` 也可以使用 `/dev/serial/by-id/` 下的设备路径，避免插拔后
`ttyACM` 编号改变。程序在端口缺失或串口读写异常时每秒尝试重新打开，
成功后清除旧缓冲和姿态状态，并重新请求遥测数据。

IMU 输出约定：

- 加速度单位为 m/s²，角速度为 rad/s；机体系为 FLU（前、左、上）。
- `header.frame_id` 固定为 `imu_link`，不随消息来源改变。
- `header.stamp` 是 ROS 接收时间，尚未实现飞控时钟同步。
- 优先使用有效的 `HIGHRES_IMU`；超过 1 秒没有有效高分辨率消息时恢复使用
  `SCALED_IMU`。不会把单位未定义的 `RAW_IMU` 直接当作物理量发布。
- 姿态四元数归一化，并从 FRD/NED 转为 FLU/NWU（保持 X 参考轴）；不是 ENU。
  未收到、非法或超过 `imu_orientation_timeout`（默认 1 秒）的姿态，
  用 `orientation_covariance[0]=-1` 标记不可用。其余全零协方差表示未知。
  归一化使用双精度运算，并使相邻有效四元数保持符号连续，避免 `q/-q`
  等价表示和偏航跨越 ±180° 时的数字翻号；姿态过期用单调时钟判断。
- 标准 `ATTITUDE_QUATERNION` 姿态优先。当前 Mcontroller 在消息 101
  `GLOBAL_VISION_POSITION_ESTIMATE` 中携带弧度制横滚、俯仰、偏航角，
  USB 入口默认启用 `use_vision_attitude=true`，在标准姿态不可用时将这组
  欧拉角转换为四元数。该兼容来源同样有过期和非有限值检查，重连时清除。
  换成其他飞控或外部视觉定位消息时，应使用 `use_vision_attitude:=false`，
  避免把不同来源的视觉姿态当作当前飞控姿态；节点本身默认关闭该兼容功能。
- `imu_rate_hz` 是请求频率，实际频率由飞控固件决定；节点保留有效消息的实际频率。

`SCALED_IMU` 的加速度换算通过 `scaled_imu_accel_scale` 配置。
本机 Mcontroller-v7 保留原有换算系数 `0.001`（mm/s² -> m/s²），
USB 静态采样的加速度模长约为 9.71 m/s²；标准 MAVLink 的 mG 单位应改用
`scaled_imu_accel_scale:=0.00980665`。换固件或飞控后应重新核对单位。
协议与 ROS 约定参考 [MAVLink common](https://mavlink.io/en/messages/common.html)
和 [ROS REP 145](https://www.ros.org/reps/rep-0145.html)。

在当前 Mcontroller-v7 上，2026-09-17 的两次 USB 采样得到约 189–200 Hz 的
`SCALED_IMU`，同时收到位置和电池消息。继续检查确认消息 101 的欧拉角
约 10 Hz 更新，请求标准姿态消息 30/31 和兼容 EXTRA1 流后，仍未收到
这些标准姿态消息或 COMMAND_ACK。现已适配消息 101 的姿态转换；这与
飞控原生发送标准四元数消息不同，实机旋转方向、姿态精度及飞行控制仍需验证。

适配后的真实 USB 采样收到 2635 帧 IMU，其中 2602 帧有有效姿态（启动时
需等待第一条姿态消息），接收频率约 190 Hz，四元数模长约 1，时间戳递增。
四元数转换使用的原始欧拉角仍约 10 Hz 更新，不能把 IMU 发布频率当作姿态
来源的更新频率。

保持 USB 启动窗口运行，在另一个终端查看便于理解的姿态角：

```bash
source ~/ros_ws_gnss/devel/setup.bash
python3 ~/ros_ws_gnss/src/fcu_core_v2/scripts/check_imu_attitude.py
```

工具只订阅 IMU，每半秒显示横滚、俯仰、偏航（度）、四元数模长和数据
有效性；`--duration 10` 可限制观察时长。它显示的是 FLU/NWU 的姿态角，
按右手定则：右侧下沉横滚为正，机头抬起俯仰为负，向左转偏航为正。
偏航以飞控参考方向为准。四元数符号连续时，转换后的偏航角仍会在 ±180°
处正常绕回，这属于角度表示。实机方向验证需要观察三个方向的转动响应。

四元数连续性修复后的 USB 采样，归一化误差最大约 `2.22e-16`，连续帧
四元数点积保持为正；三轴已通过已知 90° 旋转的虚拟串口测试，±179°
偏航绕回和 `q/-q` 输入切换也通过测试。姿态查看工具已联动真实 USB 节点
验证，可输出姿态角并显示四元数模长 `1.000000000`。

2026-09-23 在 Raspberry Pi 5 的 GPIO UART `/dev/serial0` 上确认：GCS
心跳只能收到约 10 Hz 的消息 101、10 Hz 的消息 33 和 1 Hz 电池；改用安全
的机载电脑心跳后，立即收到约 200 Hz 的 `SCALED_IMU`。10 秒采样共收到
2000 帧 IMU，静止加速度样本模长约 9.71 m/s²。根因与厂商公开固件中的
`offboard_connected` 条件一致。

### 5.2 迁移到树莓派

复制源码，在 ARM64 上重新编译；虚拟机的 x86_64 编译产物不能直接用于
树莓派。当前实机为 Debian 12，使用 `deploy/raspberry-pi/` 中固定版本的
Noetic 容器，并由 Compose 映射 `/dev/ttyAMA0`。不要在容器运行时再启动
独立串口探测工具，否则两个进程会争用同一个 UART。

### 5.3 串口集成测试

编译并加载工作空间后执行以下测试，不需要连接飞控：

```bash
python3 src/fcu_core_v2/test/test_usb_imu.py
```

测试启动 `fcu_pi_uart.launch`，通过虚拟串口发送 MAVLink 帧，验证树莓派
默认参数、单位、坐标变换、姿态归一化与过期、
非法姿态、无效 IMU、来源切换、Mcontroller 欧拉角兼容及标准姿态优先、
三轴姿态方向、四元数翻号与偏航跨越 ±180°、插拔恢复，以及遥测模式的输出消息类型。
使用本机 ROS master 端口 11322，日志保存在 `/tmp/fcu_usb_integration.log`。

### 5.4 原有多机入口

```bash
roslaunch fcu_core fcu_core.launch \
  fcu_001_usb_port:=/dev/ttyACM0 \
  fcu_usb_baud:=460800
```

`fcu_001_usb_port` 到 `fcu_006_usb_port`、`fcu_usb_baud`、各飞控 IP、
飞控网络端口及串口通道均可作为 launch 参数覆盖。默认值保持原配置不变。

### 5.5 树莓派显式起飞控制

`fcu_pi_uart_takeoff.launch` 在树莓派串口上启用专用控制模式，只开放
`/fcu_bridge_001/arm`、`takeoff`、`land`、`disarm` 四个 `std_srvs/Trigger`
服务，不订阅原有通用 `command`、`mission` 或 `motion` 话题。解锁和起飞前
必须收到三秒内目标飞控 `1/1` 的心跳；起飞还要求当前进程在过去 30 秒内
通过 `arm` 服务发送过解锁帧。一次解锁请求只允许一次起飞请求。

服务返回 `success: true` 仅表示 MAVLink 帧进入串口发送队列，不能据此认定
飞控已经接受指令或电机已经解锁。当前 Mcontroller 的心跳解锁位不可靠。
虚拟串口测试 `test_pi_takeoff_control.py` 验证了四种命令帧及拒绝条件；
实际飞行仍需现场确认。部署切换和服务调用见
`deploy/raspberry-pi/README.md`。
