# 树莓派与飞控 MAVLink 串口联通过程

本文记录 2026-09-23 在 Raspberry Pi 5 上通过 GPIO UART 与飞控建立
MAVLink 双向链路、恢复 IMU 数据以及验证串口解锁指令的实际过程、结果和
当前限制。按操作要求，本次没有迁移 ROS 项目，也没有发送起飞、油门、姿态、
位置或执行器目标。

## 1. 最终结论

树莓派与飞控已经在以下参数下双向联通：

| 项目 | 实测结果 |
| --- | --- |
| 树莓派 | Raspberry Pi 5 Model B Rev 1.1，8 GB，ARM64 |
| 系统 | Debian 12 Bookworm |
| 串口 | `/dev/serial0 -> /dev/ttyAMA0` |
| 波特率 | `460800` |
| 协议 | MAVLink 1 |
| 飞控端点 | `sysid=1`，`compid=1` |
| 飞控心跳 | 始终为 `base_mode=0x00`，不能据此判断是否解锁 |
| 被动接收 | 约 1 Hz 心跳 |
| GCS 心跳 | 约 22 帧/秒，不含 IMU |
| 机载电脑心跳 | 约 222 帧/秒，含约 200 Hz `SCALED_IMU` |
| 已收到 | IMU、心跳、位置/姿态、有效 GNSS、电池、系统时间、时间同步 |
| 尚未收到 | `HIGHRES_IMU`、标准四元数姿态 |
| 串口解锁 | `SET_MODE base_mode=220` 已被飞控执行，现场确认解锁成功 |
| 解锁遥测确认 | 不可用；该固件心跳始终上报 `base_mode=0x00` |

RX 方向由飞控心跳验证；TX 方向由树莓派发送机载电脑心跳后，飞控开始
输出约 200 Hz `SCALED_IMU`，并且飞控执行了解锁帧。因此，GPIO UART 的
收发线均已工作，IMU 数据与控制帧方向都已打通。

## 2. 安全边界

遥测和 IMU 联调阶段进行了以下操作：

- 被动读取串口；
- 发送地面站或机载电脑身份心跳；
- 发送 `REQUEST_DATA_STREAM` 遥测流请求；
- 发送 `MAV_CMD_SET_MESSAGE_INTERVAL`，请求 IMU/姿态消息的上报周期。

在用户明确确认桨叶已拆除、飞行器已固定并可随时断电后，单独进行了一次
串口解锁验证。该步骤发送了厂商固件实际处理的 `SET_MODE` 解锁帧；没有
同时发送任何运动目标。

整个过程中没有发送以下消息或操作：

- 起飞、降落或航点任务；
- 位置、速度、姿态或执行器目标；
- 参数写入或传感器校准。

进行任何后续解锁测试时，仍必须拆除桨叶或确保动力系统物理断开、固定机体，
并安排人员能够立即断电。不能用“未发送油门”替代这些物理安全措施。

## 3. 树莓派侧检查

通过 SSH 登录：

```bash
ssh pi
```

确认串口映射、权限和占用：

```bash
ls -l /dev/serial0 /dev/ttyAMA0
id
fuser -v /dev/ttyAMA0
systemctl is-active serial-getty@ttyAMA0.service
```

实测结果：

- `/dev/serial0` 指向 `/dev/ttyAMA0`；
- 用户 `pi` 已属于 `dialout`、`gpio`、`i2c` 和 `spi` 组；
- 没有其他进程占用 `/dev/ttyAMA0`；
- `serial-getty@ttyAMA0.service` 为 `inactive`，串口没有被登录终端占用。

启动配置中的关键项为：

```text
enable_uart=1
dtoverlay=disable-bt
dtoverlay=uart0
```

内核已识别 `ttyAMA0`。本次没有发现飞控 USB 串口（例如
`/dev/ttyACM0` 或 `/dev/ttyUSB0`），因此实际链路是 GPIO UART。

## 4. 接线和电气注意事项

GPIO UART 必须满足：

- 树莓派 TX 连接飞控 RX；
- 树莓派 RX 连接飞控 TX；
- 两端共地；
- 使用 3.3 V UART 逻辑电平；
- 不要把 5 V 信号直接接入树莓派 GPIO。

本次双向验证成功说明 TX、RX 和共地至少在当前连接状态下有效。

## 5. 使用独立探测工具

探测脚本位于：

```text
src/fcu_core_v2/scripts/probe_mavlink_serial.py
```

它只依赖 Python 3 标准库，不依赖 ROS 或 `pyserial`。脚本会在退出时恢复
串口原始设置。默认模式完全不写串口；只有显式添加 `--request-streams`、
`--request-parameters`、`--arm` 或 `--disarm` 时才会写串口。
`--heartbeat-type onboard` 只改变 MAVLink 设备类型，不会发送控制目标。

将脚本复制到树莓派临时目录：

```bash
scp src/fcu_core_v2/scripts/probe_mavlink_serial.py \
  pi:/tmp/probe_mavlink_serial.py
```

### 5.1 被动监听

```bash
ssh pi \
  'python3 /tmp/probe_mavlink_serial.py \
    --device /dev/serial0 --baud 460800 --duration 12'
```

第一次被动监听的结果：

```text
bytes=221 frames=13 frame_rate=1.1Hz
MAVLink1 sysid=1 compid=1: 13 frames
HEARTBEAT: 13
```

这一步确认飞控 TX 到树莓派 RX 正常，且波特率为 `460800`。

### 5.2 请求遥测流

```bash
ssh pi \
  'python3 /tmp/probe_mavlink_serial.py \
    --device /dev/serial0 --baud 460800 --duration 15 \
    --request-streams'
```

安全探测身份为：

```text
source system id: 253
source component id: 190 (MAV_COMP_ID_MISSIONPLANNER)
target system id: 1
target component id: 1
```

它请求扩展状态、遥控通道、位置、EXTRA1/2/3 和 RAW_SENSORS，并请求
消息 `26`、`105`、`31` 的发送周期。RAW_SENSORS 被放在最后并额外重试
一次，以兼容只保留最后一个流请求的旧固件。

实测 15 秒结果：

```text
bytes=12301 frames=330 frame_rate=22.0Hz
MAVLink1 sysid=1 compid=1: 330 frames

msg 101 GLOBAL_VISION_POSITION_ESTIMATE: 149
msg  33 GLOBAL_POSITION_INT:             149
msg   0 HEARTBEAT:                        15
msg 147 BATTERY_STATUS:                   15
msg 111 TIMESYNC:                          1
msg   2 SYSTEM_TIME:                       1
```

从只收到心跳变为持续收到多类遥测，证明树莓派 TX 到飞控 RX 正常。

### 5.3 开启 GPIO UART 的 IMU 输出

厂商固件不是根据 `REQUEST_DATA_STREAM` 开启 IMU，而是根据心跳设备类型。
使用安全的机载电脑身份心跳：

```bash
ssh pi \
  'python3 /tmp/probe_mavlink_serial.py \
    --device /dev/serial0 --baud 460800 --duration 10 \
    --request-streams --stream-profile raw \
    --heartbeat-type onboard \
    --target-system 1 --target-component 1'
```

实测 10 秒结果：

```text
bytes=68272 frames=2222 frame_rate=222.1Hz
MAVLink1 sysid=1 compid=1: 2222 frames

msg  26 SCALED_IMU:                         2000
msg 101 GLOBAL_VISION_POSITION_ESTIMATE:     100
msg  33 GLOBAL_POSITION_INT:                 100
msg   0 HEARTBEAT:                            10
msg 147 BATTERY_STATUS:                       10
msg 111 TIMESYNC:                              1
msg   2 SYSTEM_TIME:                           1
```

静止 IMU 样本为：

```text
accel=(185,-15,-9704) gyro=(6,-12,0)
```

按该飞控的 `0.001` 换算系数，加速度模长约为 9.71 m/s²，与重力大小及
此前 USB 样本一致。

随后进行 30 秒稳定性复测：

```text
duration=30.0s frames=6661 frame_rate=222.0Hz
SCALED_IMU: 5999（约 200 Hz）
GLOBAL_VISION_POSITION_ESTIMATE: 300（约 10 Hz）
GLOBAL_POSITION_INT: 300（约 10 Hz）
BATTERY_STATUS: 30（约 1 Hz）
```

复测期间树莓派温度从 37.8°C 变为 37.3°C，前后均为
`throttled=0x0`，未发生过热或降频。

## 6. 数据解释

### 6.1 本地位置和姿态

当前固件在消息 `101 GLOBAL_VISION_POSITION_ESTIMATE` 中携带本地位置和
欧拉角。项目现有桥接代码按 Mcontroller 约定进行转换：

```text
ROS x = pose.x * 0.01
ROS y = -pose.y * 0.01
ROS z = pose.z * 0.01
```

因此消息中的位置原值按厘米处理，不应直接解释为米。欧拉角单位为弧度。

### 6.2 全球位置/GNSS

消息 `33 GLOBAL_POSITION_INT` 持续到达。首次室内/未定位采样为全零；后续
室外采样得到：

```text
latitude  = [withheld]
longitude = [withheld]
altitude  = 853.518 m
```

这证明 GNSS 可以从无解状态转为有效经纬度输出。仍不能只凭“收到消息 33”
判断定位有效，运行时必须检查坐标、卫星数和状态。项目还把该消息的 `hdg`
字段用于携带卫星数和 GNSS 状态。

### 6.3 电池

消息 `147 BATTERY_STATUS` 约 1 Hz。多次采样中，项目实际使用的字段约为：

```text
voltage = voltages[1] / 1000  -> 约 8.31 至 8.35 V
current = current_battery / 100 -> 约 0.50 至 0.65 A
```

该飞控对其他电池字段存在自定义用法；`battery_remaining=0` 和温度字段未经
独立仪表核对，不应据此判断剩余电量或电池温度。

### 6.4 IMU

最初通过 GPIO UART 请求了：

- `26 SCALED_IMU`；
- `105 HIGHRES_IMU`；
- `31 ATTITUDE_QUATERNION`；
- `MAV_DATA_STREAM_RAW_SENSORS`，50 Hz。

这些请求本身没有开启 IMU。检查厂商公开的
[Mcontroller-v7-FanciSwarm 固件](https://gitee.com/fancinnov/Mcontroller-v7-FanciSwarm)
后找到实际条件：`comm_send_callback()` 以 200 Hz 运行，但只在
`offboard_connected` 为真时编码并发送 `SCALED_IMU`。非主通道收到
`MAV_TYPE_GCS` 心跳不会设置该状态；收到 `MAV_TYPE_ONBOARD_CONTROLLER`
心跳才会设置。

修复方式是将“心跳身份”和“是否允许控制”解耦：

- 心跳身份使用 `MAV_TYPE_ONBOARD_CONTROLLER`，用于开启传感器输出；
- 继续保持 `telemetry_only=true` 和 `offboard=false`；
- 不创建解锁、任务、目标或外部里程计订阅；
- 使用 `sysid=253`，避开厂商固件对 `sysid=254` 设置
  `force_autonav=true` 的特殊处理。

项目的 `fcu_usb_imu.launch` 已采用上述安全组合。当前 GPIO UART 已实测
稳定收到约 200 Hz `SCALED_IMU`。

## 7. 串口解锁验证

### 7.1 固件协议核对

在发送控制帧前，先核对厂商固件的实际处理逻辑。Mcontroller-v7 的
`parse_mavlink_data()` 直接处理 MAVLink 消息 `11 SET_MODE`：

```text
base_mode = MAV_MODE_AUTO_ARMED    (220) -> unlock_motors()
base_mode = MAV_MODE_AUTO_DISARMED (92)  -> disarm_motors(); lock_motors()
```

因此，本次没有使用常见的 `COMMAND_LONG / MAV_CMD_COMPONENT_ARM_DISARM`，
而是严格按该固件实现发送 `SET_MODE`。解锁帧字段为：

```text
MAVLink version : 1
message id      : 11 (SET_MODE)
source system   : 253
source component: 190
target system   : 1
custom_mode     : 0
base_mode       : 220 (MAV_MODE_AUTO_ARMED)
```

使用 `sysid=253` 是为了避开固件对 `sysid=254` 的特殊逻辑；后者会设置
`force_autonav=true`，不适合本次仅验证串口解锁的目标。

### 7.2 安全保护

脚本对 `--arm` 增加了显式保护参数：

```text
--confirm-props-removed
```

缺少该参数时，脚本拒绝发送解锁帧。执行时只发送机载电脑心跳和一次解锁帧，
不发送起飞、油门、姿态、位置、速度、航点或执行器命令。

脚本原计划通过飞控心跳中的 `MAV_MODE_FLAG_SAFETY_ARMED` 位确认结果。如果
解锁帧已发出但在观察时间内无法确认，脚本会在关闭串口前连续发送两次
`base_mode=92` 的锁定帧，避免把“状态未知”当作“安全未解锁”。

### 7.3 实际执行

在用户明确确认安全条件后，执行：

```bash
ssh pi \
  'python3 /tmp/probe_mavlink_serial.py \
    --device /dev/serial0 --baud 460800 --duration 8 \
    --heartbeat-type onboard \
    --arm --confirm-props-removed \
    --target-system 1 --target-component 1'
```

8 秒观察窗口内收到的数据为：

```text
bytes=54630 frames=1778 frame_rate=219.0Hz
MAVLink1 sysid=1 compid=1: 1778 frames
SCALED_IMU:                       1600
GLOBAL_VISION_POSITION_ESTIMATE:   80
GLOBAL_POSITION_INT:               80
HEARTBEAT:                           8
BATTERY_STATUS:                      8
```

飞控现场表现确认解锁成功，说明 `SET_MODE base_mode=220` 帧已通过树莓派
GPIO UART 到达并被飞控执行。

### 7.4 心跳确认失效与最终状态

尽管飞控实际完成了解锁，它发出的 8 个心跳仍全部为：

```text
base_mode=0x00
```

这说明该厂商固件没有把内部电机解锁状态映射到 MAVLink 心跳的
`MAV_MODE_FLAG_SAFETY_ARMED` 位。不能用该位确认此飞控是否已解锁，也不能
因为读到 `base_mode=0x00` 就断定电机处于锁定状态。

由于脚本没有获得遥测确认，观察窗口结束后按故障保护逻辑补发了两次
`SET_MODE base_mode=92` 锁定帧。因此，本次测试证明的是“串口解锁指令能够
被执行”，不代表测试结束后飞控仍保持解锁。测试后的实时锁定状态必须以
现场指示、声音、电机输出状态或其他经验证的硬件状态源为准。

在找到可靠的解锁状态反馈前，不应让自动程序仅依据该飞控心跳决定是否重试
解锁，也不应在无人值守时保持解锁。

## 8. 重启后的复查

飞控或树莓派重启后，遥测流速率可能恢复默认值。按以下顺序复查：

```bash
ls -l /dev/serial0
fuser -v /dev/ttyAMA0
python3 /tmp/probe_mavlink_serial.py \
  --device /dev/serial0 --baud 460800 --duration 5
python3 /tmp/probe_mavlink_serial.py \
  --device /dev/serial0 --baud 460800 --duration 15 \
  --request-streams --stream-profile raw --heartbeat-type onboard
```

若重启清除了 `/tmp`，先重新复制探测脚本。

## 9. 常见故障定位

### 完全没有字节

- 检查 TX/RX 是否交叉连接；
- 检查是否共地；
- 检查 3.3 V 电平；
- 检查飞控端串口是否启用；
- 检查设备名和串口占用。

### 有字节但解析不到帧

- 优先确认波特率；本次实测值为 `460800`；
- 检查是否选择了正确 UART；
- 检查电平、线长和接地质量。

### 只有心跳

- 对 Mcontroller-v7 GPIO UART 使用 `--heartbeat-type onboard`；
- 确认安全探测端不是厂商特殊的 `sysid=254`；
- 如果仍缺少某类消息，检查飞控端口的遥测输出配置；
- 不要把某个传感器消息缺失误判为整个串口链路不通。

## 10. 当前工作状态

- 飞控 GPIO UART 双向链路：已完成；
- 位置/姿态/电池遥测：已收到；
- 有效全球 GNSS：已收到室外有效坐标；
- 原始 IMU：已通过当前 UART 收到约 200 Hz `SCALED_IMU`；
- 串口解锁：指令已被飞控执行并由现场确认；
- 解锁遥测位：不可用，心跳始终为 `base_mode=0x00`；
- 测试结束状态：脚本因无法遥测确认而补发锁定帧，不能据本次日志宣称仍处于解锁；
- ROS 项目迁移：本段串口调通记录完成时曾按要求暂停；随后于
  2026-09-25 恢复并完成树莓派运行部署，见
  [raspberry_pi_migration.md](raspberry_pi_migration.md)。
