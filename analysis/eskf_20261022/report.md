# 2026-10-22 非线性 ESKF 实现与 Pi 地面验证

## 已完成

实现并部署联合估计位置、速度、姿态、机体系加速度偏置及陀螺仪偏置的 ESKF。
名义状态存储 16 个分量，局部误差状态为 15 维。
已有九状态滤波保留为基线。新估计器发布 `/odom_global_eskf` 和 `/imu_position_eskf/status`。

数学模型、参数和启动方式见 [方法文档](../../docs/imu_position_eskf.md)。

## 环境和现场操作

- SSH：`ssh pi`，主机 `raspberrypi`，ARM64。
- 原服务：`raspberry-pi_fcu_1`，启动的是 `fcu_pi_uart_square.launch`，现场读取到 `telemetry_only=false`。
- 验证容器：`eskf-validation-20261022`，使用已有 `ros-ws-gnss:pi-arm64` 镜像。
- 验证容器没有映射飞控串口，只订阅已有 ROS 传感器话题。原飞控容器和控制参数未被本次工作修改。
- Pi 文件目录：`/home/pi/eskf-validation-20261022`，其中源码、录包、结果保存在主机文件系统。
- 用户确认飞机已放稳，可以保持静止后执行标定和记录。
- 原容器曾在本次工作期间被外部重新创建，其临时目录中的第一次录包丢失；随后改为独立容器和主机目录保存数据。

## 构建与测试

在 Pi 的验证容器中完成 `catkin_make`、`catkin_make install` 和全部包内测试：

**28 tests, 0 errors, 0 failures, 0 skipped**。

新增核心测试涵盖：

- 15 维状态雅可比和 6 维输入噪声雅可比与中心有限差分一致；
- 转弯条件下的加速度旋转与解析轨迹一致；
- 位置观测能够更新姿态、加速度偏置及陀螺仪偏置；
- 四元数归一化、协方差对称及正定、创新异常值拒绝；
- 延迟观测重放与按时间顺序处理得到相同状态和协方差；
- 连续静止标定、无效姿态、IMU 中断、位置超时和时间回退。

原离线评估脚本的 matplotlib 导入移入绘图函数，使无绘图库的地面容器可以运行数值回归测试；原滤波计算未改动。
构建时容器 `/tmp` 不允许执行生成脚本，最终在主机挂载目录 `/validation/catkin_build` 完成构建与安装。

完整测试输出：[catkin_tests.txt](results/catkin_tests.txt)。

## 在线运行检查

独立 ESKF 进行了 45 秒只读检查，包含输出姿态、15 维状态协方差和数值故障检查。

| 指标 | 结果 |
|---|---:|
| 输出数量 | 9010 |
| 实际接收频率 | 199.9997 Hz |
| 无效输出 | 0 |
| 非递增时间戳 | 0 |
| 位置拒绝 | 0 |
| 运行状态重置 | 0 |
| 数值故障 | 0 |
| 无效 IMU 数据 | 0 |
| 四元数模长 | 1.0 |

首次在线标定有一次静止窗口重新开始，完成后运行正常；它与运行时重置是不同的计数。
在线静止时间变长后，航向协方差增长；位置观测在静止时不提供绝对航向约束，这部分尚需动态或独立航向验证。

完整输出：[live_check.txt](results/live_check.txt)。

## 同一现场录包的新旧滤波比较

录制时间：北京时间 2026-10-22 20:23:28 至 20:25:08，约 99.795 秒。
录包包含 19961 条 IMU、998 条位置，以及两个滤波器的在线输出和状态。
比较脚本分别从零初始化两个算法，使用相同输入和默认参数，统计 35 秒后的结果。
因此此处比较的是公平重放结果，而不是初始化时刻不同的两个在线输出。

| 指标 | 原九状态 KF | 新 ESKF | 解读 |
|---|---:|---:|---|
| 水平位置关于各自均值的 RMS | 0.046904 m | 0.046139 m | 减少约 1.63%，变化较小 |
| 垂直位置标准差 | 0.001713 m | 0.001707 m | 基本相当 |
| 静态速度 RMS | 0.016523 m/s | 0.004642 m/s | 减少约 71.91% |
| 输出时间戳平均频率 | 200.014 Hz | 200.014 Hz | 输入驱动的输出频率 |
| 位置拒绝/运行重置 | 0 / 0 | 0 / 0 | 本次重放未发生 |

原始本地位置的水平散布为 0.046050 m，垂直标准差为 0.002921 m。
因此新 ESKF 在这段数据上没有明显减少原始位置的水平缓慢漂移；主要改善是静态速度稳定性。
这里的位置输入来自飞控输出，不能假定其中的上游融合误差是独立白噪声。

在同一段静态数据上，分别隐藏位置更新，使用未参与更新的位置作为预测参考：

| 缺测窗口 | 原 KF 水平 RMSE | ESKF 水平 RMSE |
|---|---:|---:|
| 第 50–51 秒，1 秒 | 0.014978 m | 0.002617 m |
| 第 65–67 秒，2 秒 | 0.025483 m | 0.001870 m |

这说明此静态录包上 ESKF 的短时缺测预测更接近保留的位置观测。
由于参考仍是飞控位置观测，这些数值不是经过测量真值验证的绝对定位精度。

数据：[metrics.json](results/live_static/metrics.json)、[estimates.csv](results/live_static/estimates.csv)。
本地录包保存在被 Git 忽略的 `test_data/eskf_static_20261022.bag`。
SHA-256：`740f036df9798cf883058453ec11a5ddff9d0b3ef02ff9a580849a5ffb531b0f`。

## 可复现的非线性仿真

随机种子 20261022，先静止 30 秒，随后转弯加速。
为上游姿态加入逐渐增加的偏航误差，并加入加速度偏置变化、IMU 和位置噪声；合成数据具有解析位置真值。
这是针对姿态与偏置耦合机制的构造测试，不代表真实飞行性能。

| 指标 | 原 KF | 新 ESKF |
|---|---:|---:|
| 正常更新时水平真值 RMSE | 0.039675 m | 0.020291 m |
| 1 秒位置缺测时水平真值 RMSE | 0.092391 m | 0.043747 m |
| 2 秒位置缺测时水平真值 RMSE | 0.226443 m | 0.056012 m |

数据：[metrics.json](results/synthetic/metrics.json)、[estimates.csv](results/synthetic/estimates.csv)。

## 复现和查看

已启动的独立验证容器可以这样检查：

```bash
ssh pi
sudo docker logs --tail 30 eskf-validation-20261022
sudo docker exec eskf-validation-20261022 /ros_entrypoint.sh \
  rostopic echo -n 1 /imu_position_eskf/status
sudo docker exec eskf-validation-20261022 /ros_entrypoint.sh \
  python3 /validation/src/gnss_filter/scripts/check_ekf_live.py \
  --duration 45 --odom-topic /odom_global_eskf \
  --status-topic /imu_position_eskf/status
```

重放比较：

```bash
sudo docker exec eskf-validation-20261022 /ros_entrypoint.sh \
  python3 /validation/src/gnss_filter/scripts/evaluate_inertial_eskf.py \
  --bag /validation/eskf_static_20261022.bag --stationary \
  --output-dir /validation/results/live_static
sudo docker exec eskf-validation-20261022 /ros_entrypoint.sh \
  python3 /validation/src/gnss_filter/scripts/evaluate_inertial_eskf.py \
  --synthetic --output-dir /validation/results/synthetic
```

新节点尚未接入飞控位置反馈，也未进行飞行动作测试。
本次结果支持继续做动态地面运动与独立真值对比；不能据此宣称绝对定位精度已经提升。

验证容器目前没有配置开机自动启动。Pi 重启后，先启动原有 ROS 服务，再运行
`sudo docker start eskf-validation-20261022`。验证启动脚本通过 `roslaunch --wait` 等待已有 ROS master。
