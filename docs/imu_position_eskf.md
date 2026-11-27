# IMU—位置误差状态扩展卡尔曼滤波（ESKF）

## 实现范围

完整状态、预测、卡尔曼修正、误差重置、位置反馈及代码对应见 [IMU—位置融合方法的 ESKF 数学表达](imu_position_eskf_method_equations.md)。

新增节点 `imu_position_eskf_node.py` 联合估计位置、速度、姿态、机体系加速度偏置和陀螺仪偏置。
旧节点 `imu_position_ekf_node.py` 保留用于比较；它在外部姿态给定后是九状态仿射卡尔曼滤波。

ESKF 的非线性存在于待估计姿态参与的加速度旋转和四元数传播中。
实现采用右乘局部姿态误差，原理参考
[Solà, Quaternion kinematics for the error-state Kalman filter, §§5–6](https://arxiv.org/abs/1711.02508)。

输入仍为 `/imu_global_001` 和 `/odom_global_001`。
当前位置源是飞控输出的本地位置；桥接代码从 `GLOBAL_VISION_POSITION_ESTIMATE` 消息生成它。
它的名称不能证明数据来自独立视觉传感器，也不能证明它是未经飞控融合的原始 GNSS。
`/gnss_global_001` 的经纬度没有直接进入该节点。

## 状态与坐标系

机体系为 FLU（前、左、上），世界系采用桥接器的 NWU/map 约定，重力补偿向量为
\(g_c=[0,0,9.80665]^T\)。输入的加速度须保留静止时的重力响应。
四元数顺序为 XYZW，表示机体系到世界系的旋转。

名义状态有 16 个存储分量：

\[
x=[p^T,v^T,q^T,b_a^T,b_g^T]^T.
\]

四元数有一个单位模约束，因此误差状态为 15 维：

\[
\delta x=[\delta p^T,\delta v^T,\delta\theta^T,
\delta b_a^T,\delta b_g^T]^T,
\qquad q_{\rm true}=q\otimes\operatorname{Exp}_q(\delta\theta).
\]

这两个维数不可混淆：16 个名义状态分量，15 维误差协方差。

## 非线性预测

定义 \(f=f_m-b_a\)、\(\omega=\omega_m-b_g\)、\(\phi=\omega\Delta t\)。
采用区间中点姿态旋转加速度：

\[
q_{1/2}=q\otimes\operatorname{Exp}_q(\phi/2),\qquad
a=R(q_{1/2})f-g_c.
\]

\[
\begin{aligned}
p^-&=p+v\Delta t+\tfrac12 a\Delta t^2,\\
v^-&=v+a\Delta t,\\
q^-&=q\otimes\operatorname{Exp}_q(\phi),\\
b_a^-&=b_a,\qquad b_g^-=b_g.
\end{aligned}
\]

每次预测后归一化四元数。偏置的预测均值保持不变，其不确定性通过随机游走增加。

连续误差模型的主要雅可比结构为：

\[
A=\begin{bmatrix}
0&I&0&0&0\\
0&0&-R[f]_\times&-R&0\\
0&0&-[\omega]_\times&0&-I\\
0&0&0&0&0\\
0&0&0&0&0
\end{bmatrix}.
\]

代码的 `prediction_matrices()` 使用上述中点离散预测的解析雅可比，包含中点姿态对陀螺仪偏置的影响。
它随当前姿态、角速度和比力变化，并已与 15 个误差方向的中心有限差分逐列核对。

\[
P^-=F P^+ F^T+Q.
\]

加速度和陀螺仪噪声按离散输入雅可比传播；偏置随机游走分别在相应协方差块增加
\(\sigma_{ba}^2\Delta t I\) 与 \(\sigma_{bg}^2\Delta t I\)。

飞行控制配置另加独立的连续世界系加速度模型误差，密度为
\(\sigma_m=0.3\ \mathrm{m/s^2/\sqrt{Hz}}\)。它补充惯性预测与飞控位置模型之间
未被逐样本 IMU 噪声涵盖的动态差异，不修改位置观测门限或控制保护。
其位置、速度协方差增量为
\(Q_m=\sigma_m^2[\Delta t^3 I/3,\ \Delta t^2 I/2;\ \Delta t^2 I/2,\ \Delta t I]\)。
该项随实际时间积分，延迟更新切分 IMU 区间时仍保留相应模型不确定性。
单独启动估计器默认密度为 0，保持原比较基线；`eskf_flight_control.launch` 明确启用 0.3。

## 位置更新、注入与重置

\[
z=p+\nu,\qquad H=[I\;0\;0\;0\;0],\qquad
R_p=\operatorname{diag}(0.03^2,0.03^2,0.04^2).
\]

\[
r=z-p^-,\quad S=HP^-H^T+R_p,\quad
K=P^-H^TS^{-1},\quad \delta\hat x=Kr.
\]

实现用线性方程求解代替显式求逆，并采用 Joseph 协方差更新。
将估计误差注入名义状态：

\[
\begin{aligned}
p^+&=p^-+\delta\hat p,&v^+&=v^-+\delta\hat v,\\
q^+&=q^-\otimes\operatorname{Exp}_q(\delta\hat\theta),\\
b_a^+&=b_a^-+\delta\hat b_a,&b_g^+&=b_g^-+\delta\hat b_g.
\end{aligned}
\]

随后将误差均值重置为零，并用姿态重置雅可比 \(J_r(\delta\hat\theta)\) 变换协方差。
通过位置与姿态、速度、偏置之间的交叉协方差，一次位置更新可以修正这些状态。

## 标定、时间和有效性检查

- 连续静止至少 30 秒且样本数不少于 100。使用上游有效姿态估计机体系加速度偏置，使用静止角速度均值估计陀螺仪偏置。
- 角速度、加速度模长、姿态变化、位置跨度或样本标准差超限时，重新开始标定窗口；因此启动后等待时间可能超过 30 秒。
- 上游姿态仅用于标定和初始化，运行中由陀螺仪传播姿态；缺失上游姿态不能用单位四元数代替来完成初始化。
- 时间回退重新标定；IMU 间隔超过 0.10 秒，或位置更新中断超过 3 秒，停止输出并等待新位置初始化。
- 单调位置时间戳、5 m/s 位置变化速度门限和 NIS 门限共同检查观测。
- 最多保留 0.25 秒的 IMU 历史。延迟位置在其时间戳处更新，再重放后续 IMU；过旧、过度超前或倒序的位置被拒绝。
- 配置的 `frame_id` 必须与输入位置坐标系一致；节点不自动执行坐标系转换。

## 参数

配置文件：`src/gnss_filter/config/imu_position_eskf.yaml`。

| 参数 | 初值 | 含义 |
|---|---:|---|
| `position_sigma` | 0.03 m | 水平位置观测标准差；平方进入 R |
| `vertical_position_sigma` | 0.04 m | 垂直位置观测标准差 |
| `acceleration_noise` | 0.30 m/s² | 每个 IMU 样本的加速度噪声标准差 |
| `gyro_noise` | 0.015 rad/s | 每个 IMU 样本的角速度噪声标准差 |
| `acceleration_model_density` | 独立估计器 0；飞行控制 0.3 m/s²/√Hz | 连续加速度模型误差密度，平方进入 Q；不替换 IMU 噪声 |
| `bias_random_walk` | 0.002 m/s²/√s | 加速度偏置随机游走强度 |
| `gyro_bias_random_walk` | 0.0002 rad/s/√s | 陀螺仪偏置随机游走强度 |
| `initial_attitude_sigma` | 0.05 rad | 初始局部姿态误差标准差 |
| `initial_accel_bias_sigma` | 0.10 m/s² | 初始加速度偏置误差标准差 |
| `initial_gyro_bias_sigma` | 0.01 rad/s | 初始陀螺仪偏置误差标准差 |
| `innovation_gate` | 16.27 | 三维位置归一化创新平方门限 |

这些是建模设置，不能当成传感器实测精度。飞行控制的模型误差项于 2026-10-25
根据起飞录包中的惯性预测与飞控位置分歧引入，属于录包指导的调参，不能作为独立精度验证。
近似重放只恢复了记录中的协方差对角线，未恢复完整交叉协方差；飞控位置也不是测量真值。
起飞段的一致性结果不覆盖着地冲击，也不证明完整方形飞行已成功。

## 启动与数据输出

已有飞控桥接和 ROS master 时，只启动估计节点：

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
roslaunch gnss_filter imu_position_eskf.launch
rosrun gnss_filter check_ekf_live.py --duration 45 \
  --odom-topic /odom_global_eskf --status-topic /imu_position_eskf/status
```

从空闲串口启动完整只读链路：

```bash
roslaunch fcu_core fcu_pi_uart_eskf_ground.launch
```

同一个飞控串口只运行一个桥接器；已有桥接时使用前一个估计器单独启动命令。

输出 `/odom_global_eskf`，状态 `/imu_position_eskf/status`。
Odometry 的位置和姿态在 map 坐标系，twist 遵循 ROS 定义，在 `child_frame_id` 的机体系中。
状态 JSON 同时提供 `velocity_world_mps`。因此不能假定新输出 twist 的三个数可直接替代旧节点的世界系速度。
输出的姿态是 ESKF 估计值，角速度扣除估计的陀螺仪偏置，并发布传播后的协方差。

## 当前证据边界

静止状态下，位置观测不能提供绝对航向约束，航向不确定性可能持续增长。
这里没有重复将上游可能相关的姿态作为独立观测融合，也没有额外添加未经确认的零速度约束。
后续航向与动态验证需要有激励的运动数据或独立航向/定位参考。

现场数据支持静态速度稳定性与短时位置缺测预测的比较；未取得独立定位真值，未验证真实飞行的绝对精度。
2026-10-22 的验证仅运行独立估计输出，详见 [静态验证报告](../analysis/eskf_20261022/report.md)。
2026-10-23 已增加并部署融合位置控制接口，详见 [控制接入与 5 米方形实验记录](../analysis/eskf_control_20261023/report.md)。

## 融合位置如何进入控制

统一主方程、符号定义、与原控制器的关系及论文表述见 [原有控制方法与 ESKF 位置反馈的统一表达](eskf_integrated_control_equations.md)。

现有飞控通过 `/fcu_bridge_001/square_target` 接收位置目标，内部位置反馈未开放替换接口。
外部节点使用同一坐标系的位置指令补偿：

\[
p_{\mathrm{cmd}}=p_{\mathrm{ref}}+p_{\mathrm{raw}}-p_{\mathrm{ESKF}},\qquad
p_{\mathrm{cmd}}-p_{\mathrm{raw}}=p_{\mathrm{ref}}-p_{\mathrm{ESKF}}.
\]

这使位置内环的目标误差对应融合位置误差，前提是飞控内环反馈与上报位置一致。
节点以 20 Hz 更新补偿目标，飞控继续执行自身的姿态和电机控制。
这里的 ESKF 观测是桥接提供的局部位置；`NavSatFix` 用于定位质量检查，未重复融合经纬度。
共享位置源的绝对偏差仍需要独立定位参考才能检验。

控制服务前缀为 `/eskf_control`，实验航点输入为 `/eskf_control/target`。
待命阶段自动完成 30 秒静止标定。用户启动实验后，先打开录包，再执行解锁和起飞；
融合控制入口不再追加旧脚本的 5 秒静止等待。起飞与飞行状态仍以实际遥测为准。
电压达到或低于 **5.1 V** 时请求降落。
