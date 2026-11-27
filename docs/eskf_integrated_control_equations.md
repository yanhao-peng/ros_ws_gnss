# 原有控制方法与 ESKF 位置反馈的统一表达

本文按 2026-10-26 成功实飞所使用的工程实现整理。核心是：保留原有飞控控制器，通过参考位置补偿接入 ESKF 位置估计。下文主方程对应已经实现的控制接口，不将尚未验证的控制律或独立传感器引入方法描述。

2026-10-29 补充：原 IMU—位置融合方法与当前 ESKF 的完整估计方程，见 [IMU—位置融合方法的 ESKF 数学表达](imu_position_eskf_method_equations.md)。该文区分了原融合算法与保留的飞控控制器，并给出与代码一致的离散雅可比和噪声模型。

## 1. 推荐的统一主方程

\[
\boxed{
\mathbf p^{\mathrm{cmd}}_k
=\mathbf p^{\mathrm{ref}}_k
+\underbrace{\left(
\mathbf p^{\mathrm{FCU}}_k
-\hat{\mathbf p}^{\mathrm{ESKF}}_k
\right)}_{\displaystyle\Delta\mathbf p^{\mathrm{ESKF}}_k}
}
\tag{1}
\]

其中各位置量都在同一个 `map` 坐标系，单位为 m：

| 符号 | 含义 | 对应实现 |
|---|---|---|
| \(\mathbf p^{\mathrm{ref}}_k\in\mathbb R^3\) | 当前航点的期望位置 | `desired`，由方形航线给定 |
| \(\mathbf p^{\mathrm{FCU}}_k\in\mathbb R^3\) | 飞控上报、当时可用的局部位置 | `raw[1]`，来自 `/odom_global_001` |
| \(\hat{\mathbf p}^{\mathrm{ESKF}}_k\in\mathbb R^3\) | 基于 IMU 和飞控局部位置得到的 ESKF 位置估计 | `fused[1]`，来自 `/odom_global_eskf` |
| \(\Delta\mathbf p^{\mathrm{ESKF}}_k\) | 参考位置的补偿项 | `raw[1] - fused[1]` |
| \(\mathbf p^{\mathrm{cmd}}_k\in\mathbb R^3\) | 实际发给飞控的位置指令 | `desired + correction` |

式（1）中的 \(k\) 表示外部补偿指令的更新时刻，使用该时刻已接收到的有效数据，不表示两个位置话题必然具有完全相同的采样时间戳。当前补偿节点的标称更新频率为 20 Hz。

直观解释：把原有控制器继续使用的飞控位置反馈，与我们希望使用的 ESKF 位置估计之间的差值，加到参考位置上，使融合估计参与位置误差的形成。

## 2. 为什么能够与原有控制方法结合

若在同一时刻、同一坐标系中，飞控内部用于位置误差计算的反馈等于上述上报位置，则有

\[
\begin{aligned}
\mathbf e^{\mathrm{FCU}}_k
&=\mathbf p^{\mathrm{cmd}}_k-\mathbf p^{\mathrm{FCU}}_k\\
&=\mathbf p^{\mathrm{ref}}_k
+\mathbf p^{\mathrm{FCU}}_k
-\hat{\mathbf p}^{\mathrm{ESKF}}_k
-\mathbf p^{\mathrm{FCU}}_k\\
&=\mathbf p^{\mathrm{ref}}_k-\hat{\mathbf p}^{\mathrm{ESKF}}_k.
\end{aligned}
\tag{2}
\]

因此，在上述条件下，原有位置控制器所接收的位置误差等价于“参考位置减去 ESKF 估计位置”。参考补偿不要求改写原有飞控内部的位置、速度、姿态或电机控制器。

如果论文需要在一行中同时表示估计器和原控制器，可用以下**框架记号**：

\[
\mathbf u_k
=\mathcal C_{\mathrm{orig}}\!\left(
\mathbf p^{\mathrm{ref}}_k-
\mathbf S_p\,\mathcal E_{\boldsymbol\theta}
\!\left(\mathcal I_{0:k},\mathcal Z_{0:k};\hat{\mathbf x}_0,\mathbf P_0\right),
\boldsymbol\xi^{\mathrm{FCU}}_k
\right).
\tag{3}
\]

- \(\mathcal C_{\mathrm{orig}}\)：原有飞控控制器的抽象记号，表示保留的控制方法，不是另行实现或已辨识出的新控制律。
- \(\mathcal E_{\boldsymbol\theta}\)：当前 ESKF 的递推估计过程，包含传播、有效位置观测更新、偏置估计和实际配置参数。
- \(\mathcal I_{0:k}\)：截至当前的有效 IMU 测量历史，含加速度和角速度；\(\mathcal Z_{0:k}\)：截至当前的飞控局部位置观测历史。两个历史允许异步采样。
- \(\hat{\mathbf x}_0,\mathbf P_0\)：估计器初始化状态与协方差；\(\boldsymbol\theta\)：滤波噪声、观测与有效性配置。
- \(\mathbf S_p=[\mathbf I_3\ \mathbf 0_{3\times13}]\)：从 16 个存储分量的名义状态中选取位置，因而 \(\mathbf S_p\mathcal E_{\boldsymbol\theta}=\hat{\mathbf p}^{\mathrm{ESKF}}_k\)。
- \(\boldsymbol\xi^{\mathrm{FCU}}_k\)：原有控制器继续使用的其他反馈和内部状态，例如速度、姿态与积分状态；这些量并未全部替换为 ESKF 输出。
- \(\mathbf u_k\)：原有控制器的控制输出的抽象记号；外部 ROS 节点实际发送的是式（1）的位置指令，并不直接计算电机推力。

论文中建议以**式（1）作为实现主方程**；式（3）用于说明整体估计—控制框架。除非另有原控制器的明确推导，不应把 \(\mathcal C_{\mathrm{orig}}\) 随意展开成新的 PID、滑模或 MPC 控制律。

## 3. 时序与内部反馈不完全一致时的精确关系

飞控内部反馈、上报位置和外部补偿指令并非天然同步。设 \(\mathbf p^{\mathrm{int}}_{\mathrm{FCU}}(t)\) 为实际内部反馈；外部指令在两次更新间保持不变，则对 \(t_k\le t<t_{k+1}\)：

\[
\mathbf e^{\mathrm{FCU}}(t)
=\mathbf p^{\mathrm{ref}}_k-\hat{\mathbf p}^{\mathrm{ESKF}}_k
+\underbrace{\left[\mathbf p^{\mathrm{FCU}}_k
-\mathbf p^{\mathrm{int}}_{\mathrm{FCU}}(t)\right]}_{\boldsymbol\varepsilon_{\mathrm{fb}}(t)}.
\tag{4}
\]

式（2）的理想等价对应 \(\boldsymbol\varepsilon_{\mathrm{fb}}=0\)。通信延迟、不同采样时刻、内部额外滤波、参考平滑、限幅等均可能影响实际闭环响应，不能把代数补偿本身当作完整飞控闭环等价或稳定性证明。

## 4. ESKF 在主方程中的具体含义

名义状态有 16 个存储分量：

\[
\hat{\mathbf x}
=\left[
\hat{\mathbf p}^{\mathsf T},\hat{\mathbf v}^{\mathsf T},
\hat{\mathbf q}^{\mathsf T},\hat{\mathbf b}_a^{\mathsf T},
\hat{\mathbf b}_g^{\mathsf T}
\right]^{\mathsf T}.
\tag{5}
\]

其中四元数 \(\hat{\mathbf q}\) 为单位四元数，有 4 个存储分量、3 个独立姿态误差。对应误差状态为 15 维：

\[
\delta\mathbf x=
\left[\delta\mathbf p^{\mathsf T},\delta\mathbf v^{\mathsf T},
\delta\boldsymbol\theta^{\mathsf T},\delta\mathbf b_a^{\mathsf T},
\delta\mathbf b_g^{\mathsf T}\right]^{\mathsf T}.
\tag{6}
\]

当前实现利用去偏置 IMU 数据和中点姿态进行传播，利用飞控局部位置进行观测更新。令 \(\mathbf z_k=\mathbf p^{\mathrm{FCU}}_k\)，位置更新可写为

\[
\begin{aligned}
\mathbf r_k&=\mathbf z_k-\hat{\mathbf p}^{-}_k,\\
\mathbf K_k&=\mathbf P^{-}_k\mathbf H^{\mathsf T}
\left(\mathbf H\mathbf P^{-}_k\mathbf H^{\mathsf T}+\mathbf R_p\right)^{-1},
\qquad \mathbf H=[\mathbf I_3\ \mathbf 0_{3\times12}],\\
\delta\hat{\mathbf x}_k&=\mathbf K_k\mathbf r_k,\qquad
\hat{\mathbf x}^{+}_k=\hat{\mathbf x}^{-}_k\boxplus\delta\hat{\mathbf x}_k.
\end{aligned}
\tag{7}
\]

式（7）仅用于通过有效性与 NIS 检查的观测。\(\boxplus\) 表示位置、速度和偏置的加性注入，以及右乘四元数姿态误差注入；实际实现采用 Joseph 协方差更新和姿态误差重置。位置观测较慢或暂未到达时，ESKF 使用 IMU 传播，不能理解为每个 IMU 时刻都有新的独立位置观测。

飞行配置中保留新增的连续加速度模型误差项：

\[
\mathbf Q_m(\Delta t)=\sigma_m^2
\begin{bmatrix}
\frac{\Delta t^3}{3}\mathbf I_3 & \frac{\Delta t^2}{2}\mathbf I_3 & \mathbf 0_{3\times9}\\
\frac{\Delta t^2}{2}\mathbf I_3 & \Delta t\mathbf I_3 & \mathbf 0_{3\times9}\\
\mathbf 0_{9\times3} & \mathbf 0_{9\times3} & \mathbf 0_{9\times9}
\end{bmatrix},
\qquad \sigma_m=0.3\ \mathrm{m\,s^{-3/2}}.
\tag{8}
\]

该项加在原逐样本 IMU 噪声和偏置随机游走形成的过程协方差之外；它改变传播不确定性的建模，不直接给位置估计加任意修正量。具体非线性传播、雅可比、初始化与延迟更新见 `imu_position_eskf.md`。

这里的输入位置是飞控上报的局部位置，不应称为未经处理的 GNSS 真值。当前 `NavSatFix` 用于定位质量检查，经纬度没有直接重复送入 ESKF；上游姿态用于校准和初始化，运行中不是额外的独立姿态观测。

## 5. 与已经完成的飞行实验对应

- 式（1）用于飞行活动阶段且反馈检查有效时。超限处理是拒绝指令或请求降落，不应将其写成未实现的连续饱和控制律。
- 本次沿用 1 m 高度、5 m 方形边长、0.5 m 角点到达半径、连续停留 2 s，参考点是分段航点，不是另行定义的恒速时间参数轨迹。
- 保留电压达到或低于 5.1 V 时请求降落，以及反馈过期、融合故障、定位失效和边界保护。
- 该方法已在单次室外四边实飞中运行；完成航线可以说明本次端到端流程可执行，不能单凭该次结果推导全局稳定性、绝对定位精度或相对基线的性能提升。

## 6. 可用于论文的方法描述

为将 ESKF 位置估计接入既有飞控控制框架，本文采用参考位置补偿方式。设期望位置为 \(\mathbf p^{\mathrm{ref}}_k\)，飞控上报局部位置为 \(\mathbf p^{\mathrm{FCU}}_k\)，基于 IMU 与局部位置观测得到的 ESKF 估计为 \(\hat{\mathbf p}^{\mathrm{ESKF}}_k\)。按照式（1）生成补偿后的位置指令，使飞控位置误差在上报位置与内部反馈一致、时序对齐的条件下等价于 \(\mathbf p^{\mathrm{ref}}_k-\hat{\mathbf p}^{\mathrm{ESKF}}_k\)。该设计保留原有飞控控制器，通过参考输入引入融合位置反馈。实际系统对数据新鲜度、估计协方差、定位有效性和运行边界进行检查，在不满足运行条件时退出航线跟踪并请求降落。

## 7. 工程对应关系（复核用）

- `src/gnss_filter/src/gnss_filter/feedback_control.py`：`checked_feedback()` 计算补偿项，`command()` 实现式（1）。
- `src/gnss_filter/scripts/eskf_position_control_node.py`：以标称 20 Hz 更新并发布补偿目标，维护飞行阶段和录包。
- `src/gnss_filter/src/gnss_filter/eskf.py`：非线性预测、位置观测更新及模型误差协方差。
- `src/gnss_filter/src/gnss_filter/eskf_runtime.py`：静止校准、时间与数据有效性管理、延迟位置更新。
- `src/gnss_filter/launch/eskf_flight_control.launch`：本次控制配置的模型误差密度 0.3、起飞高度 1.0 m、降落阈值 5.1 V。

本文件仅整理数学表达，未修改程序、已验证参数或飞控设置。
