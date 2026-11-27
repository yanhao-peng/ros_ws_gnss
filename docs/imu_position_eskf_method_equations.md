# IMU—位置融合方法的 ESKF 数学表达

整理日期：2026-10-29。本文逐项对应当前工程中的预测、位置更新、误差注入、协方差重置和位置反馈补偿实现。本文中的“原有方法”指原来的 IMU 预测、位置观测修正及加速度残余偏置估计方法；当前方法将其扩展为包含姿态和两类 IMU 偏置的 ESKF。

## 0. GNSS/GPS 观测在哪里进入方法

本文有两条输入路径：IMU 的加速度和角速度进入 ESKF 预测；GNSS 模式下，含 GNSS 信息的飞控局部位置进入 ESKF 观测修正。下表区分传感器来源、飞控内部处理与树莓派上的 ESKF，避免将位置观测抽象为 Z 后掩盖 GNSS 的作用。

| 数据来源 | 当前实现中的路径 |
|---|---|
| IMU 比力和角速度 | `/imu_global_001` → ESKF 非线性预测 |
| GPS/GNSS 定位 | 飞控 GNSS 位置处理 → `/odom_global_001` 的水平位置 → ESKF 位置修正 |
| 飞控高度估计 | `/odom_global_001` 的高度分量 → 同一次三维位置修正 |

上游 GNSS 经纬高测量可以记为

\[
\boldsymbol\ell_j^{\mathrm G}
=\begin{bmatrix}\varphi_j&\lambda_j&h_j\end{bmatrix}^{\mathsf T}.
\tag{G1}
\]

其中纬度为 \(\varphi\)，经度为 \(\lambda\)，GNSS 高度为 \(h\)，\(j\) 为 GNSS 测量序号；\(\mathcal G_{0:k}\) 表示截至当前可用的 GNSS 测量历史。现存飞控源码在 GNSS 分支中输出内部 `ekf_gnss` 的水平位置，高度由 `get_pos_z()` 的高度估计分支提供。

令 \(\mathcal F_{xy}^{\mathrm{FCU}}\) 表示上游飞控的水平位置处理过程，\(\boldsymbol\xi_k^{\mathrm{FCU}}\) 表示其其他输入和内部状态，\(\hat h_k^{\mathrm{FCU}}\) 表示其高度估计。上游飞控位置以 cm 表达时，桥接器形成实际送入 ESKF 的观测：

\[
\begin{aligned}
\tilde{\mathbf p}_k^{\mathrm{FCU}}
&=\begin{bmatrix}
\mathcal F_{xy}^{\mathrm{FCU}}(\mathcal G_{0:k},\boldsymbol\xi_k^{\mathrm{FCU}})\\
\hat h_k^{\mathrm{FCU}}
\end{bmatrix},\\
\mathbf z_k\equiv\mathbf z_k^{\mathrm{loc,FCU}}
&=0.01\operatorname{diag}(1,-1,1)\tilde{\mathbf p}_k^{\mathrm{FCU}}.
\end{aligned}
\tag{G2}
\]

式（G2）的 0.01 对应 cm 到 m，负号对应桥接器的 Y 轴转换；\(\mathbf z_k^{\mathrm{loc,FCU}}\) 就是 `/odom_global_001` 中的位置。\(\mathcal F_{xy}^{\mathrm{FCU}}\) 是数据来源的抽象记号，不代表本文重新实现或推导了原厂内部滤波器；\(\mathcal G\) 也不表示树莓派另外订阅了原始 GNSS 测量。

GNSS 信息具体进入下列创新，再由卡尔曼增益修正名义状态：

\[
\boxed{
\begin{aligned}
\mathbf r_k^{\mathrm{pos}}
&=\begin{bmatrix}
\mathbf z_{xy,k}^{\mathrm{loc,FCU}}-\hat{\mathbf p}_{xy,k}^-\\
z_{z,k}^{\mathrm{loc,FCU}}-\hat p_{z,k}^-
\end{bmatrix},\\
\delta\hat{\mathbf x}_k&=\mathbf K_k\mathbf r_k^{\mathrm{pos}},\qquad
\hat{\mathbf x}_k^+=\hat{\mathbf x}_k^-\boxplus\delta\hat{\mathbf x}_k.
\end{aligned}}
\tag{G3}
\]

在 GNSS 定位模式下，创新的前两维含有 GNSS 的水平位置约束；第三维使用飞控高度估计，不能将整个三维观测直接称为原始 GPS 经纬高测量。本文当前实现应称为“IMU 与 GNSS 辅助飞控位置的分层融合”。`NavSatFix` 经纬度未作为第二份独立观测重复输入，并不表示系统没有使用 GPS/GNSS 修正。

## 1. 符号与状态

世界坐标系为 `map/NWU`，机体坐标系为 `FLU`。位置、速度在世界系表达，加速度计与陀螺仪偏置在机体系表达。四元数采用 XYZW 存储，表示从机体系到世界系的旋转，使用右乘姿态误差。

| 符号 | 定义 |
|---|---|
| \(\mathbf p,\mathbf v\in\mathbb R^3\) | 位置、速度 |
| \(\mathbf q\in\mathbb S^3\) | 单位姿态四元数，有 4 个存储分量 |
| \(\mathbf b_a,\mathbf b_g\in\mathbb R^3\) | 加速度计偏置、陀螺仪偏置 |
| \(\mathbf f_{m,k},\boldsymbol\omega_{m,k}\) | IMU 测得的比力、角速度 |
| \(\mathbf z_k\equiv\mathbf z_k^{\mathrm{loc,FCU}}\) | 飞控局部位置观测；GNSS 模式下水平分量含 GNSS 信息 |
| \(\mathbf R(\mathbf q)\) | 机体系到世界系的旋转矩阵 |
| \(\mathbf g_c=[0,0,9.80665]^{\mathsf T}\) | 从旋转后的比力中减去的重力补偿向量 |
| \(\hat{(\cdot)}\)、\((\cdot)^-\)、\((\cdot)^+\) | 估计值、观测修正前、观测修正并重置后 |
| \(\mathbf P\in\mathbb R^{15\times15}\) | 误差状态协方差 |
| \(\mathbf R_p\in\mathbb R^{3\times3}\) | 位置观测噪声协方差 |
| \(\mathbf S_k\in\mathbb R^{3\times3}\) | 位置创新协方差，与 ESKF 名称中的 State 无关 |

名义状态与误差状态分别定义为

\[
\hat{\mathbf x}_k=
\begin{bmatrix}
\hat{\mathbf p}_k^{\mathsf T}&\hat{\mathbf v}_k^{\mathsf T}&
\hat{\mathbf q}_k^{\mathsf T}&\hat{\mathbf b}_{a,k}^{\mathsf T}&
\hat{\mathbf b}_{g,k}^{\mathsf T}
\end{bmatrix}^{\mathsf T},\qquad
\delta\mathbf x_k=
\begin{bmatrix}
\delta\mathbf p_k^{\mathsf T}&\delta\mathbf v_k^{\mathsf T}&
\delta\boldsymbol\theta_k^{\mathsf T}&\delta\mathbf b_{a,k}^{\mathsf T}&
\delta\mathbf b_{g,k}^{\mathsf T}
\end{bmatrix}^{\mathsf T}\in\mathbb R^{15}.
\tag{1}
\]

名义状态有 16 个存储分量；姿态误差只有 3 维，因此协方差为 15×15。真实状态与名义状态之间的位置、速度和偏置采用加性误差，姿态采用

\[
\mathbf q_{\mathrm{true}}=\hat{\mathbf q}\otimes
\operatorname{Exp}_q(\delta\boldsymbol\theta),\qquad
\operatorname{Exp}_q(\boldsymbol\phi)=
\begin{bmatrix}
\dfrac{\sin(\|\boldsymbol\phi\|/2)}{\|\boldsymbol\phi\|}\boldsymbol\phi\\
\cos(\|\boldsymbol\phi\|/2)
\end{bmatrix}.
\tag{2}
\]

\(\boldsymbol\phi=\mathbf0\) 时取连续极限。\(\otimes\) 为四元数乘法。

## 2. IMU 驱动的名义状态预测

令 \(\Delta t_k=t_k-t_{k-1}\)。索引 \(k\) 表示按测量时间排序的计算节点；位置时间戳落在一个 IMU 区间内时，该区间会被切分。观测修正仅在有有效位置观测时执行。

先扣除两类偏置，并计算区间中点姿态：

\[
\begin{aligned}
\hat{\mathbf f}_k&=\mathbf f_{m,k}-\hat{\mathbf b}_{a,k-1}^{+},\\
\hat{\boldsymbol\omega}_k&=\boldsymbol\omega_{m,k}-\hat{\mathbf b}_{g,k-1}^{+},
\qquad\boldsymbol\phi_k=\hat{\boldsymbol\omega}_k\Delta t_k,\\
\hat{\mathbf q}_{h,k}&=\hat{\mathbf q}_{k-1}^{+}\otimes
\operatorname{Exp}_q(\boldsymbol\phi_k/2),\\
\hat{\mathbf a}_k&=\mathbf R(\hat{\mathbf q}_{h,k})\hat{\mathbf f}_k-\mathbf g_c.
\end{aligned}
\tag{3}
\]

当前代码采用区间内恒定机体系 IMU 输入和中点姿态进行平移积分：

\[
\boxed{
\begin{aligned}
\hat{\mathbf p}_k^-&=\hat{\mathbf p}_{k-1}^{+}
+\hat{\mathbf v}_{k-1}^{+}\Delta t_k
+\tfrac12\hat{\mathbf a}_k\Delta t_k^2,\\
\hat{\mathbf v}_k^-&=\hat{\mathbf v}_{k-1}^{+}+\hat{\mathbf a}_k\Delta t_k,\\
\hat{\mathbf q}_k^-&=\hat{\mathbf q}_{k-1}^{+}\otimes\operatorname{Exp}_q(\boldsymbol\phi_k),\\
\hat{\mathbf b}_{a,k}^-&=\hat{\mathbf b}_{a,k-1}^{+},\qquad
\hat{\mathbf b}_{g,k}^-=\hat{\mathbf b}_{g,k-1}^{+}.
\end{aligned}}
\tag{4}
\]

每次传播后对四元数归一化。偏置预测均值保持不变，其不确定性通过随机游走增大。上游姿态用于静止标定和初始化，运行中姿态由陀螺仪传播，并非每步直接使用上游姿态替代上述预测。

## 3. 协方差预测与过程噪声

误差状态的离散传播与协方差预测为

\[
\delta\mathbf x_k^-=\mathbf F_k\delta\mathbf x_{k-1}^{+}
+\mathbf L_k\mathbf n_k+\mathbf w_{b,k}+\mathbf w_{m,k},\qquad
\boxed{\mathbf P_k^-=\mathbf F_k\mathbf P_{k-1}^{+}\mathbf F_k^{\mathsf T}+\mathbf Q_k}.
\tag{5}
\]

这里的 \(\mathbf F_k,\mathbf L_k\) 对应式（4）的解析雅可比，详见附录 A；代码不是简单使用 \(\mathbf I+\mathbf A\Delta t\) 替代中点离散雅可比。各噪声项在滤波模型中按相互独立处理：

\[
\begin{aligned}
\mathbf Q_k={}&\mathbf L_k
\operatorname{diag}(\sigma_a^2\mathbf I_3,\sigma_g^2\mathbf I_3)
\mathbf L_k^{\mathsf T}\\
&+\operatorname{diag}\!\left(
\mathbf0_{3\times3},\mathbf0_{3\times3},\mathbf0_{3\times3},
\sigma_{ba}^2\Delta t_k\mathbf I_3,
\sigma_{bg}^2\Delta t_k\mathbf I_3\right)+\mathbf Q_{m,k},\\
\mathbf Q_{m,k}={}&\sigma_m^2
\begin{bmatrix}
\dfrac{\Delta t_k^3}{3}\mathbf I_3&\dfrac{\Delta t_k^2}{2}\mathbf I_3&\mathbf0_{3\times9}\\
\dfrac{\Delta t_k^2}{2}\mathbf I_3&\Delta t_k\mathbf I_3&\mathbf0_{3\times9}\\
\mathbf0_{9\times3}&\mathbf0_{9\times3}&\mathbf0_{9\times9}
\end{bmatrix}.
\end{aligned}
\tag{6}
\]

\(\sigma_a,\sigma_g\) 是逐样本 IMU 噪声标准差；\(\sigma_{ba},\sigma_{bg}\) 是偏置随机游走密度；\(\sigma_m\) 是独立连续世界系加速度模型误差密度。飞行配置采用 \(\sigma_m=0.3\ \mathrm{m\,s^{-3/2}}\)；单独估计器的默认值为 0。模型误差项增加预测不确定性，不直接给位置添加人为偏移。

## 4. GNSS 辅助位置观测与卡尔曼修正

使用式（G2）的 GNSS 辅助飞控局部位置，建立有效位置观测模型与误差观测雅可比：

\[
\mathbf z_k\equiv\mathbf z_k^{\mathrm{loc,FCU}}=\mathbf p_k+\boldsymbol\nu_{p,k},\qquad
\boldsymbol\nu_{p,k}\sim\mathcal N(\mathbf0,\mathbf R_p),\qquad
\mathbf H=\begin{bmatrix}\mathbf I_3&\mathbf0_{3\times12}\end{bmatrix},
\qquad
\mathbf R_p=\operatorname{diag}(0.03^2,0.03^2,0.04^2)\ \mathrm{m^2}.
\tag{7}
\]

创新、创新协方差与卡尔曼增益为

\[
\begin{aligned}
\mathbf r_k&=\mathbf z_k^{\mathrm{loc,FCU}}-\hat{\mathbf p}_k^-,\\
\mathbf S_k&=\mathbf H\mathbf P_k^-\mathbf H^{\mathsf T}+\mathbf R_p,\\
\mathbf K_k&=\mathbf P_k^-\mathbf H^{\mathsf T}\mathbf S_k^{-1},\\
\delta\hat{\mathbf x}_k&=\mathbf K_k\mathbf r_k.
\end{aligned}
\tag{8}
\]

增益通过线性方程求解。融合权重由预测协方差和位置观测协方差决定；\(\mathbf R_p\) 是飞控局部位置观测的建模协方差，不是原始 GNSS 实测协方差，其值固定配置。

对 \(\boldsymbol\eta\in\{\mathbf p,\mathbf v,\boldsymbol\theta,\mathbf b_a,\mathbf b_g\}\)，相应更新块可统一写为

\[
\delta\hat{\boldsymbol\eta}_k
=\mathbf P_{\eta p,k}^{-}
\left(\mathbf P_{pp,k}^{-}+\mathbf R_p\right)^{-1}\mathbf r_k.
\tag{9}
\]

这说明位置观测可以通过交叉协方差间接修正速度、姿态和两类偏置。是否获得充分约束取决于运动激励及观测条件；静止位置观测不能单独确定绝对航向。

代码还对观测执行归一化创新平方检查：

\[
\operatorname{NIS}_k=\mathbf r_k^{\mathsf T}\mathbf S_k^{-1}\mathbf r_k
\le\gamma,\qquad\gamma=16.27.
\tag{10}
\]

只有通过时间、位置变化速度和 NIS 检查的观测才执行式（8）的修正。观测被拒绝或本步没有位置观测时，保留预测状态及协方差。

## 5. 误差注入与协方差重置

将式（8）的 15 维小误差注入名义状态：

\[
\boxed{
\begin{aligned}
\hat{\mathbf p}_k^{+}&=\hat{\mathbf p}_k^-+\delta\hat{\mathbf p}_k,\\
\hat{\mathbf v}_k^{+}&=\hat{\mathbf v}_k^-+\delta\hat{\mathbf v}_k,\\
\hat{\mathbf q}_k^{+}&=\hat{\mathbf q}_k^-\otimes
\operatorname{Exp}_q(\delta\hat{\boldsymbol\theta}_k),\\
\hat{\mathbf b}_{a,k}^{+}&=\hat{\mathbf b}_{a,k}^-+\delta\hat{\mathbf b}_{a,k},\\
\hat{\mathbf b}_{g,k}^{+}&=\hat{\mathbf b}_{g,k}^-+\delta\hat{\mathbf b}_{g,k}.
\end{aligned}}
\tag{11}
\]

式（11）简记为 \(\hat{\mathbf x}_k^+=\hat{\mathbf x}_k^-\boxplus\delta\hat{\mathbf x}_k\)。\(\boxplus\) 包含四元数的右乘更新，不能把四元数直接当作三个欧拉角相加。

先使用 Joseph 形式更新协方差，再用姿态重置雅可比变换到新的误差坐标：

\[
\begin{aligned}
\bar{\mathbf P}_k={}&(\mathbf I_{15}-\mathbf K_k\mathbf H)\mathbf P_k^-
(\mathbf I_{15}-\mathbf K_k\mathbf H)^{\mathsf T}
+\mathbf K_k\mathbf R_p\mathbf K_k^{\mathsf T},\\
\mathbf J_k={}&\operatorname{diag}\!\left(
\mathbf I_3,\mathbf I_3,\mathbf J_r(\delta\hat{\boldsymbol\theta}_k),
\mathbf I_3,\mathbf I_3\right),\\
\mathbf P_k^{+}={}&\mathbf J_k\bar{\mathbf P}_k\mathbf J_k^{\mathsf T},
\qquad\mathbb E[\delta\mathbf x_k^{+}]\leftarrow\mathbf0.
\end{aligned}
\tag{12}
\]

这里重置的是误差均值，不是把名义状态或协方差清零。实现还对四元数归一化，并对协方差作 \(\mathbf P\leftarrow(\mathbf P+\mathbf P^{\mathsf T})/2\) 数值对称化。\(\mathbf J_r\) 的定义见附录 A。

## 6. 融合位置如何进入飞行闭环

以 \(\ell\) 区别标称 20 Hz 的控制指令更新时刻，避免与 IMU/观测计算时刻混淆。各位置量使用同一世界坐标系。控制节点按当时收到的有效数据生成位置指令：

\[
\boxed{\mathbf p_{\ell}^{\mathrm{cmd}}
=\mathbf p_{\ell}^{\mathrm{ref}}
+\mathbf p_{\ell}^{\mathrm{up}}
-\hat{\mathbf p}_{\ell}^{\mathrm{ESKF}}.}
\tag{13}
\]

其中 \(\mathbf p^{\mathrm{ref}}\) 是航点参考，\(\mathbf p^{\mathrm{up}}\) 是飞控上报的局部位置，\(\hat{\mathbf p}^{\mathrm{ESKF}}\) 是最新有效融合位置。式（13）发送位置目标，保留现有飞控控制器及其其他反馈，不直接生成电机推力。

若上报位置与飞控内部位置反馈一致且时序对齐，则位置误差化为

\[
\mathbf e_{\ell}^{\mathrm{FCU}}
=\mathbf p_{\ell}^{\mathrm{cmd}}-\mathbf p_{\ell}^{\mathrm{up}}
=\mathbf p_{\ell}^{\mathrm{ref}}-\hat{\mathbf p}_{\ell}^{\mathrm{ESKF}}.
\tag{14}
\]

更一般地，若指令在 \([t_\ell,t_{\ell+1})\) 内保持不变，内部位置反馈为 \(\mathbf p^{\mathrm{int}}(t)\)，则

\[
\mathbf e^{\mathrm{FCU}}(t)
=\mathbf p_{\ell}^{\mathrm{ref}}-\hat{\mathbf p}_{\ell}^{\mathrm{ESKF}}
+\underbrace{\left[\mathbf p_{\ell}^{\mathrm{up}}-\mathbf p^{\mathrm{int}}(t)\right]}_{\boldsymbol\varepsilon_{\mathrm{fb}}(t)}.
\tag{15}
\]

因此式（14）是明确条件下的位置误差等价关系，不能替代整个飞控闭环的动态等价或稳定性证明。

## 7. 一组方程概括完整方法

令 \(\mathbf u_k^{\mathrm{IMU}}=(\mathbf f_{m,k},\boldsymbol\omega_{m,k})\)，\(f_{\mathrm{mid}}\) 为式（3）—（4）的非线性传播，\(\mathbf S_p=[\mathbf I_3\ \mathbf0_{3\times13}]\) 从名义状态取出位置。对通过检查的位置观测，当前方法可汇总为

\[
\boxed{
\begin{aligned}
\hat{\mathbf x}_k^-&=f_{\mathrm{mid}}(\hat{\mathbf x}_{k-1}^{+},\mathbf u_k^{\mathrm{IMU}},\Delta t_k),\\
\mathbf P_k^-&=\mathbf F_k\mathbf P_{k-1}^{+}\mathbf F_k^{\mathsf T}+\mathbf Q_k,\\
\mathbf K_k&=\mathbf P_k^-\mathbf H^{\mathsf T}
\left(\mathbf H\mathbf P_k^-\mathbf H^{\mathsf T}+\mathbf R_p\right)^{-1},\\
\delta\hat{\mathbf x}_k&=\mathbf K_k(\mathbf z_k^{\mathrm{loc,FCU}}-\hat{\mathbf p}_k^-),\\
\hat{\mathbf x}_k^{+}&=\hat{\mathbf x}_k^-\boxplus\delta\hat{\mathbf x}_k,\\
\mathbf P_k^{+}&=\mathbf J_k\left[
(\mathbf I_{15}-\mathbf K_k\mathbf H)\mathbf P_k^-
(\mathbf I_{15}-\mathbf K_k\mathbf H)^{\mathsf T}
+\mathbf K_k\mathbf R_p\mathbf K_k^{\mathsf T}\right]\mathbf J_k^{\mathsf T},\\
\mathbb E[\delta\mathbf x_k^{+}]&\leftarrow\mathbf0,\\
\mathbf p_{\ell}^{\mathrm{cmd}}&=\mathbf p_{\ell}^{\mathrm{ref}}
+\mathbf p_{\ell}^{\mathrm{up}}-\mathbf S_p\hat{\mathbf x}^{\mathrm{latest}}(t_\ell).
\end{aligned}}
\tag{16}
\]

式（16）的 \(\mathbf z_k^{\mathrm{loc,FCU}}\) 即式（G2）的飞控局部位置，GNSS 模式下通过水平分量引入 GNSS 约束。最新有效名义状态可能是最近一次观测更新后的结果，也可能已经继续由 IMU 传播，因此最后一行没有假定每次控制更新都恰好对应一次位置观测。

## 8. 与原方法的对应关系

原方法的九状态可写为

\[
\hat{\mathbf x}^{\mathrm{old}}
=\begin{bmatrix}\hat{\mathbf p}^{\mathsf T}&\hat{\mathbf v}^{\mathsf T}&
\hat{\mathbf b}_{\mathrm{res},w}^{\mathsf T}\end{bmatrix}^{\mathsf T},\qquad
\hat{\mathbf a}^{\mathrm{old}}
=\tilde{\mathbf R}(\mathbf f_m-\bar{\mathbf b}_{a,b})-\mathbf g_c
-\hat{\mathbf b}_{\mathrm{res},w}.
\tag{17}
\]

其中 \(\tilde{\mathbf R}\) 是外部给定姿态，\(\bar{\mathbf b}_{a,b}\) 是静止标定得到的机体系加速度偏置，\(\hat{\mathbf b}_{\mathrm{res},w}\) 是滤波在线估计的世界系残余加速度偏置。当前 ESKF 的偏置在机体系表达，不能将新旧两种偏置直接按三个数相等处理。

当前方法保留“惯性预测—位置修正—协方差决定增益”的结构，将外部给定姿态扩展为由陀螺仪传播并参与修正的姿态状态，并联合估计两类机体系偏置。两者是方法的扩展关系，不是先运行旧滤波器、再把旧输出当作独立观测送入 ESKF 的串联结构。

## 9. 与实现和论文表述相关的边界

- 位置观测 \(\mathbf z\) 来自 `/odom_global_001`。GNSS 模式下，GPS/GNSS 通过飞控水平位置处理进入该观测；它是含 GNSS 信息的局部位置估计，不是独立定位真值或未经处理的原始 GNSS。`NavSatFix` 当前用于定位质量检查，经纬度没有重复作为第二份独立位置观测融合。
- 上述加性位置噪声和固定 \(\mathbf R_p\) 是实现采用的建模假设。上游飞控位置与 IMU 可能相关，当前代码未显式建模二者的交叉噪声，不能据此宣称统计独立或全局最优。
- 初始位置取有效位置观测，初始速度为零，初始姿态取有效上游姿态；静止窗口至少 30 s、至少 100 个样本。标定均值为 \(\hat{\mathbf b}_{a,0}=N^{-1}\sum_i[\mathbf f_{m,i}-\mathbf R(\mathbf q_i)^{\mathsf T}\mathbf g_c]\)、\(\hat{\mathbf b}_{g,0}=N^{-1}\sum_i\boldsymbol\omega_{m,i}\)。这些公式以满足静止标定条件为前提。
- 延迟位置在其测量时间处修正，再重放后续 IMU 及已接受的位置更新；允许的历史时长为 0.25 s。因此不能把延迟观测直接写成当前时刻的独立同步测量。
- 当前实飞采用 5 m 方形、约 1 m 高度及分段航点参考；5.1 V 降落阈值与数据有效性保护保留。本文仅整理方法，不修改飞行程序或保护参数。
- ESKF 是既有滤波框架。论文中应明确本文具体实现与接入设计，不能仅因使用 ESKF 就宣称提出了新的卡尔曼滤波算法；精度提升仍需对照实验及独立参考支持。

## 附录 A：与代码一致的离散雅可比

为简化记号，本附录省略下标 \(k\)。定义 \([\mathbf a]_\times\mathbf b=\mathbf a\times\mathbf b\)，以及

\[
\begin{aligned}
\mathbf R_h&=\mathbf R(\hat{\mathbf q}_h),\qquad
\mathbf D=\mathbf R\!\left(\operatorname{Exp}_q(\boldsymbol\phi/2)\right),\\
\mathbf A&=-\mathbf R_h[\hat{\mathbf f}]_\times\mathbf D^{\mathsf T},\\
\mathbf B&=\mathbf R_h[\hat{\mathbf f}]_\times\mathbf J_r(\boldsymbol\phi/2)\frac{\Delta t}{2},\\
\mathbf J_r(\boldsymbol\phi)&=\mathbf I_3
-\frac{1-\cos\theta}{\theta^2}[\boldsymbol\phi]_\times
+\frac{\theta-\sin\theta}{\theta^3}[\boldsymbol\phi]_\times^2,
\qquad\theta=\|\boldsymbol\phi\|.
\end{aligned}
\tag{A1}
\]

当 \(\theta\to0\) 时，\(\mathbf J_r\simeq\mathbf I_3-\tfrac12[\boldsymbol\phi]_\times+\tfrac16[\boldsymbol\phi]_\times^2\)。按误差状态 \((\delta\mathbf p,\delta\mathbf v,\delta\boldsymbol\theta,\delta\mathbf b_a,\delta\mathbf b_g)\) 排列：

\[
\mathbf F=
\begin{bmatrix}
\mathbf I_3&\Delta t\mathbf I_3&\tfrac12\Delta t^2\mathbf A&-\tfrac12\Delta t^2\mathbf R_h&\tfrac12\Delta t^2\mathbf B\\
\mathbf0&\mathbf I_3&\Delta t\mathbf A&-\Delta t\mathbf R_h&\Delta t\mathbf B\\
\mathbf0&\mathbf0&\mathbf R(\operatorname{Exp}_q(\boldsymbol\phi))^{\mathsf T}&\mathbf0&-\Delta t\mathbf J_r(\boldsymbol\phi)\\
\mathbf0&\mathbf0&\mathbf0&\mathbf I_3&\mathbf0\\
\mathbf0&\mathbf0&\mathbf0&\mathbf0&\mathbf I_3
\end{bmatrix},\qquad
\mathbf L=
\begin{bmatrix}
-\tfrac12\Delta t^2\mathbf R_h&\tfrac12\Delta t^2\mathbf B\\
-\Delta t\mathbf R_h&\Delta t\mathbf B\\
\mathbf0&-\Delta t\mathbf J_r(\boldsymbol\phi)\\
\mathbf0&\mathbf0\\
\mathbf0&\mathbf0
\end{bmatrix}.
\tag{A2}
\]

\(\mathbf F\) 为 15×15，\(\mathbf L\) 为 15×6。\(\mathbf L\) 对应从测量中扣除噪声的误差约定；配合式（6）的独立噪声模型使用。

## 附录 B：工程对应与配置

| 方程 | 工程对应 |
|---|---|
| （G1）—（G3） | 上游飞控 `maincontroller.cpp` 的 GNSS 处理及 `get_pos_x/y/z()`；桥接器 `fcu_bridge_001.cpp`；外部 ESKF 的 `position_callback()` 与 `correct_position()` |
| （1）—（4） | `src/gnss_filter/src/gnss_filter/eskf.py` 中的状态布局、`predict_nominal()` |
| （5）—（6）、（A1）—（A2） | 同文件的 `prediction_matrices()`、`InertialEskf.predict()` |
| （7）—（12） | 同文件的 `InertialEskf.correct_position()`、`right_jacobian()` |
| （13）—（15） | `src/gnss_filter/src/gnss_filter/feedback_control.py` 中的 `checked_feedback()`、`command()` |
| 初始化和延迟修正 | `src/gnss_filter/src/gnss_filter/eskf_runtime.py` |
| （17） | `src/gnss_filter/scripts/imu_position_ekf_node.py` |

配置值来自 `src/gnss_filter/config/imu_position_eskf.yaml` 和 `src/gnss_filter/launch/eskf_flight_control.launch`：

| 参数 | 当前值 | 建模含义 |
|---|---|---|
| \(\sigma_a\) | 0.30 m/s² | 每个 IMU 样本的加速度噪声标准差 |
| \(\sigma_g\) | 0.015 rad/s | 每个 IMU 样本的角速度噪声标准差 |
| \(\sigma_{ba}\) | 0.002 m/s²/√s | 加速度计偏置随机游走密度 |
| \(\sigma_{bg}\) | 0.0002 rad/s/√s | 陀螺仪偏置随机游走密度 |
| \(\sigma_m\) | 飞行配置 0.3 m·s⁻³ᐟ² | 连续加速度模型误差密度 |
| \((\sigma_x,\sigma_y,\sigma_z)\) | (0.03, 0.03, 0.04) m | 位置观测标准差的配置值 |
| \(\gamma\) | 16.27 | 三维位置 NIS 门限 |

以上为滤波建模参数，不等同于传感器实测精度。

GNSS 链路的源码核对点：本地保存的飞控源码 `C:/Users/34712/Desktop/fc_src/maincontroller.cpp` 第 3522、3801、3805—3822 行；桥接器 `src/fcu_core_v2/src/fcu_bridge_001.cpp` 第 1083—1125 行；ESKF 适配器 `src/gnss_filter/scripts/imu_position_eskf_node.py` 第 65—82 行。这些说明对应现存源码的 GNSS 分支，不替代对实际刷入固件版本、编译配置和传感器工作模式的核对。
