# 基于误差状态卡尔曼滤波的无人机位置估计与反馈控制方法

## 1 总体框架与观测来源

本文面向无人机轨迹跟踪，构建由观测处理、状态估计和位置反馈接入组成的处理流程。状态估计采用误差状态卡尔曼滤波（error-state Kalman filter，ESKF）[1]，利用惯性测量单元（inertial measurement unit，IMU）的比力与角速度进行状态预测，以全球导航卫星系统（global navigation satellite system，GNSS）辅助的飞控局部位置进行观测更新，联合估计位置、速度、姿态、加速度计偏置和陀螺仪偏置。估计器遵循卡尔曼预测与修正的递推框架[2]，融合位置通过参考位置补偿接入飞控的位置控制接口。

系统采用分层信息处理结构[3]。GNSS 定位模式下，飞控先处理 GNSS 水平定位信息，并结合自身高度估计输出三维局部位置；外部 ESKF 使用完成单位与坐标方向转换后的局部位置作为观测。GNSS 经纬度不再作为第二份独立位置观测输入，定位质量信息用于有效性检查。飞控位置观测、融合位置及航点参考均在同一世界坐标系下表达。

## 2 状态定义与静止初始化

世界坐标系采用北、西、上方向，机体坐标系采用前、左、上方向。位置与速度在世界系表达，比力、角速度及两类 IMU 偏置在机体系表达。名义状态和误差状态定义为

\[
\begin{aligned}
\hat{\mathbf x}_k&=[\hat{\mathbf p}_k^{\mathsf T},\hat{\mathbf v}_k^{\mathsf T},\hat{\mathbf q}_k^{\mathsf T},\hat{\mathbf b}_{a,k}^{\mathsf T},\hat{\mathbf b}_{g,k}^{\mathsf T}]^{\mathsf T},\\
\delta\mathbf x_k&=[\delta\mathbf p_k^{\mathsf T},\delta\mathbf v_k^{\mathsf T},\delta\boldsymbol\theta_k^{\mathsf T},\delta\mathbf b_{a,k}^{\mathsf T},\delta\mathbf b_{g,k}^{\mathsf T}]^{\mathsf T}\in\mathbb R^{15}.
\end{aligned}
\tag{1}
\]

其中，\(\mathbf p\) 和 \(\mathbf v\) 分别为位置和速度，\(\mathbf q\) 为从机体系到世界系的单位四元数，\(\mathbf b_a\) 和 \(\mathbf b_g\) 分别为加速度计偏置和陀螺仪偏置。四元数的向量部分在前、标量部分在后，故名义状态包含 16 个存储分量。姿态误差采用三维小旋转向量及右乘误差约定[1]：

\[
\mathbf q_{\mathrm{true}}=\hat{\mathbf q}\otimes\operatorname{Exp}_q(\delta\boldsymbol\theta).
\tag{2}
\]

符号 \(\otimes\) 表示四元数乘法，\(\operatorname{Exp}_q\) 将三维旋转向量映射为单位四元数；误差协方差 \(\mathbf P\) 的维数为 15×15。上标“−”和“+”分别表示观测更新前的先验估计和更新后的后验估计。

初始化使用不少于 30 s 且不少于 100 个样本的连续静止窗口。静止判定要求角速度模不超过 0.10 rad/s、比力模与重力加速度之差不超过 1.0 m/s²、姿态变化不超过 0.10 rad、位置跨度不超过 0.50 m；各轴比力与角速度样本标准差分别不超过 0.15 m/s² 和 0.01 rad/s。运动或样本波动超出门限时，清空窗口并重新累积。设窗口内有效样本数为 \(N\)，相应 IMU 测量为 \(\mathbf f_{m,i}\)、\(\boldsymbol\omega_{m,i}\)，上游姿态为 \(\mathbf q_i^{\mathrm{up}}\)，则初始偏置为

\[
\begin{aligned}
\hat{\mathbf b}_{a,0}&=\frac1N\sum_{i=1}^{N}\left[\mathbf f_{m,i}-\mathbf R(\mathbf q_i^{\mathrm{up}})^{\mathsf T}\mathbf g_c\right],\\
\hat{\mathbf b}_{g,0}&=\frac1N\sum_{i=1}^{N}\boldsymbol\omega_{m,i},\qquad
\mathbf g_c=[0,0,9.80665]^{\mathsf T}\ \mathrm{m\,s^{-2}}.
\end{aligned}
\tag{3}
\]

这里 \(\mathbf R(\mathbf q)\) 为从机体系到世界系的旋转矩阵。初始位置采用有效飞控局部位置观测，初始速度设为零，初始姿态采用有效上游四元数。该偏置初始化依赖上游姿态质量；进入运行状态后，由陀螺仪传播姿态，上游姿态不再作为独立观测重复更新。

## 3 IMU 预测与误差协方差传播

状态传播采用包含姿态旋转、重力补偿和传感器偏置的惯性运动学模型[1,4]。令 \(\Delta t_k=t_k-t_{k-1}\)，当前积分区间的 IMU 输入为 \(\mathbf u_k=(\mathbf f_{m,k},\boldsymbol\omega_{m,k})\)。在区间内保持机体系输入不变，先扣除偏置，再通过区间中点姿态计算世界系加速度：

\[
\begin{aligned}
\hat{\mathbf f}_k&=\mathbf f_{m,k}-\hat{\mathbf b}_{a,k-1}^{+},\\
\boldsymbol\phi_k&=(\boldsymbol\omega_{m,k}-\hat{\mathbf b}_{g,k-1}^{+})\Delta t_k,\\
\hat{\mathbf q}_{h,k}&=\hat{\mathbf q}_{k-1}^{+}\otimes\operatorname{Exp}_q(\boldsymbol\phi_k/2),\\
\hat{\mathbf a}_k&=\mathbf R(\hat{\mathbf q}_{h,k})\hat{\mathbf f}_k-\mathbf g_c.
\end{aligned}
\tag{4}
\]

名义状态按下式传播：

\[
\begin{aligned}
\hat{\mathbf p}_k^-&=\hat{\mathbf p}_{k-1}^++\hat{\mathbf v}_{k-1}^+\Delta t_k+\tfrac12\hat{\mathbf a}_k\Delta t_k^2,\\
\hat{\mathbf v}_k^-&=\hat{\mathbf v}_{k-1}^++\hat{\mathbf a}_k\Delta t_k,\\
\hat{\mathbf q}_k^-&=\hat{\mathbf q}_{k-1}^+\otimes\operatorname{Exp}_q(\boldsymbol\phi_k),\\
\hat{\mathbf b}_{a,k}^-&=\hat{\mathbf b}_{a,k-1}^+,\qquad
\hat{\mathbf b}_{g,k}^-=\hat{\mathbf b}_{g,k-1}^+.
\end{aligned}
\tag{5}
\]

式（4）和式（5）构成非线性预测函数 \(\hat{\mathbf x}_k^-=f_{\mathrm{mid}}(\hat{\mathbf x}_{k-1}^+,\mathbf u_k,\Delta t_k)\)。四元数在每次传播后归一化。偏置预测均值保持不变，其不确定性通过随机游走模型传播。

为使误差协方差与上述离散中点传播一致，对该预测映射在局部误差坐标下求雅可比[1,5]。记 \([\mathbf a]_\times\mathbf b=\mathbf a\times\mathbf b\)，并定义

\[
\begin{aligned}
\mathbf R_{h,k}&=\mathbf R(\hat{\mathbf q}_{h,k}),\qquad
\mathbf D_k=\mathbf R(\operatorname{Exp}_q(\boldsymbol\phi_k)),\\
\mathbf E_k&=\mathbf R(\operatorname{Exp}_q(\boldsymbol\phi_k/2)),\\
\mathbf A_k&=-\mathbf R_{h,k}[\hat{\mathbf f}_k]_\times\mathbf E_k^{\mathsf T},\\
\mathbf B_k&=\mathbf R_{h,k}[\hat{\mathbf f}_k]_\times\mathbf J_r(\boldsymbol\phi_k/2)\,\Delta t_k/2.
\end{aligned}
\tag{6}
\]

其中，\(\mathbf J_r\) 为三维旋转的右雅可比[1]。对旋转向量 \(\boldsymbol\psi\) 及其模 \(\theta=\|\boldsymbol\psi\|\)，有

\[
\begin{aligned}
\mathbf J_r(\boldsymbol\psi)&=\mathbf I_3-\frac{1-\cos\theta}{\theta^2}[\boldsymbol\psi]_\times
+\frac{\theta-\sin\theta}{\theta^3}[\boldsymbol\psi]_\times^2,\\
\mathbf J_r(\boldsymbol\psi)&\simeq\mathbf I_3-\tfrac12[\boldsymbol\psi]_\times+\tfrac16[\boldsymbol\psi]_\times^2\quad(\theta\rightarrow0).
\end{aligned}
\tag{7}
\]

误差状态传播矩阵与逐样本 IMU 噪声输入矩阵分别为

\[
\mathbf F_k=\begin{bmatrix}
\mathbf I_3&\Delta t_k\mathbf I_3&\tfrac12\Delta t_k^2\mathbf A_k&-\tfrac12\Delta t_k^2\mathbf R_{h,k}&\tfrac12\Delta t_k^2\mathbf B_k\\
\mathbf0_3&\mathbf I_3&\Delta t_k\mathbf A_k&-\Delta t_k\mathbf R_{h,k}&\Delta t_k\mathbf B_k\\
\mathbf0_3&\mathbf0_3&\mathbf D_k^{\mathsf T}&\mathbf0_3&-\Delta t_k\mathbf J_r(\boldsymbol\phi_k)\\
\mathbf0_3&\mathbf0_3&\mathbf0_3&\mathbf I_3&\mathbf0_3\\
\mathbf0_3&\mathbf0_3&\mathbf0_3&\mathbf0_3&\mathbf I_3
\end{bmatrix},
\tag{8}
\]

\[
\mathbf L_k=\begin{bmatrix}
-\tfrac12\Delta t_k^2\mathbf R_{h,k}&\tfrac12\Delta t_k^2\mathbf B_k\\
-\Delta t_k\mathbf R_{h,k}&\Delta t_k\mathbf B_k\\
\mathbf0_3&-\Delta t_k\mathbf J_r(\boldsymbol\phi_k)\\
\mathbf0_3&\mathbf0_3\\
\mathbf0_3&\mathbf0_3
\end{bmatrix}.
\tag{9}
\]

这里 \(\mathbf0_3\) 表示 3×3 零矩阵，\(\mathbf F_k\in\mathbb R^{15\times15}\)，\(\mathbf L_k\in\mathbb R^{15\times6}\)。误差协方差按下式传播：

\[
\mathbf P_k^-=\mathbf F_k\mathbf P_{k-1}^+\mathbf F_k^{\mathsf T}+\mathbf Q_k.
\tag{10}
\]

过程噪声由逐样本 IMU 噪声、偏置随机游走及连续世界系加速度模型误差组成：

\[
\begin{aligned}
\mathbf Q_k&=\mathbf L_k\operatorname{diag}(\sigma_a^2\mathbf I_3,\sigma_g^2\mathbf I_3)\mathbf L_k^{\mathsf T}+\mathbf Q_{b,k}+\mathbf Q_{m,k},\\
\mathbf Q_{b,k}&=\operatorname{diag}(\mathbf0_3,\mathbf0_3,\mathbf0_3,\sigma_{ba}^2\Delta t_k\mathbf I_3,\sigma_{bg}^2\Delta t_k\mathbf I_3),\\
\mathbf Q_{m,k}&=\sigma_m^2\begin{bmatrix}
\tfrac{\Delta t_k^3}{3}\mathbf I_3&\tfrac{\Delta t_k^2}{2}\mathbf I_3&\mathbf0_{3\times9}\\
\tfrac{\Delta t_k^2}{2}\mathbf I_3&\Delta t_k\mathbf I_3&\mathbf0_{3\times9}\\
\mathbf0_{9\times3}&\mathbf0_{9\times3}&\mathbf0_{9\times9}
\end{bmatrix}.
\end{aligned}
\tag{11}
\]

参数 \(\sigma_a\) 和 \(\sigma_g\) 是逐样本测量噪声标准差，\(\sigma_{ba}\) 和 \(\sigma_{bg}\) 是偏置随机游走密度，\(\sigma_m\) 是连续加速度模型误差密度。逐样本噪声通过 \(\mathbf L_k\) 映射，连续噪声项按积分区间长度离散化。名义状态的非线性预测函数 \(f_{\mathrm{mid}}\) 与误差传播矩阵 \(\mathbf F_k\) 分别用于状态与协方差传播。

## 4 位置观测模型与创新门控

令 \(\mathbf z_k=\mathbf p_k^{\mathrm{loc,FCU}}\) 为完成坐标及单位转换后的飞控局部位置。在 GNSS 定位模式下，该位置的水平分量含有 GNSS 约束，高度分量来自飞控高度估计。外部 ESKF 对该有效位置建立观测模型

\[
\begin{aligned}
\mathbf z_k&=\mathbf p_k+\boldsymbol\nu_{p,k},\qquad
\boldsymbol\nu_{p,k}\sim\mathcal N(\mathbf0,\mathbf R_p),\\
\hat{\mathbf z}_k^-&=h(\hat{\mathbf x}_k^-)=\hat{\mathbf p}_k^-,\qquad
\mathbf H=\begin{bmatrix}\mathbf I_3&\mathbf0_{3\times12}\end{bmatrix}.
\end{aligned}
\tag{12}
\]

其中，\(\mathbf R_p=\operatorname{diag}(\sigma_x^2,\sigma_y^2,\sigma_z^2)\) 为配置的位置观测噪声协方差。观测 \(\mathbf z_k\) 与预测观测 \(h(\hat{\mathbf x}_k^-)\) 均属于三维位置空间；完整名义状态需先经观测函数映射，才能与位置观测构造残差。创新及其协方差为

\[
\mathbf r_k=\mathbf z_k-\hat{\mathbf p}_k^-,\qquad
\mathbf S_k=\mathbf H\mathbf P_k^-\mathbf H^{\mathsf T}+\mathbf R_p.
\tag{13}
\]

有效性检查先排除非有限值、时间戳异常和超过 5 m/s 位置变化速度门限的观测，再以归一化创新平方（normalized innovation squared，NIS）进行门控：

\[
\operatorname{NIS}_k=\mathbf r_k^{\mathsf T}\mathbf S_k^{-1}\mathbf r_k\le16.27.
\tag{14}
\]

通过门控后，计算卡尔曼增益及误差状态估计[2,5]：

\[
\mathbf K_k=\mathbf P_k^-\mathbf H^{\mathsf T}\mathbf S_k^{-1},\qquad
\delta\hat{\mathbf x}_k=\mathbf K_k\mathbf r_k.
\tag{15}
\]

实现通过求解线性方程计算创新统计量和增益，避免显式矩阵求逆。被拒绝的观测不改变当前先验状态及协方差。门控不对观测进行连续降权；接受观测后的增益由先验协方差和固定配置的观测噪声协方差共同确定。

令 \(\mathbf K_{p,k}\) 为增益对应位置误差的前三行，则位置后验满足

\[
\begin{aligned}
\hat{\mathbf p}_k^+&=\hat{\mathbf p}_k^-+\mathbf K_{p,k}(\mathbf z_k-\hat{\mathbf p}_k^-)\\
&=(\mathbf I_3-\mathbf K_{p,k})\hat{\mathbf p}_k^-+\mathbf K_{p,k}\mathbf z_k.
\end{aligned}
\tag{16}
\]

对 \(\boldsymbol\eta\in\{\mathbf p,\mathbf v,\boldsymbol\theta,\mathbf b_a,\mathbf b_g\}\)，相应误差修正可写为

\[
\delta\hat{\boldsymbol\eta}_k=\mathbf P_{\eta p,k}^-(\mathbf P_{pp,k}^-+\mathbf R_p)^{-1}\mathbf r_k.
\tag{17}
\]

位置观测由此通过交叉协方差修正速度、姿态和两类偏置。修正强度取决于误差相关性与运动激励；静止位置观测本身不提供独立的绝对航向约束。观测更新改变的是状态估计，接收到的位置观测不会被反向改写。

## 5 误差注入与协方差重置

误差状态估计通过加性更新修正位置、速度及偏置，通过右乘四元数更新修正姿态：

\[
\begin{aligned}
\hat{\mathbf p}_k^+&=\hat{\mathbf p}_k^-+\delta\hat{\mathbf p}_k,\\
\hat{\mathbf v}_k^+&=\hat{\mathbf v}_k^-+\delta\hat{\mathbf v}_k,\\
\hat{\mathbf q}_k^+&=\hat{\mathbf q}_k^-\otimes\operatorname{Exp}_q(\delta\hat{\boldsymbol\theta}_k),\\
\hat{\mathbf b}_{a,k}^+&=\hat{\mathbf b}_{a,k}^-+\delta\hat{\mathbf b}_{a,k},\\
\hat{\mathbf b}_{g,k}^+&=\hat{\mathbf b}_{g,k}^-+\delta\hat{\mathbf b}_{g,k}.
\end{aligned}
\tag{18}
\]

协方差先采用 Joseph 形式更新，再通过姿态误差重置雅可比转换到注入后的局部误差坐标[1]：

\[
\begin{aligned}
\bar{\mathbf P}_k&=(\mathbf I_{15}-\mathbf K_k\mathbf H)\mathbf P_k^-(\mathbf I_{15}-\mathbf K_k\mathbf H)^{\mathsf T}
+\mathbf K_k\mathbf R_p\mathbf K_k^{\mathsf T},\\
\mathbf J_k&=\operatorname{diag}(\mathbf I_3,\mathbf I_3,\mathbf J_r(\delta\hat{\boldsymbol\theta}_k),\mathbf I_3,\mathbf I_3),\\
\mathbf P_k^+&=\mathbf J_k\bar{\mathbf P}_k\mathbf J_k^{\mathsf T},\qquad
\mathbb E[\delta\mathbf x_k^+]\leftarrow\mathbf0.
\end{aligned}
\tag{19}
\]

重置将误差状态均值归零，名义状态保留注入后的修正结果，协方差保留剩余不确定性。每次更新后对四元数归一化，并对协方差进行数值对称化。更新后的后验状态与协方差作为下一积分区间的初值，形成惯性预测、位置更新和后验再预测的递推过程。

## 6 异步观测与延迟重放

估计器按测量时间组织 IMU 传播与位置更新，而不直接以消息到达顺序替代测量顺序。对已发生且位于 0.25 s 历史窗口内的位置观测，回退到包含观测时刻的历史状态，将该观测插入相应积分区间，再按时间顺序重放后续 IMU 区间与已接受的位置更新。该处理采用延迟观测的历史重算思路[6]，重放结束后输出当前时刻的融合状态。

候选延迟观测在其测量时刻执行创新门控。候选观测被拒绝时，恢复插入前的当前状态、协方差和历史记录；已接受的历史观测在重放时不重复执行候选观测的门控。超出 0.25 s 窗口的过期或未来位置观测被拒绝；尚未到达相应 IMU 时刻、但位于允许窗口内的位置观测暂存，待 IMU 传播覆盖该时刻后再处理。

无有效位置观测到达时，估计器在允许的数据时效范围内继续 IMU 预测。IMU 间隔超过 0.10 s，或有效位置更新中断超过 3 s 时，运行状态被重置，重新满足有效位置与姿态条件后初始化。数值异常和无效数据通过状态标志传递给控制接口，避免继续使用不可用的估计结果。

## 7 融合位置反馈与控制接口约束

外部节点以标称 20 Hz 更新参考位置补偿，通过飞控既有位置目标接口使用融合位置。令 \(\ell\) 为控制指令更新时刻，\(\mathbf p_{\ell}^{\mathrm{ref}}\) 为航点参考，\(\mathbf p_{\ell}^{\mathrm{FCU}}\) 为最新有效飞控位置，\(\hat{\mathbf p}_{\ell}^{\mathrm{ESKF}}\) 为最新有效融合位置，实际发送的位置目标为

\[
\mathbf p_{\ell}^{\mathrm{cmd}}=\mathbf p_{\ell}^{\mathrm{ref}}+\mathbf p_{\ell}^{\mathrm{FCU}}-\hat{\mathbf p}_{\ell}^{\mathrm{ESKF}}.
\tag{20}
\]

当飞控内部位置环反馈与上报位置一致，且相关位置数据在时间上对齐时，位置环误差可表示为

\[
\mathbf e_{\ell}^{\mathrm{FCU}}=\mathbf p_{\ell}^{\mathrm{cmd}}-\mathbf p_{\ell}^{\mathrm{FCU}}
=\mathbf p_{\ell}^{\mathrm{ref}}-\hat{\mathbf p}_{\ell}^{\mathrm{ESKF}}.
\tag{21}
\]

该补偿将融合位置接入位置误差计算，底层位置、速度与姿态控制仍由飞控执行。实际实现使用异步到达的最新有效数据，通信延迟及飞控内部反馈差异会影响式（21）的误差等价关系，因此参考补偿与底层控制器需分别描述。

发送参考指令前，控制接口检查飞控位置、融合位置、定位质量、估计器状态及电压数据的有效性。飞控位置与融合位置的最大接收龄分别为 0.30 s 和 0.15 s；位置报文还需通过最大 0.30 s 的时间戳龄检查。融合位置任一坐标轴的估计标准差不得超过 0.25 m，飞控位置与融合位置之差的水平模和垂直绝对值分别不得超过 0.50 m 和 0.25 m。定位质量须满足飞控协议定义的有效条件，卫星数不少于 10。

实验接口将航点相对起飞点的水平距离限制为 8.0 m，目标相对高度限制为 0.7–1.3 m，并检查补偿指令满足飞控接口允许的高度范围、补偿后的水平目标距飞控初始位置不超过 8.5 m。进入有效飞行阶段后，任一反馈可用性检查失败时，停止常规位置目标下发并请求降落；电压达到或低于 5.1 V 时执行相同处理。上述条件用于限定实验接口的可用范围。

## 8 参数设置与观测建模范围

滤波器的主要噪声参数见表 1。初始位置和速度误差协方差分别设为 \(1\ \mathrm{m^2}\) 和 \(1\ \mathrm{m^2\,s^{-2}}\) 的对角阵；初始姿态误差、加速度计偏置及陀螺仪偏置标准差依次为 \(0.05\ \mathrm{rad}\)、\(0.10\ \mathrm{m\,s^{-2}}\) 和 \(0.01\ \mathrm{rad\,s^{-1}}\)。这些数值属于估计器配置，不等同于传感器实测精度或定位真值误差。

表 1 滤波噪声参数

| 参数 | 数值 | 含义 |
|---|---|---|
| \(\sigma_a\) | \(0.30\ \mathrm{m\,s^{-2}}\) | 逐样本比力噪声标准差 |
| \(\sigma_g\) | \(0.015\ \mathrm{rad\,s^{-1}}\) | 逐样本角速度噪声标准差 |
| \(\sigma_{ba}\) | \(0.002\ \mathrm{m\,s^{-2}}/\sqrt{\mathrm{s}}\) | 加速度计偏置随机游走密度 |
| \(\sigma_{bg}\) | \(0.0002\ \mathrm{rad\,s^{-1}}/\sqrt{\mathrm{s}}\) | 陀螺仪偏置随机游走密度 |
| \(\sigma_m\) | \(0.3\ \mathrm{m\,s^{-3/2}}\) | 连续加速度模型误差密度 |
| \((\sigma_x,\sigma_y,\sigma_z)\) | \((0.03,0.03,0.04)\ \mathrm m\) | 位置观测标准差配置 |

主要时间及控制门限见表 2。连续模型误差密度采用实验启动配置，其余滤波噪声和观测门限按表中固定数值设置。控制数据接收龄与估计器测量时间窗口分别检查，不作为同一类时间量混用。

表 2 时间处理与控制接口参数

| 项目 | 数值 | 含义 |
|---|---|---|
| 静止初始化 | ≥30 s 且 ≥100 样本 | 连续静止窗口要求 |
| 最大观测滞后 | 0.25 s | 历史回退与重放窗口 |
| 最大 IMU 间隔 | 0.10 s | 超限后重置运行状态 |
| 位置更新中断 | 3.0 s | 超限后重新初始化 |
| 位置变化速度 | 5.0 m/s | 候选位置观测预检查 |
| NIS 门限 | 16.27 | 三维位置创新门控 |
| 参考更新频率 | 20 Hz | 标称位置指令发布频率 |
| 位置最大接收龄 | 0.30 s／0.15 s | 飞控位置／融合位置 |
| 估计标准差上限 | 0.25 m | 各轴融合位置不确定性检查 |
| 位置补偿上限 | 水平 0.50 m；垂直 0.25 m | 两类位置之差的允许范围 |
| 卫星数要求 | ≥10 | 与飞控定位质量共同检查 |
| 降落电压门限 | 5.1 V | 有效飞行阶段的降落触发值 |

位置观测模型将飞控局部位置作为含噪声的有效观测，而非独立验证的定位真值。该位置可能已包含与外部 IMU 相关的惯性信息；当前实现未显式建模上游位置误差与 IMU 噪声之间的交叉相关。未知相关性可能影响融合协方差的一致性[7]，因此位置观测配置标准差及估计协方差均不能直接解释为已经验证的实际定位误差。

## 参考文献

[1] Solà J. Quaternion kinematics for the error-state Kalman filter. arXiv:1711.02508, 2017. https://doi.org/10.48550/arXiv.1711.02508.

[2] Kalman R E. A new approach to linear filtering and prediction problems. Journal of Basic Engineering, 1960, 82(1): 35–45. https://doi.org/10.1115/1.3662552.

[3] Groves P D. Principles of GNSS, Inertial, and Multisensor Integrated Navigation Systems. 2nd ed. Artech House, 2013.

[4] Kok M, Hol J D, Schön T B. Using inertial sensors for position and orientation estimation. Foundations and Trends in Signal Processing, 2017, 11(1–2): 1–153. https://doi.org/10.1561/2000000094.

[5] Särkkä S, Svensson L. Bayesian Filtering and Smoothing. 2nd ed. Cambridge University Press, 2023. https://doi.org/10.1017/9781108917407.

[6] Larsen T D, Andersen N A, Ravn O, Poulsen N K. Incorporation of time delayed measurements in a discrete-time Kalman filter. Proceedings of the 37th IEEE Conference on Decision and Control, 1998, 4: 3972–3977. https://doi.org/10.1109/CDC.1998.761918.

[7] Julier S J, Uhlmann J K. A non-divergent estimation algorithm in the presence of unknown correlations. Proceedings of the 1997 American Control Conference, 1997, 4: 2369–2373. https://doi.org/10.1109/ACC.1997.609105.
