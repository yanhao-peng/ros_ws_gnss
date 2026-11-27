# 基于误差状态卡尔曼滤波的 IMU 与 GNSS 辅助位置融合方法

## 1 方法框架与观测来源

为利用位置观测约束惯性测量单元（inertial measurement unit，IMU）的积分误差，并将融合位置用于无人机轨迹跟踪，本文在原有惯性预测与位置修正框架中采用误差状态卡尔曼滤波（error-state Kalman filter，ESKF）[1]。该方法以 IMU 比力和角速度驱动状态预测，以含有全球导航卫星系统（global navigation satellite system，GNSS）信息的飞控局部位置进行观测更新，联合估计位置、速度、姿态、加速度计偏置和陀螺仪偏置。状态估计遵循卡尔曼滤波的预测与观测更新递推框架[2]。

惯性与 GNSS 信息可在不同处理层级进行组合[3]。本文系统采用分层数据处理结构：飞控首先处理 GNSS 定位信息并输出局部位置，外部 ESKF 随后将该位置作为观测量。GNSS 定位模式下，局部位置的水平分量来自飞控内部的 GNSS 位置处理，高度分量来自飞控高度估计。因此，外部滤波器使用的是 GNSS 辅助的飞控三维局部位置，而非直接将原始经纬高测量作为独立观测输入。飞控位置经单位和坐标方向转换后，与 IMU 预测状态在同一世界坐标系下表达。

设世界坐标系采用北、西、上方向，机体坐标系采用前、左、上方向。名义状态和误差状态分别定义为

\[
\begin{aligned}
\hat{\mathbf x}_k&=[\hat{\mathbf p}_k^{\mathsf T},\hat{\mathbf v}_k^{\mathsf T},\hat{\mathbf q}_k^{\mathsf T},\hat{\mathbf b}_{a,k}^{\mathsf T},\hat{\mathbf b}_{g,k}^{\mathsf T}]^{\mathsf T},\\
\delta\mathbf x_k&=[\delta\mathbf p_k^{\mathsf T},\delta\mathbf v_k^{\mathsf T},\delta\boldsymbol\theta_k^{\mathsf T},\delta\mathbf b_{a,k}^{\mathsf T},\delta\mathbf b_{g,k}^{\mathsf T}]^{\mathsf T}\in\mathbb R^{15}.
\end{aligned}
\tag{1}
\]

其中，\(\mathbf p\) 和 \(\mathbf v\) 为世界系位置和速度，\(\mathbf q\) 为从机体系到世界系的单位四元数，\(\mathbf b_a\) 和 \(\mathbf b_g\) 分别为机体系加速度计偏置和陀螺仪偏置。名义状态包含 16 个存储分量，姿态误差以三维小旋转向量表示，故误差状态协方差 \(\mathbf P\) 的维数为 15×15。姿态采用右乘误差约定

\[
\mathbf q_{\mathrm{true}}=\hat{\mathbf q}\otimes\operatorname{Exp}_q(\delta\boldsymbol\theta),
\tag{2}
\]

其中，\(\otimes\) 表示四元数乘法，\(\operatorname{Exp}_q\) 将旋转向量映射为单位四元数[1]。

## 2 IMU 驱动的非线性状态预测

状态传播采用包含姿态旋转、重力补偿和传感器偏置的惯性运动学模型[1,4]。设 \(\Delta t_k=t_k-t_{k-1}\)，\(\mathbf f_{m,k}\) 和 \(\boldsymbol\omega_{m,k}\) 分别为当前积分区间采用的 IMU 比力和角速度。先扣除估计偏置，再通过区间中点姿态将比力转换至世界系并进行重力补偿：

\[
\begin{aligned}
\hat{\mathbf f}_k&=\mathbf f_{m,k}-\hat{\mathbf b}_{a,k-1}^{+},\\
\boldsymbol\phi_k&=(\boldsymbol\omega_{m,k}-\hat{\mathbf b}_{g,k-1}^{+})\Delta t_k,\\
\hat{\mathbf q}_{h,k}&=\hat{\mathbf q}_{k-1}^{+}\otimes\operatorname{Exp}_q(\boldsymbol\phi_k/2),\\
\hat{\mathbf a}_k&=\mathbf R(\hat{\mathbf q}_{h,k})\hat{\mathbf f}_k-\mathbf g_c.
\end{aligned}
\tag{3}
\]

其中，\(\mathbf R(\mathbf q)\) 为机体系到世界系的旋转矩阵，\(\mathbf g_c=[0,0,9.80665]^{\mathsf T}\ \mathrm{m\,s^{-2}}\)。上标“−”与“+”分别表示观测更新前的先验估计和更新后的后验估计。采用区间内恒定机体系输入及中点姿态，名义状态按下式传播：

\[
\begin{aligned}
\hat{\mathbf p}_k^-&=\hat{\mathbf p}_{k-1}^++\hat{\mathbf v}_{k-1}^+\Delta t_k+\tfrac12\hat{\mathbf a}_k\Delta t_k^2,\\
\hat{\mathbf v}_k^-&=\hat{\mathbf v}_{k-1}^++\hat{\mathbf a}_k\Delta t_k,\\
\hat{\mathbf q}_k^-&=\hat{\mathbf q}_{k-1}^+\otimes\operatorname{Exp}_q(\boldsymbol\phi_k),\\
\hat{\mathbf b}_{a,k}^-&=\hat{\mathbf b}_{a,k-1}^+,\qquad\hat{\mathbf b}_{g,k}^-=\hat{\mathbf b}_{g,k-1}^+.
\end{aligned}
\tag{4}
\]

式（3）和式（4）共同构成非线性预测函数 \(f_{\mathrm{mid}}\)，即 \(\hat{\mathbf x}_k^-=f_{\mathrm{mid}}(\hat{\mathbf x}_{k-1}^+,\mathbf u_k^{\mathrm{IMU}},\Delta t_k)\)，其中 \(\mathbf u_k^{\mathrm{IMU}}=(\mathbf f_{m,k},\boldsymbol\omega_{m,k})\)。该预测结果由上一时刻的后验状态与当前 IMU 输入得到；位置观测尚未参与本次先验计算。每次传播后对四元数归一化。偏置的预测均值保持不变，其不确定性按随机游走模型传播。

## 3 误差协方差传播

按照非线性模型局部线性化与协方差传播的处理框架[1,5]，对式（4）的离散预测模型进行误差状态线性化，得到状态转移雅可比 \(\mathbf F_k\) 和 IMU 噪声输入雅可比 \(\mathbf L_k\)。二者分别描述上一时刻的状态误差和当前 IMU 测量噪声对本次预测的影响。误差协方差按下式传播：

\[
\mathbf P_k^-=\mathbf F_k\mathbf P_{k-1}^+\mathbf F_k^{\mathsf T}+\mathbf Q_k.
\tag{5}
\]

其中，\(\mathbf Q_k\) 由逐样本 IMU 噪声、偏置随机游走和连续加速度模型误差组成：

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
\tag{6}
\]

式中，\(\mathbf0_3\) 表示 3×3 零矩阵；\(\sigma_a\) 和 \(\sigma_g\) 为逐样本比力与角速度噪声标准差，\(\sigma_{ba}\) 和 \(\sigma_{bg}\) 为两类偏置随机游走密度，\(\sigma_m\) 为连续世界系加速度模型误差密度。过程噪声增加预测的不确定性，使后续观测更新能够依据当前误差协方差重新分配观测与预测的信息权重。预测函数 \(f_{\mathrm{mid}}\) 与误差传播矩阵 \(\mathbf F_k\) 分别作用于名义状态和误差协方差，二者具有不同的含义。

## 4 位置观测与卡尔曼增益修正

令 \(\mathbf z_k=\mathbf p_k^{\mathrm{loc,FCU}}\) 为完成坐标和单位转换后的飞控局部位置观测。其水平分量在 GNSS 模式下包含 GNSS 定位约束，高度分量采用飞控高度估计。对该有效位置观测建立加性噪声模型：

\[
\begin{aligned}
\mathbf z_k&=\mathbf p_k+\boldsymbol\nu_{p,k},\qquad\boldsymbol\nu_{p,k}\sim\mathcal N(\mathbf0,\mathbf R_p),\\
\hat{\mathbf z}_k^-&=h(\hat{\mathbf x}_k^-)=\hat{\mathbf p}_k^-,\qquad
\mathbf H=\begin{bmatrix}\mathbf I_3&\mathbf0_{3\times12}\end{bmatrix}.
\end{aligned}
\tag{7}
\]

其中，\(h\) 为从完整状态提取位置的观测函数，\(\mathbf H\) 为其对误差状态的雅可比，\(\mathbf R_p=\operatorname{diag}(\sigma_x^2,\sigma_y^2,\sigma_z^2)\) 为位置观测噪声协方差。\(\mathbf z_k\) 是实际收到的观测，\(\hat{\mathbf z}_k^-\) 是由先验状态得到的预测观测。由于位置观测与完整状态的维数不同，应先通过 \(h\) 将预测状态映射至位置空间，再构造两者之间的差异，而不能直接将 \(\mathbf z_k\) 与完整的 \(f_{\mathrm{mid}}\) 输出相减。

当通过有效性检查的位置观测到达时，计算创新、创新协方差、卡尔曼增益及误差状态估计：

\[
\begin{aligned}
\mathbf r_k&=\mathbf z_k-h(\hat{\mathbf x}_k^-)=\mathbf z_k-\hat{\mathbf p}_k^-,\\
\mathbf S_k&=\mathbf H\mathbf P_k^-\mathbf H^{\mathsf T}+\mathbf R_p,\\
\mathbf K_k&=\mathbf P_k^-\mathbf H^{\mathsf T}\mathbf S_k^{-1},\\
\delta\hat{\mathbf x}_k&=\mathbf K_k\mathbf r_k.
\end{aligned}
\tag{8}
\]

创新 \(\mathbf r_k\) 表征观测位置与惯性预测位置之间的偏差，卡尔曼增益 \(\mathbf K_k\) 将该偏差映射为 15 维状态修正量。其权重由先验协方差及观测噪声协方差共同确定[2,5]，不采用预设的固定混合比例。实现中通过求解线性方程计算增益，以避免显式矩阵求逆。

令 \(\mathbf K_{p,k}\) 为增益中对应位置误差的前三行，则位置后验可写为

\[
\begin{aligned}
\hat{\mathbf p}_k^+&=\hat{\mathbf p}_k^-+\mathbf K_{p,k}(\mathbf z_k-\hat{\mathbf p}_k^-)\\
&=(\mathbf I_3-\mathbf K_{p,k})\hat{\mathbf p}_k^-+\mathbf K_{p,k}\mathbf z_k.
\end{aligned}
\tag{9}
\]

式（9）明确了观测对预测的修正关系。滤波器更新的是状态估计，而非反向改写原始位置观测；更新后的状态随后作为下一积分区间的初值。因而，该过程构成“惯性预测、位置观测更新、后验状态再预测”的递推循环。

位置观测对其他状态的修正由交叉协方差传递。对 \(\boldsymbol\eta\in\{\mathbf p,\mathbf v,\boldsymbol\theta,\mathbf b_a,\mathbf b_g\}\)，相应误差更新为

\[
\delta\hat{\boldsymbol\eta}_k=\mathbf P_{\eta p,k}^-(\mathbf P_{pp,k}^-+\mathbf R_p)^{-1}\mathbf r_k.
\tag{10}
\]

该关系保留了原有方法中通过位置观测修正速度和加速度偏置的机制，并将姿态误差与陀螺仪偏置纳入联合估计。各状态能够获得的约束取决于运动激励及相应交叉协方差；静止位置观测不提供独立的绝对航向约束。

## 5 误差注入与协方差重置

将式（8）得到的误差估计注入名义状态，位置、速度及两类偏置采用加性更新，姿态采用右乘四元数更新：

\[
\begin{aligned}
\hat{\mathbf p}_k^+&=\hat{\mathbf p}_k^-+\delta\hat{\mathbf p}_k,\\
\hat{\mathbf v}_k^+&=\hat{\mathbf v}_k^-+\delta\hat{\mathbf v}_k,\\
\hat{\mathbf q}_k^+&=\hat{\mathbf q}_k^-\otimes\operatorname{Exp}_q(\delta\hat{\boldsymbol\theta}_k),\\
\hat{\mathbf b}_{a,k}^+&=\hat{\mathbf b}_{a,k}^-+\delta\hat{\mathbf b}_{a,k},\\
\hat{\mathbf b}_{g,k}^+&=\hat{\mathbf b}_{g,k}^-+\delta\hat{\mathbf b}_{g,k}.
\end{aligned}
\tag{11}
\]

该操作记为 \(\hat{\mathbf x}_k^+=\hat{\mathbf x}_k^-\boxplus\delta\hat{\mathbf x}_k\)。协方差采用 Joseph 形式更新，并通过姿态误差重置雅可比转换至新的误差坐标[1]：

\[
\begin{aligned}
\bar{\mathbf P}_k&=(\mathbf I_{15}-\mathbf K_k\mathbf H)\mathbf P_k^-(\mathbf I_{15}-\mathbf K_k\mathbf H)^{\mathsf T}
+\mathbf K_k\mathbf R_p\mathbf K_k^{\mathsf T},\\
\mathbf J_k&=\operatorname{diag}(\mathbf I_3,\mathbf I_3,\mathbf J_r(\delta\hat{\boldsymbol\theta}_k),\mathbf I_3,\mathbf I_3),\\
\mathbf P_k^+&=\mathbf J_k\bar{\mathbf P}_k\mathbf J_k^{\mathsf T},\qquad
\mathbb E[\delta\mathbf x_k^+]\leftarrow\mathbf0.
\end{aligned}
\tag{12}
\]

其中，\(\mathbf J_r\) 为三维旋转的右雅可比[1]。重置仅将误差状态均值归零，名义状态保留注入后的修正结果，协方差保留剩余不确定性。每次更新后，对四元数进行归一化，并对协方差进行数值对称化。

## 6 时间处理与位置反馈控制

估计器初始化前进行不少于 30 s 且不少于 100 个样本的连续静止标定，利用有效上游姿态与静止 IMU 数据估计两类初始偏置。初始位置采用有效位置观测，初始速度设为零，初始姿态采用有效上游四元数。运行阶段由陀螺仪传播姿态，上游姿态不再作为额外独立观测重复更新。

IMU 与位置观测按测量时间处理。延迟观测可通过回到测量时刻并重新计算后续滤波过程进行处理[6]。本文实现对不超过 0.25 s 的延迟位置观测，回退至观测时刻执行位置更新，再重放后续 IMU 和已接受的位置更新。观测通过时间戳、5 m/s 的位置变化速度门限及归一化创新平方门限检查：

\[
\operatorname{NIS}_k=\mathbf r_k^{\mathsf T}\mathbf S_k^{-1}\mathbf r_k\le16.27.
\tag{13}
\]

无有效位置观测到达时，估计器在允许的数据时效范围内继续执行 IMU 预测；被拒绝的观测不改变先验状态及协方差。IMU 间隔超过 0.10 s 或有效位置更新中断超过 3 s 时，估计器停止输出并等待重新初始化。

为将融合位置接入现有飞控的位置控制接口，外部节点以标称 20 Hz 更新参考位置补偿。令 \(\ell\) 表示控制指令更新时刻，\(\mathbf p_{\ell}^{\mathrm{ref}}\) 为航点参考，\(\mathbf p_{\ell}^{\mathrm{FCU}}\) 为最新有效飞控位置，\(\hat{\mathbf p}_{\ell}^{\mathrm{ESKF}}\) 为最新有效融合位置，实际位置指令为

\[
\mathbf p_{\ell}^{\mathrm{cmd}}=\mathbf p_{\ell}^{\mathrm{ref}}+\mathbf p_{\ell}^{\mathrm{FCU}}-\hat{\mathbf p}_{\ell}^{\mathrm{ESKF}}.
\tag{14}
\]

在飞控内部位置反馈与上报位置一致、时序对齐的条件下，其位置误差满足

\[
\mathbf e_{\ell}^{\mathrm{FCU}}=\mathbf p_{\ell}^{\mathrm{cmd}}-\mathbf p_{\ell}^{\mathrm{FCU}}
=\mathbf p_{\ell}^{\mathrm{ref}}-\hat{\mathbf p}_{\ell}^{\mathrm{ESKF}}.
\tag{15}
\]

该补偿使融合位置参与位置误差计算，同时保留飞控原有控制器及其其他状态反馈。实际系统使用异步到达的数据，通信延迟及内部反馈差异可能影响上述误差等价关系，因此式（15）仅说明位置反馈的接入机制。控制节点保留数据新鲜度、估计不确定性及位置补偿幅度检查，并在电压达到或低于 5.1 V 时请求降落。

本方法的主要噪声参数见表 1。初始位置和速度误差协方差分别设为 \(1\ \mathrm{m^2}\) 和 \(1\ \mathrm{m^2\,s^{-2}}\) 的对角阵，初始姿态误差、加速度计偏置和陀螺仪偏置标准差分别设为 \(0.05\ \mathrm{rad}\)、\(0.10\ \mathrm{m\,s^{-2}}\) 和 \(0.01\ \mathrm{rad\,s^{-1}}\)。这些数值为滤波建模配置，不等同于传感器实测精度。

表 1 滤波噪声参数

| 参数 | 数值 | 含义 |
|---|---|---|
| \(\sigma_a\) | \(0.30\ \mathrm{m\,s^{-2}}\) | 逐样本比力噪声标准差 |
| \(\sigma_g\) | \(0.015\ \mathrm{rad\,s^{-1}}\) | 逐样本角速度噪声标准差 |
| \(\sigma_{ba}\) | \(0.002\ \mathrm{m\,s^{-2}}/\sqrt{\mathrm{s}}\) | 加速度计偏置随机游走密度 |
| \(\sigma_{bg}\) | \(0.0002\ \mathrm{rad\,s^{-1}}/\sqrt{\mathrm{s}}\) | 陀螺仪偏置随机游走密度 |
| \(\sigma_m\) | \(0.3\ \mathrm{m\,s^{-3/2}}\) | 连续加速度模型误差密度 |
| \((\sigma_x,\sigma_y,\sigma_z)\) | \((0.03,0.03,0.04)\ \mathrm m\) | 位置观测标准差配置 |

采用的观测噪声模型将飞控局部位置视为含噪声的有效观测。未知交叉相关是影响多源估计融合一致性的因素之一[7]。由于飞控位置可能已包含与外部 IMU 相关的惯性信息，当前实现未显式建模上游位置误差与 IMU 噪声之间的交叉相关。GNSS 经纬度未被再次作为第二份独立位置观测输入；定位质量信息仅用于有效性检查。上述建模范围限定了本文分层融合方法的适用条件。

## 参考文献

[1] Solà J. Quaternion kinematics for the error-state Kalman filter. arXiv:1711.02508, 2017. https://doi.org/10.48550/arXiv.1711.02508.

[2] Kalman R E. A new approach to linear filtering and prediction problems. Journal of Basic Engineering, 1960, 82(1): 35–45. https://doi.org/10.1115/1.3662552.

[3] Groves P D. Principles of GNSS, Inertial, and Multisensor Integrated Navigation Systems. 2nd ed. Artech House, 2013.

[4] Kok M, Hol J D, Schön T B. Using inertial sensors for position and orientation estimation. Foundations and Trends in Signal Processing, 2017, 11(1–2): 1–153. https://doi.org/10.1561/2000000094.

[5] Särkkä S, Svensson L. Bayesian Filtering and Smoothing. 2nd ed. Cambridge University Press, 2023. https://doi.org/10.1017/9781108917407.

[6] Larsen T D, Andersen N A, Ravn O, Poulsen N K. Incorporation of time delayed measurements in a discrete-time Kalman filter. Proceedings of the 37th IEEE Conference on Decision and Control, 1998, 4: 3972–3977. https://doi.org/10.1109/CDC.1998.761918.

[7] Julier S J, Uhlmann J K. A non-divergent estimation algorithm in the presence of unknown correlations. Proceedings of the 1997 American Control Conference, 1997, 4: 2369–2373. https://doi.org/10.1109/ACC.1997.609105.
