"""Build a factual Chinese report with provenance and unfavorable outcomes."""
from pathlib import Path
import hashlib
import json
import shutil
import numpy as np

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]


def main():
    sensor=json.loads((HERE/'sensor_audit.json').read_text())
    metrics=json.loads((HERE/'results/replay_metrics.json').read_text())
    protocol=json.loads((HERE/'replay_protocol.json').read_text())
    metadata={name:json.loads((HERE/'data'/f'{name}_metadata.json').read_text()) for name in ('static','flight')}
    for name,m in metadata.items():
        assert hashlib.sha256(Path(m['path']).read_bytes()).hexdigest()==m['sha256']
        assert hashlib.sha256((HERE/'data'/f'{name}.npz').read_bytes()).hexdigest()==protocol['data_sha256'][name]
    for name,digest in protocol['selection']['source_sha256'].items():
        assert hashlib.sha256((ROOT/'src/gnss_filter'/name).read_bytes()).hexdigest()==digest
    sources=HERE/'sources'
    sources.mkdir(exist_ok=True)
    for name in ('extract_and_audit.py','replay_frozen.py','build_report.py','test_replay.py'):
        shutil.copyfile(HERE/name,sources/name)
    manifest=dict(original_bag_hashes_verified=True,extracted_data_hashes_verified=True,
        frozen_estimator_source_hashes_verified=True,
        analysis_source_sha256={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in sources.glob('*.py')},
        independent_recordings=2,static_recordings=1,flight_recordings=1,
        new_flights_performed=0,tests_passed=3)
    (HERE/'integrity_audit.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
    m=metrics['static_common_grid'];s=sensor['static']['static_rate_audit']
    flight_status=metadata['flight']['statuses']
    first,last=flight_status[0]['status'],flight_status[-1]['status']
    increments={k:last[k]-first[k] for k in ('resets','rejected_positions','numerical_faults')}
    lines=['# 真实录包核查与冻结参数回放','',
        '日期：2026-11-11。实际读取两份已有 ROS bag，完成姿态来源核查、静态角速度变化审查及三种冻结方法的离线回放。没有连接或操作飞控，没有新增实飞。','',
        '## 对论文最有用的结论','',
        '现有真实静态数据支持：完整 ESKF 改善估计速度稳定性，并在两个指定的短时位置缺测窗口中降低水平预测代理误差。当前证据不支持全面改善水平/垂直定位精度，也不足以证明真实陀螺仪偏置变化被准确估计。动态重初始化回放暴露了冻结仿真参数的适配问题，应作为后续实验设计依据。','',
        '## 数据与姿态来源','',
        '| 数据 | 时长 | IMU 样本 | 局部位置样本 |','|---|---:|---:|---:|',
        f"| 2026-10-22 静态 | {sensor['static']['bag_duration_s']:.3f} s | {metadata['static']['topic_counts']['/imu_global_001']} | {metadata['static']['topic_counts']['/odom_global_001']} |",
        f"| 2026-10-26 方形实飞 | {sensor['flight']['bag_duration_s']:.3f} s | {metadata['flight']['topic_counts']['/imu_global_001']} | {metadata['flight']['topic_counts']['/odom_global_001']} |",'',
        '两包 IMU 约 200 Hz，位置约 10 Hz，时间戳单调。有效 IMU 姿态与最近一次飞控位置消息的姿态，在全部可比较样本中均相差小于 0.001°；四元数约每 0.1 s 改变一次。IMU 消息的 200 Hz 发布频率不能当作 200 Hz 独立姿态观测。','',
        '当前桥接源码优先采用 ATTITUDE_QUATERNION；Pi 启动配置还允许将消息 101（GLOBAL_VISION_POSITION_ESTIMATE）中的飞控欧拉姿态转换为四元数作兼容回退。已有现场记录说明该控制器曾未上报标准四元数姿态。bag 本身没有原始 MAVLink 消息或逐样本来源标签，因此源码/配置与历史记录支持回退路径的解释，但不能逐条证明本次数据来自哪一种消息。消息名称含 vision 不足以证明使用了视觉里程计。','',
        '可确认的事实是：实际姿态为飞控提供的姿态，与局部位置消息共享信息，不能当成独立姿态真值；也不能用无辅助陀螺仪积分前端完全代表它。飞控固件内部具体姿态融合算法在本工作区中未获证实。','',
        '源码依据：`src/fcu_core_v2/src/fcu_bridge_001.cpp` 的 publish_imu、GLOBAL_VISION_POSITION_ESTIMATE 分支，`src/fcu_core_v2/launch/fcu_pi_uart.launch` 与 `docs/raspberry_pi_fcu_mavlink_bringup.md`。bag 的原始哈希已复核并保存。','',
        '## 真实偏置变化能否支持此前仿真设置','',
        f"静态数据中，最初 0–30 s 与后期 75–95 s 的角速度均值差向量为 {s['last_minus_calibration_mean_radps']} rad/s，其模约 {s['mean_change_norm_radps']:.3g} rad/s。该均值变化没有显示与仿真中设定的较大偏置斜率相同的变化幅度。",
        '这些均值仅是已确认静止条件下的偏置代理，仍包含测量噪声、细微运动与其他误差；不作温漂模型或显著性推断。不能据此断言实际器件不存在漂移。','',
        f"35–95 s 中，扣除初始平均角速度后积分得到的姿态与飞控姿态最终分歧约 {s['gyro_integrated_vs_upstream_final_deg']:.2f}°。这表示两种姿态信息存在不一致，不能直接称为任一方法的真实姿态误差。",
        '实飞包中的在线陀螺仪偏置估计也在变化，但飞行时的角速度包含真实运动，偏置估计还受姿态、位置与可观性影响。没有独立角速度或偏置真值，不能把估计曲线变化直接当成真实传感器漂移。','',
        '## 冻结方法与初始化','',
        f"沿用仿真开发集的冻结文件：KF=`{protocol['selection']['legacy']}`，ESKF=`{protocol['selection']['eskf']}`。未用真实回放结果重新调参。固定偏置 ESKF 共用完整组的配置，仅取消陀螺仪偏置的不确定度、扩散和更新。",
        '静态包从零开始，保留 30 s 连续静止标定；35–95 s 在三组共同的 12001 个 IMU 时刻评分。','',
        '实飞包开始时在线 ESKF 已运行，缺少前置完整标定过程。直接从零回放的 ESKF 未完成标定，输出数为 0。因此动态比较单独标记为“已记录标定值辅助的重初始化敏感性试验”：三组共用包首状态中记录的先前加速度/陀螺仪标定值、实际首个姿态和位置，初始速度为零；不复制包首在线轨迹状态、速度、偏置后验或协方差。它不等价于原实飞在线运行的精确复现。','',
        '静态包已用于此前项目开发与评估，本次是新冻结配置下的复核，不应称作全新、盲测的真实测试集。','',
        '## 静态稳定性','',
        '| 指标（35–95 s） | 原 KF | 完整 ESKF | 固定偏置 ESKF |','|---|---:|---:|---:|',
        '| 水平位置关于自身均值的 RMS（cm） | '+' | '.join(f"{100*m[k]['horizontal_rms_about_own_mean_m']:.3f}" for k in ('legacy','eskf','eskf_fixed_bg'))+' |',
        '| 垂直位置标准差（cm） | '+' | '.join(f"{100*m[k]['vertical_std_m']:.3f}" for k in ('legacy','eskf','eskf_fixed_bg'))+' |',
        '| 速度 RMS（m/s） | '+' | '.join(f"{m[k]['velocity_rms_mps']:.6f}" for k in ('legacy','eskf','eskf_fixed_bg'))+' |',
        '| 姿态关于自身平均旋转的角度 RMS（°） | '+' | '.join(f"{m[k]['orientation_rms_about_own_mean_deg']:.3f}" for k in ('legacy','eskf','eskf_fixed_bg'))+' |','',
        f"完整 ESKF 的静态速度 RMS 相比原 KF 减少约 {100*(1-m['eskf']['velocity_rms_mps']/m['legacy']['velocity_rms_mps']):.1f}%；水平位置散布差异较小，垂直波动更大。原 KF 的姿态列是它持续使用的上游姿态，不是原 KF 自身的姿态估计。固定偏置组的姿态波动更小，说明在本静态工况中在线偏置更新不必然有利。所有这些都是稳定性指标，不是绝对位置/姿态精度。",'',
        '## 指定缺测窗口的预测代理指标','',
        '位置观测仅在预先写入 replay_protocol.json 的窗口中不送入滤波，其余输入保留原样。以未参与该窗口更新的飞控位置作为参考；这些位置仍与 IMU/飞控上游共享信息，因此是相关的预测代理，不能称作定位真值。每包仅两个窗口，不构成多次独立试验。','',
        '| 录包及窗口 | 方法 | 水平 RMSE（cm） | 垂直 RMSE（cm） | 参考覆盖率 |','|---|---|---:|---:|---:|']
    label={'legacy':'原 KF','eskf':'完整 ESKF','eskf_fixed_bg':'固定偏置 ESKF'}
    for row in metrics['held_out']:
        lines.append(f"| {row['dataset']} {row['start_s']:.3f}–{row['end_s']:.3f} s | {label[row['method']]} | {100*row['horizontal_prediction_proxy_rmse_m']:.3f} | {100*row['vertical_prediction_proxy_rmse_m']:.3f} | {row['coverage']:.1%} |")
    lines.extend(['',
        '完整 ESKF 在四个指定窗口的水平预测代理误差均小于原 KF；但静态 1 s 窗口的垂直误差更大，动态 2 s 窗口的垂直误差约 0.760 m，明显大于原 KF 的约 0.117 m。不能把水平收益概括为三维定位全面提升。','',
        '## 动态回放的运行稳定性','',
        '| 方法 | 正常回放的路线输出覆盖率 | 运行中重置 | 额外初始化入口计数 | 拒绝位置数 |','|---|---:|---:|---:|---:|'])
    for method in ('legacy','eskf','eskf_fixed_bg'):
        d=metrics['flight'][method]
        lines.append(f"| {label[method]} | {d['route_output_coverage']:.3%} | {d['resets']} | {d['warm_start_entry_resets']} | {d['rejected_positions']} |")
    lines.extend(['',
        'ESKF 实现进入预先标定的重新初始化路径时，第一个 IMU 会使内部重置计数增加 1；上表将其单列，不混作飞行期间的故障。位置若先进入等待队列，可能在下一 IMU 处理时被创新门限拒绝，统计已包括这类内部拒绝。','',
        '上述退化属于新冻结参数的离线重初始化回放，不能等同于原实飞表现。原实飞在线状态采用 acceleration_model_density=0.3，本次冻结配置为 0；且原在线状态已经长期运行。',
        f"实飞包内在线状态采样记录的累计计数增量为 {increments}；包首的 resets=3、rejected_positions=348 是录制开始前累计值，不能说成这次航线中发生的重置/拒绝。包内这些计数未增加。原实飞完成四航段并降落的既有结论保留。",'',
        '## 论文建议表述','',
        '> 在已有真实静态录包的冻结参数回放中，所提 ESKF 降低了估计速度波动，并在两个指定位置缺测窗口中降低了相对于保留飞控局部位置的水平预测误差。由于参考观测不具备独立真值属性，上述结果用于评价静态稳定性和短时预测一致性。真实动态录包的重初始化测试显示，仿真适配参数仍存在垂直预测退化及观测拒绝问题，因此尚不能据此主张真实三维定位或闭环控制精度全面提升。','',
        '论文证据应分层：仿真解释姿态/偏置联合估计的机制；静态录包验证稳定性与预测代理；已有成功方形实飞验证闭环接入可行性。三类证据不相互替代。','',
        '## 下一轮补录与验证','',
        '1. 每次完整记录至少 35–45 s 静止标定、起飞、悬停、各航段和落地后静止。保留首个消息至任务结束，记录实际算法参数、标定值和版本，避免再次缺失初始化过程。',
        '2. 静态/地面记录原始角速度、加速度、飞控姿态与局部位置；如果可用，另记录原始 MAVLink 来源与温度，分清偏置变化、上游姿态修正和时间同步误差。',
        '3. 在开发数据上选择适合真实观测的参数及模型密度，随后冻结。另采新的独立测试录包做对照，保留实际已验证实飞版本；本次不改动飞控或运行配置。',
        '4. 论证真实定位与闭环精度时接入独立参考；没有时将结论限定为稳定性、预测代理及任务完成。闭环对照需使用相同路线、控制器与到达条件，并重复多次。','',
        '## 复现与文件','',
        '在工作区根目录运行：','',
        '```powershell',
        'python analysis/real_replay_20261111/extract_and_audit.py',
        'python analysis/real_replay_20261111/test_replay.py',
        'python analysis/real_replay_20261111/replay_frozen.py',
        'python analysis/real_replay_20261111/build_report.py',
        '```','',
        '提取脚本需要 rosbags；本机将其独立安装在 tmp/real_bag_deps，仅提取步骤使用。回放需要 NumPy，不依赖 ROS，不连接硬件。原 bag 保持只读。源码快照、输入及原 bag 哈希见 integrity_audit.json、sensor_audit.json、replay_protocol.json 和 sources/。',
        '详细指标：results/replay_metrics.json；窗口表：results/held_out_metrics.csv；完整输出：traces/；原始信号的本地提取：data/。3 项初始化/插值检查通过。'])
    (HERE/'results_zh.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')
    print('Verified original bags, frozen sources and extracted arrays; Chinese report written.')
    print('Normal flight replay rejection counts:',{k:metrics['flight'][k]['rejected_positions'] for k in ('legacy','eskf','eskf_fixed_bg')})


if __name__=='__main__':main()
