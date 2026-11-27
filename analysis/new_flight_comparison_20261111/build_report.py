"""Factual real-flight replay report and bounded manuscript draft."""
import csv
import hashlib
import json
from pathlib import Path
import numpy as np

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
METHODS=('legacy','eskf_fixed_bg','eskf')
NAMES={'legacy':'原九状态 KF','eskf':'完整 ESKF','eskf_fixed_bg':'固定陀螺仪偏置 ESKF'}


def read_csv(name):
    with (HERE/name).open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))


def main():
    protocol=json.loads((HERE/'protocol.json').read_text())
    results=json.loads((HERE/'all_results.json').read_text())
    summary=read_csv('summary.csv')
    window=read_csv('window_metrics.csv')
    assert len(results)==3 and len(window)==216
    assert all(float(r['own_coverage'])==1. and float(r['common_coverage'])==1. for r in window)
    assert all(int(r['resets_after_branch'])==0 for r in window)
    assert all(v['imu_output_coverage']==1. and v['route_resets']==0 for r in results for v in r['normal'].values())
    for name,digest in protocol['estimator_source_sha256'].items():
        assert hashlib.sha256((ROOT/name).read_bytes()).hexdigest()==digest
    for f in protocol['flights']:
        assert hashlib.sha256((HERE/'data'/f['data_file']).read_bytes()).hexdigest()==f['extracted_sha256']
    def value(duration,method,key='spatial_rmse_m_mean'):
        row=next(r for r in summary if float(r['duration_s'])==duration and r['method']==method and r['period']=='held_out')
        return float(row[key])
    gains={str(d):{b:100*(1-value(d,'eskf')/value(d,b)) for b in ('legacy','eskf_fixed_bg')} for d in (.5,1.,2.)}
    source_names=['extract_inputs.py','run_comparison.py','test_comparison.py','make_figures.py','audit_figures.py','build_report.py']
    audit=dict(independent_flights=3,nominal_filter_runs=9,independent_dropout_branch_runs=108,
        heldout_windows_per_method=36,window_metric_rows=216,
        position_reference_coverage=1.,normal_imu_output_coverage=1.,
        normal_route_resets=0,dropout_plus_recovery_resets=0,
        branch_equivalence_tests_passed=4,
        estimator_source_hashes_match_protocol=True,extracted_inputs_hashes_match=True,
        analysis_source_sha256={n:hashlib.sha256((HERE/n).read_bytes()).hexdigest() for n in source_names},
        protocol_sha256=hashlib.sha256((HERE/'protocol.json').read_bytes()).hexdigest())
    (HERE/'integrity_audit.json').write_text(json.dumps(audit,indent=2),encoding='utf-8')
    lines=['# 新采三趟实飞数据：估计回放与短时缺测实验','',
        '日期：2026-11-11。本次使用当天实际采集的三份室外完整录包，完成原九状态 KF、完整 ESKF、固定陀螺仪偏置 ESKF 的公平从零回放。未再次起飞，未修改现场控制参数。','',
        '## 主要发现','',
        '在本组真实输入和记录参数下，完整 ESKF 的水平及三维短时预测代理误差低于原 KF，也低于固定陀螺仪偏置组；三趟飞行的成对结果方向一致。这支持联合估计在本组数据中改善短时水平预测一致性，但不等同于独立真值验证的定位精度，也不单独证明真实陀螺仪偏置估计准确。','',
        '2 s 缺测时，完整 ESKF 的垂直预测误差高于原 KF，且三个缺测时长的垂直结果均略差于固定偏置组。保留该不利结果，不能写成各轴精度全面提升。','',
        '## 实验如何执行','',
        '1. 三份完整录包均含飞行前原始静止数据；三种方法从同一份原始输入开始，均约在第 30.01 s 完成初始化，无在线状态/协方差或过去轨迹的复制。',
        '2. 参数使用采集当天记录值：位置标准差 (0.03,0.03,0.04) m；原 KF 加速度噪声 0.3；ESKF 加速度/角速度噪声 0.3/0.015，陀螺仪偏置随机游走 0.0002，模型误差密度 0.3。完整和固定偏置 ESKF 其余参数相同。具体单位和全部设置见 protocol.json。',
        '3. 固定偏置组保留静止标定的陀螺仪偏置，去掉其协方差、交叉协方差和随机游走，从而禁止后续位置更新调整该偏置；这是确定性固定偏置消融，不是对该基线独立优化后的最优配置。',
        '4. 每条航段从目标切换后第 2 s 开始，分别独立隐藏 0.5、1、2 s 位置观测，其余原始 IMU、姿态与位置保持不变。每趟 12 个独立重放窗口，三种方法使用相同隐藏观测。',
        '5. 用正常回放在窗口开始前的完整状态快照独立分支计算，不让前一个缺测情景影响后一个。快照包含历史、待处理观测及最近输出。分支与从头完整隐藏回放在数值上匹配，已用同步和延迟回调测试核实。',
        '6. 仅在相邻、间隔不超过 0.02 s 的 IMU 输出之间插值，不跨重置/失效间隙外推；三个方法使用共同有效的参考时刻。本批参考样本及正常航线 IMU 输出覆盖率均为 100%。',
        '7. 每个窗口分别计算水平、垂直、三维 RMSE；先对每趟四个航段窗口的 RMSE 等权平均，再在三趟之间计算均值和样本标准差。独立实验数 n=3，不把 36 个窗口或高频样本当作 36 次/数千次独立飞行。','',
        '缺测参考为该窗口未送入滤波的飞控局部位置，仍与输入 IMU/上游飞控共享误差；它是预测代理，不是独立地面真值。恢复期参考又进入滤波，仅报告观测一致性，不作为独立预测误差。','',
        '## 三维预测代理误差','',
        '单位 cm，均值 ± 三趟间样本标准差。先平均同一趟四条航段的窗口 RMSE。','',
        '| 缺测时长 | 原九状态 KF | 固定偏置 ESKF | 完整 ESKF |',
        '|---|---:|---:|---:|']
    for d in (.5,1.,2.):
        cells=[f'{100*value(d,m):.2f} ± {100*value(d,m,"spatial_rmse_m_std"):.2f}' for m in METHODS]
        lines.append(f'| {d:g} s | '+' | '.join(cells)+' |')
    lines.extend(['',
        f"按上述三维 RMSE 均值计算，完整 ESKF 相比原 KF 在 0.5/1/2 s 下分别降低约 {gains['0.5']['legacy']:.1f}%、{gains['1.0']['legacy']:.1f}%、{gains['2.0']['legacy']:.1f}%；相比固定偏置组分别降低约 {gains['0.5']['eskf_fixed_bg']:.1f}%、{gains['1.0']['eskf_fixed_bg']:.1f}%、{gains['2.0']['eskf_fixed_bg']:.1f}%。这些是本数据集和配置的描述性结果，没有作显著性或普适性声明。",'',
        '## 水平与垂直分量','',
        '| 缺测 | 方法 | 水平 RMSE 均值（cm） | 垂直 RMSE 均值（cm） |',
        '|---|---|---:|---:|'])
    for d in (.5,1.,2.):
        for method in METHODS:
            lines.append(f'| {d:g} s | {NAMES[method]} | {100*value(d,method,"horizontal_rmse_m_mean"):.2f} | {100*value(d,method,"vertical_rmse_m_mean"):.2f} |')
    lines.extend(['','## 正常回放与静态段','',
        '正常航线中与飞控位置的距离属于对已参与更新观测的一致性，不是定位真值误差，也不能把更贴合输入本身当作更准确。三趟正常航线输出均完整，三种方法无运行重置；所有缺测加恢复分支也无重置。','',
        '| 飞行 | 方法 | 正常航线观测一致性：水平/垂直（cm） | 起飞前静态速度 RMS（m/s） |',
        '|---|---|---:|---:|'])
    for r in results:
        for method in METHODS:
            n=r['normal'][method];s=r['static'][method]
            lines.append(f"| {r['flight']} | {NAMES[method]} | {100*n['horizontal_rmse_m']:.3f} / {100*n['vertical_rmse_m']:.3f} | {s['velocity_rms_mps']:.5f} |")
    lines.extend(['','## 可以怎样写论文','',
        '建议将本实验命名为“真实飞行数据回放与短时位置缺测验证”。它为原有 IMU 预测—位置修正—偏置估计框架扩展到联合姿态/陀螺仪偏置估计提供有针对性的消融证据。','',
        '可以写：在三次实飞录包、相同原始输入及所记录参数下，完整 ESKF 在指定缺测情景中的水平与三维预测代理误差低于原 KF 和固定陀螺仪偏置组；优势主要体现在水平分量，长缺测垂直性能仍有局限。','',
        '不能写：真实绝对定位精度为本表数值、真实陀螺仪偏置估计误差已验证、各方向精度均提高、闭环控制优于原方法。此次真实轨迹全部由同一 ESKF 反馈方法产生，另外两组是离线估计器对照，不是它们各自的闭环实飞。','',
        '此外，原 KF 与 ESKF 的过程噪声建模及姿态输入使用方式不同，完整方案间的收益不能全部归因于一个状态变量；固定偏置消融有助于缩小解释范围，但仍受其确定性偏置假设影响。三趟同顺序、同一现场和电池使用条件，样本少，不代表各方法经充分优化后的最优性能。','',
        '## 图与数据','',
        '- figures/spatial_prediction.pdf/.svg/.png/.tiff：三维预测代理与成对飞行结果。',
        '- figures/prediction_components.pdf/.svg/.png/.tiff：水平与垂直分量，保留垂直退化。',
        '- figures/captions.txt：n、统计量、参考来源及显示偏移的说明。',
        '- protocol.json：运行前固定的参数、全部窗口、输入与估计器源码指纹。',
        '- window_metrics.csv：216 条逐窗口/方法/阶段指标。',
        '- per_flight_metrics.csv、summary.csv、paired_comparisons.csv：按飞行汇总、跨飞行波动与成对差值。',
        '- runs/：正常回放、静态段及全部缺测结果；traces/：完整预测及各窗口输出。',
        '- manuscript_experiment_zh.md：可以纳入论文的实验段落草稿。','',
        '## 核验与复现','',
        '4 项关键检查通过：独立分支与从头隐藏回放一致；延迟回调仍保留首个参考时刻；共同评分覆盖和三维范数正确；不跨输出间隙插值。原始 bag 不变，提取输入及估计器源代码哈希匹配。',
        '初次内部运行的快照只保留最后一个输出，遇到位置回调滞后时会漏评窗口首个样本。该中间结果保存在 initial_prefix_coverage_diagnostic/，不用于论文结果；修正为保留已发出的最近输出后，同步/延迟两类数值等价检查通过，最终全部样本覆盖 100%。未使用未来隐藏观测，也未通过外推补分。',
        '图形源检查无失败项；PDF 字号与碰撞检查通过，双面板对齐通过，完整图与每个分量已目视检查。源检查关于 125 mm 宽度的提示已审阅：当前没有指定投稿版式，125/180 mm 为约定的可编辑报告尺寸，后续按目标期刊调整。','',
        '```powershell',
        'python analysis/new_flight_comparison_20261111/test_comparison.py',
        'python analysis/new_flight_comparison_20261111/run_comparison.py',
        'python analysis/new_flight_comparison_20261111/make_figures.py',
        'python analysis/new_flight_comparison_20261111/audit_figures.py',
        'python analysis/new_flight_comparison_20261111/build_report.py',
        '```','',
        '首次提取运行 extract_inputs.py，需要 rosbags 与 ruamel.yaml；数值回放仅需 NumPy。绘图与 PDF 核查使用工作区临时依赖目录。所有工作均为离线计算，不连接飞机。'])
    (HERE/'README.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')
    draft=['# 实验部分草稿：真实飞行数据回放与短时位置缺测验证','',
        '为验证在原有 IMU 预测、位置修正及偏置估计框架中联合估计姿态与陀螺仪偏置的作用，采集三次室外四旋翼方形飞行数据。实验设定高度为 1 m、方形边长为 5 m，航点水平到达半径为 0.5 m，并要求连续停留不少于 2 s 后切换航段。IMU 与飞控局部位置记录频率分别约为 200 Hz 和 10 Hz。各次全程录包均包含起飞前连续静止原始数据以及起飞、航线、降落和落地后静止阶段。','',
        '比较方法包括原九状态 KF、完整 ESKF 及固定陀螺仪偏置的 ESKF。各方法从相同原始输入独立初始化，采用连续 30 s 静止标定；ESKF 与消融组其余参数一致，模型误差密度取采集时的 0.3。消融组将陀螺仪偏置固定为标定值，并去除对应误差协方差及随机游走。该消融对应确定性固定偏置假设。','',
        '在每个航段开始后第 2 s 分别隐藏 0.5、1 和 2 s 的位置观测，每个情景从相同正常历史独立重放。三种方法使用完全一致的缺测窗口与原始 IMU 输入。以该窗口未参与更新的飞控局部位置作为预测参考，分别计算水平、垂直及三维预测代理 RMSE。先对同次飞行四个航段的窗口指标求平均，再统计三次飞行的均值与样本标准差，独立样本数为 3。','',
        f"在 0.5、1 和 2 s 缺测下，原 KF 的三维预测代理 RMSE 均值分别为 {100*value(.5,'legacy'):.2f}、{100*value(1.,'legacy'):.2f} 和 {100*value(2.,'legacy'):.2f} cm；完整 ESKF 分别为 {100*value(.5,'eskf'):.2f}、{100*value(1.,'eskf'):.2f} 和 {100*value(2.,'eskf'):.2f} cm；固定偏置 ESKF 分别为 {100*value(.5,'eskf_fixed_bg'):.2f}、{100*value(1.,'eskf_fixed_bg'):.2f} 和 {100*value(2.,'eskf_fixed_bg'):.2f} cm。三次飞行的成对比较均表现出完整 ESKF 的水平和三维预测代理误差较低。正常航线及全部缺测分支均未发生运行重置，评分输出覆盖率为 100%。",'',
        f"分量分析表明，优势主要来自水平方向。2 s 缺测时完整 ESKF 的垂直预测代理 RMSE 均值为 {100*value(2.,'eskf','vertical_rmse_m_mean'):.2f} cm，高于原 KF 的 {100*value(2.,'legacy','vertical_rmse_m_mean'):.2f} cm，说明较长缺测下的垂直性能仍需进一步改善。",'',
        '上述结果支持在本组数据和记录参数下，联合姿态与陀螺仪偏置估计改善了短时水平预测一致性。参考位置来自同一飞控系统，与 IMU 输入之间可能存在相关误差，故上述指标不是独立真值条件下的绝对定位精度；也不能直接推广为闭环控制精度提升。三次实际飞行均采用同一 ESKF 位置反馈方式，离线基线回放与不同反馈方式的闭环对照实验应加以区分。']
    (HERE/'manuscript_experiment_zh.md').write_text('\n'.join(draft)+'\n',encoding='utf-8')
    print('Wrote factual report, manuscript draft, and integrity audit.')
    print(json.dumps(gains,indent=2))


if __name__=='__main__':main()
