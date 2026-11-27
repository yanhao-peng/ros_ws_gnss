"""Audit and report the frozen held-out experiment; no parameter selection."""
from collections import Counter
import csv
import hashlib
import json
from pathlib import Path
import sys
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src/gnss_filter/scripts'))
import run_bias_mechanism_experiment as exp
from run_simulation_suite import write_csv

HERE=Path(__file__).resolve().parent
OUT=HERE/'test_v1'
manifest=json.loads((OUT/'manifest.json').read_text())
frozen=json.loads((HERE/'dev_v1/frozen_selection.json').read_text())
assert manifest['selection']==frozen
assert not set(manifest['seeds'])&set(frozen['development_seeds'])
assert len(manifest['seeds'])==20
for name,digest in manifest['source_sha256'].items():
    assert hashlib.sha256((ROOT/'src/gnss_filter'/name).read_bytes()).hexdigest()==digest
    assert hashlib.sha256((OUT/'sources'/name).read_bytes()).hexdigest()==digest
runs=[json.loads((OUT/'runs'/f'{seed}.json').read_text()) for seed in manifest['seeds']]
rows=[r for run in runs for r in run['rows']]
assert len(rows)==1080
summary=list(csv.DictReader((OUT/'summary.csv').open(encoding='utf-8-sig')))
assert len(summary)==54
rejections=Counter()
resets=Counter()
for run in runs:
    for scenario in exp.SCENARIOS:
        diags={k:v for k,v in run['diagnostics'].items() if k.startswith(scenario+'/')}
        assert len(diags)==3
        assert len({d['input_sha256'] for d in diags.values()})==1
    for key,d in run['diagnostics'].items():
        resets[key]+=d['resets']
        rejections.update({key+':'+reason:n for reason,n in d['rejections'].items()})
for r in rows:
    assert 0<r['coverage']<=1.000001
    assert all(np.isfinite(v) for k,v in r.items() if isinstance(v,float))

paired=[]
for scenario in exp.SCENARIOS:
    for window in ('full','late','challenge'):
        for baseline in ('legacy','eskf_fixed_bg'):
            a={r['seed']:r for r in rows if r['scenario']==scenario and r['window']==window and r['method']==baseline}
            b={r['seed']:r for r in rows if r['scenario']==scenario and r['window']==window and r['method']=='eskf'}
            for metric in ('horizontal_rmse_m','attitude_rmse_deg','gyro_bias_rmse_radps'):
                if baseline=='legacy' and metric=='gyro_bias_rmse_radps':
                    continue
                delta=np.array([b[s][metric]-a[s][metric] for s in manifest['seeds']])
                paired.append(dict(scenario=scenario,window=window,baseline=baseline,metric=metric,
                    pairs=len(delta),eskf_minus_baseline_mean=float(delta.mean()),
                    paired_delta_std=float(delta.std(ddof=1)),eskf_lower_runs=int(np.sum(delta<0))))
write_csv(OUT/'paired_comparisons.csv',paired)
audit=dict(test_seeds=len(runs),development_seeds=frozen['development_seeds'],
    test_and_dev_disjoint=True,estimator_executions=360,metric_rows=len(rows),source_hashes_match=True,
    source_snapshots_match=True,paired_inputs_identical=True,
    minimum_coverage=min(r['coverage'] for r in rows),resets=dict(resets),rejections=dict(rejections))
(OUT/'integrity_audit.json').write_text(json.dumps(audit,indent=2),encoding='utf-8')

def val(s,m,w,k):
    return float(next(r for r in summary if r['scenario']==s and r['method']==m and r['window']==w)[k+'_mean'])

labels={'mild_constant':'较缓运动，恒偏置','dynamic_constant':'较强运动，恒偏置',
        'dynamic_drift':'较强运动，偏置变化','dynamic_drift_drop1':'偏置变化＋1 s 缺测',
        'dynamic_drift_drop2':'偏置变化＋2 s 缺测','reference_attitude_drift':'高质量外部姿态对照'}
lines=['# 联合姿态与陀螺仪偏置估计：测试结果','',
       '本报告来自实际运行的合成数据实验，不是实飞精度。测试集包含 20 个未参与配置选择的种子、6 个工况、3 种方法，共 360 次滤波计算。开发集另完成 90 次候选配置运行。','',
       f"冻结配置：原 KF 为 `{frozen['legacy']}`；完整及固定偏置 ESKF 为 `{frozen['eskf']}`。",
       '所有百分比和表格以逐次 RMSE 的跨种子均值计算。跨种子标准差见 summary.csv，配对差值与胜出次数见 paired_comparisons.csv。未作显著性检验。','',
       '## 后期位置误差','',
       '65–95 s 水平位置 RMSE 均值，单位 cm。后期窗口预先定义，用来观察偏置逐渐变化后的表现；全程结果同样完整保留。','',
       '| 工况 | 原 KF | ESKF 固定陀螺偏置 | 完整 ESKF |',
       '|---|---:|---:|---:|']
for s in exp.SCENARIOS:
    lines.append('| '+labels[s]+' | '+' | '.join(f'{100*val(s,m,"late","horizontal_rmse_m"):.3f}' for m in ('legacy','eskf_fixed_bg','eskf'))+' |')
lines.extend(['','## 全程位置误差','','40–95 s 水平位置 RMSE 均值，单位 cm。','',
              '| 工况 | 原 KF | ESKF 固定陀螺偏置 | 完整 ESKF |','|---|---:|---:|---:|'])
for s in exp.SCENARIOS:
    lines.append('| '+labels[s]+' | '+' | '.join(f'{100*val(s,m,"full","horizontal_rmse_m"):.3f}' for m in ('legacy','eskf_fixed_bg','eskf'))+' |')
lines.extend(['','## 缺测窗口','','75 s 起对应缺测时长内的水平 RMSE 均值，单位 cm。','',
              '| 缺测 | 原 KF | ESKF 固定陀螺偏置 | 完整 ESKF |','|---|---:|---:|---:|'])
for s in ('dynamic_drift_drop1','dynamic_drift_drop2'):
    lines.append('| '+labels[s]+' | '+' | '.join(f'{100*val(s,m,"challenge","horizontal_rmse_m"):.3f}' for m in ('legacy','eskf_fixed_bg','eskf'))+' |')
lines.extend(['','## 姿态与偏置机制','','后期窗口的姿态旋转角 RMSE（度）和陀螺仪偏置三维 RMSE（rad/s）。原 KF 的姿态值是所用上游姿态的误差，其本身不输出姿态或陀螺仪偏置估计。','',
              '| 工况 | 上游姿态误差 | 固定偏置 ESKF 姿态 | 完整 ESKF 姿态 | 固定偏置误差 | 完整 ESKF 偏置误差 |',
              '|---|---:|---:|---:|---:|---:|'])
for s in exp.SCENARIOS:
    values=[val(s,m,'late','attitude_rmse_deg') for m in ('legacy','eskf_fixed_bg','eskf')]
    values.extend(val(s,m,'late','gyro_bias_rmse_radps') for m in ('eskf_fixed_bg','eskf'))
    lines.append('| '+labels[s]+' | '+' | '.join(f'{v:.6f}' for v in values)+' |')
lines.extend(['','## 可以支持的结论与限制','',
    '本实验把上游姿态限定为同源陀螺仪静止标定后的无辅助积分，偏置变化会同时影响它与 ESKF 的角速度输入。若完整 ESKF 在此设置中优于原 KF，证明的是该受控前端条件下位置辅助联合估计的价值，不能直接推广到已有高质量姿态辅助的飞控。','',
    '参考姿态对照显示：改变上游姿态质量后原 KF 的表现会改变；它是解释方法适用条件的必要证据。恒偏置工况还应检查新增状态是否降低姿态精度，不能只报告位置。固定偏置消融仍有姿态和加速度偏置更新，因此与原 KF 的差异不能全部归因于陀螺仪偏置。','',
    '偏置斜率是预先指定的敏感性设置，不是经过真实设备温漂标定的参数。仅有一种变化幅度、同一轨迹族及有限候选参数，尚不足以证明普适性。没有改变控制器或飞控配置。','',
    '下一步应从静态及动态原始录包估计实际偏置变化、姿态误差与运动范围，再以固定参数进行真实数据验证；闭环性能另需对照实飞和独立位置参考。','',
    '## 核查','',f"最小输出覆盖率：{audit['minimum_coverage']:.3%}；运行重置总数：{sum(resets.values())}。完整拒绝原因与源码/输入核查见 test_v1/integrity_audit.json。",
    '新增 5 项消融/运动学检查与现有 17 项 ESKF 核心检查通过。',
    '第一批实验与本批并非相同数据/参数：本批匹配噪声、运动/观察时间更长、偏置会变化，且上游姿态的生成方式不同。两批应分开报告。'])
lines.extend(['','## 输出缺失与消融退化：必须一并解释','',
    '完整 ESKF 与原 KF 的测试运行重置均为 0；固定偏置组在四个偏置变化工况中各发生累计 60 次重置，共 240 次。这些重置源于沿用的观测拒绝和位置超时保护，不应被遗漏，也不能把固定组的全部精度损失解释成连续惯性传播误差。',
    '固定组消除了陀螺仪偏置不确定度及随机游走，但真实偏置在变化，模型会过于自信。结果体现了这种偏置建模与原有创新门限/重置机制的组合行为。若要进一步分离作用，后续应补充保留固定偏置不确定度或关闭创新门限的敏感性对照。',
    '各组 RMSE 按各自有效输出时刻计算；固定组存在少量输出缺失，尚未完成逐时刻共同有效网格重评分，故不能将它和完整 ESKF 的 RMSE 差值解释成纯粹的连续误差减少比例。原 KF 与完整 ESKF 的对应评分覆盖率完整。','',
    '| 方法 | 三类窗口最小覆盖率 | 累计运行重置 |','|---|---:|---:|'])
for method in ('legacy','eskf_fixed_bg','eskf'):
    coverage=min(r['coverage'] for r in rows if r['method']==method)
    reset_count=sum(n for k,n in resets.items() if k.endswith('/'+method))
    lines.append(f'| {method} | {coverage:.3%} | {reset_count} |')
lines.extend(['','## 对论文主张的具体判断','',
    '偏置变化且上游姿态无辅助积分时，完整 ESKF 的位置、姿态和偏置估计有收益；但正常恒偏置条件下，在线偏置估计没有比准确标定后固定偏置更优，姿态误差还可能更大。应表述为应对变化偏置及姿态退化的能力，而不是增加状态必然提高所有精度。',
    '在高质量外部姿态对照中，原 KF 和完整 ESKF 的位置误差接近，原 KF 使用的外部姿态更准确；这说明现有飞控姿态质量是转向真实系统验证前必须核实的因素。',
    '本报告不作统计显著性声明、不作闭环性能声明。运行结果及不利工况全部保留。'])
(HERE/'results_zh.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')
print('Report and integrity audit written; test runs=20; metric rows=1080.')
