#!/usr/bin/env python3
"""Standalone paired simulation; no ROS installation or flight hardware needed.

Loads the existing legacy numerical class through AST, excluding ROS imports
and node code without changing its equations. Outputs are synthetic evidence.
"""
import argparse
import ast
from concurrent.futures import ProcessPoolExecutor, as_completed
import csv
import hashlib
import json
import math
from pathlib import Path
import platform
import sys
import time

import numpy as np

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / 'src'))
from gnss_filter.eskf import GRAVITY, quaternion_exp, rotation_matrix
from gnss_filter.eskf_runtime import ImuPositionEskf

SCENARIOS = ('straight', 'turn', 'attitude_drift', 'dropout_0.5s',
             'dropout_1s', 'dropout_2s', 'spikes')
DT, END, MOTION, SCORE = .01, 65., 35., 36.
SEED_START = 2026111100


def load_legacy():
    path = PACKAGE / 'scripts/imu_position_ekf_node.py'
    tree = ast.parse(path.read_text(encoding='utf-8'))
    names = {'quaternion_matrix_xyzw', 'ImuPositionEkf'}
    nodes = [n for n in tree.body if isinstance(n, (ast.FunctionDef, ast.ClassDef))
             and n.name in names]
    assert len(nodes) == 2
    scope = dict(np=np, math=math, GRAVITY=GRAVITY)
    exec(compile(ast.Module(body=nodes, type_ignores=[]), str(path), 'exec'), scope)
    return scope['ImuPositionEkf']


def truth(t, straight=False):
    """Analytic p, v, a, yaw, yaw rate; stationary until MOTION.

    Position/velocity are continuous at motion onset. Acceleration is piecewise
    continuous; sensor input is sampled at integration-interval midpoints.
    """
    u = max(0., t-MOTION)
    w, a = .25, .15
    if straight:
        direction = np.array([1., .5, .25])
        p = direction * a/w**2 * (1.-math.cos(w*u))
        v = direction * a/w * math.sin(w*u)
        acc = direction * a * math.cos(w*u)
        yaw, rate = 0., 0.
    else:
        p = np.array([a/w**2*(1.-math.cos(w*u)),
                      a/w**2*(w*u-math.sin(w*u)), .5*(1.-math.cos(.15*u))])
        v = np.array([a/w*math.sin(w*u), a/w*(1.-math.cos(w*u)), .075*math.sin(.15*u)])
        acc = np.array([a*math.cos(w*u), a*math.sin(w*u), .01125*math.cos(.15*u)])
        yaw, rate = w*u, w
    if t <= MOTION:
        acc, rate = np.zeros(3), 0.
    return p, v, acc, yaw, rate


def generate(seed, scenario):
    rng = np.random.default_rng(seed)
    straight = scenario == 'straight'
    times = np.arange(round(END/DT)+1)*DT
    n = len(times)
    # Draw the same primitive noise arrays for all scenarios of one seed.
    an = rng.normal(0., .03, (n, 3))
    wn = rng.normal(0., .002, (n, 3))
    pn = rng.normal(0., [.03, .03, .04], (n, 3))
    events = []
    for i, t in enumerate(times):
        u = max(0., t-MOTION)
        p, v, _, yaw, _ = truth(t, straight)
        _, _, acc, mid_yaw, rate = truth(max(0., t-DT/2), straight)
        qmid = quaternion_exp(np.array([0., 0., mid_yaw]))
        drift = .01*u if scenario == 'attitude_drift' else 0.
        q = quaternion_exp(np.array([0., 0., yaw+drift]))
        force = rotation_matrix(qmid).T @ (acc+np.array([0., 0., GRAVITY]))
        bias = np.array([.1, -.2, .08])
        events.append((t, 'imu', q, force+bias+an[i],
                       np.array([.005, -.003, .001+rate])+wn[i]))
        if i % 10 == 0:
            if scenario.startswith('dropout_'):
                duration = float(scenario.split('_')[1][:-1])
                if 50. <= t < 50.+duration:
                    continue
            measured = p+pn[i]
            # 8 horizontal sigma, once per second; chosen below speed guard
            # scale to expose innovation gating rather than only speed gating.
            if scenario == 'spikes' and 50. <= t < 55. and i % 100 == 0:
                measured = measured+np.array([.24, 0., 0.])
            events.append((t, 'position', measured))
    return events


def simulate(events, method):
    if method == 'legacy_kf':
        estimator = load_legacy()()
    else:
        # A huge finite threshold disables only NIS rejection. All other
        # guards remain active and identical to the full ESKF.
        options = {'innovation_gate': 1.e100} if method == 'eskf_no_nis_gate' else {}
        estimator = ImuPositionEskf(**options)
    output, rejections = [], {}
    started = time.perf_counter()
    for event in events:
        t, kind = event[:2]
        if kind == 'position':
            accepted, reason = estimator.add_position(t, event[2])
            if not accepted:
                rejections[reason] = rejections.get(reason, 0)+1
        else:
            _, _, q, a, w = event
            state = (estimator.add_imu(t, q, a) if method == 'legacy_kf'
                     else estimator.add_imu(t, q, a, w))
            if state is not None and t >= SCORE:
                if not np.all(np.isfinite(state)):
                    raise ValueError('nonfinite state')
                output.append(np.r_[t, state[:6]])
    arr = np.asarray(output)
    if len(arr) == 0:
        raise ValueError('no scoring outputs')
    return arr, dict(rejections=rejections, resets=estimator.reset_count,
                     calibration_restarts=getattr(estimator, 'calibration_restarts', 0),
                     accepted_positions=estimator.accepted_position_count,
                     elapsed_s=time.perf_counter()-started)


def metric_rows(seed, scenario, method, arr, diagnostics):
    ref = np.array([np.r_[*truth(t, scenario == 'straight')[:2]] for t in arr[:, 0]])
    error = arr[:, 1:]-ref
    windows = {'full': (SCORE, END), 'challenge': (50., 55.), 'recovery': (55., 57.)}
    if scenario.startswith('dropout_'):
        finish = 50.+float(scenario.split('_')[1][:-1])
        windows.update(challenge=(50., finish), recovery=(finish, finish+2.))
    rows = []
    for name, (start, stop) in windows.items():
        # End exclusive, except the final endpoint of full scoring.
        mask = (arr[:, 0] >= start) & ((arr[:, 0] < stop) if name != 'full' else (arr[:, 0] <= stop))
        e = error[mask]
        expected = round((stop-start)/DT)+(name == 'full')
        row = dict(seed=seed, scenario=scenario, method=method, window=name,
                   samples=len(e), expected_samples=expected, coverage=len(e)/expected,
                   horizontal_rmse_m=float(np.sqrt(np.mean(np.sum(e[:, :2]**2, axis=1)))) if len(e) else None,
                   vertical_rmse_m=float(np.sqrt(np.mean(e[:, 2]**2))) if len(e) else None,
                   position_mae_3d_m=float(np.mean(np.linalg.norm(e[:, :3], axis=1))) if len(e) else None,
                   velocity_rmse_3d_mps=float(np.sqrt(np.mean(np.sum(e[:, 3:]**2, axis=1)))) if len(e) else None,
                   position_peak_3d_m=float(np.max(np.linalg.norm(e[:, :3], axis=1))) if len(e) else None,
                   resets=diagnostics['resets'])
        rows.append(row)
    return rows


def run_seed(seed, out_dir):
    out = Path(out_dir)
    rows, diagnostics = [], {}
    for scenario in SCENARIOS:
        events = generate(seed, scenario)
        # Exact input bytes fingerprint, including measurements excluded by
        # dropout generation: only actually dispatched events enter this hash.
        digest = hashlib.sha256()
        for event in events:
            digest.update(event[1].encode())
            digest.update(np.asarray(np.r_[event[0], *event[2:]], dtype='<f8').tobytes())
        methods = ['legacy_kf', 'eskf']
        if scenario == 'spikes':
            methods.append('eskf_no_nis_gate')
        for method in methods:
            arr, diag = simulate(events, method)
            rows.extend(metric_rows(seed, scenario, method, arr, diag))
            diagnostics[scenario+'/'+method] = dict(input_sha256=digest.hexdigest(), **diag)
            if seed == SEED_START:
                np.savetxt(out/'traces'/f'{scenario}_{method}.csv', arr, delimiter=',',
                           header='time_s,x_m,y_m,z_m,vx_mps,vy_mps,vz_mps', comments='')
    result = dict(seed=seed, rows=rows, diagnostics=diagnostics)
    (out/'runs'/f'{seed}.json').write_text(json.dumps(result, indent=2, allow_nan=False), encoding='utf-8')
    return result


def write_csv(path, rows):
    with path.open('w', newline='', encoding='utf-8-sig') as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def summarize(results, out):
    rows = [r for result in results for r in result['rows']]
    write_csv(out/'per_run_metrics.csv', rows)
    grouped = {}
    for r in rows:
        grouped.setdefault((r['scenario'], r['method'], r['window']), []).append(r)
    summaries = []
    for (scenario, method, window), values in grouped.items():
        row = dict(scenario=scenario, method=method, window=window, repeats=len(values))
        for key in ('horizontal_rmse_m', 'vertical_rmse_m', 'position_mae_3d_m',
                    'velocity_rmse_3d_mps', 'position_peak_3d_m', 'coverage', 'resets'):
            data = [v[key] for v in values if v[key] is not None]
            row[key+'_mean'] = float(np.mean(data)) if data else None
            row[key+'_std'] = float(np.std(data, ddof=1)) if len(data)>1 else 0.
        summaries.append(row)
    write_csv(out/'summary.csv', summaries)
    paired = []
    for scenario in SCENARIOS:
        for window in ('full', 'challenge', 'recovery'):
            for baseline in (['legacy_kf', 'eskf_no_nis_gate'] if scenario == 'spikes' else ['legacy_kf']):
                a = {r['seed']:r for r in rows if r['scenario']==scenario and r['method']==baseline and r['window']==window}
                b = {r['seed']:r for r in rows if r['scenario']==scenario and r['method']=='eskf' and r['window']==window}
                delta = np.array([b[s]['horizontal_rmse_m']-a[s]['horizontal_rmse_m'] for s in sorted(a)])
                paired.append(dict(scenario=scenario, window=window, baseline=baseline,
                                   pairs=len(delta), eskf_minus_baseline_rmse_mean_m=float(delta.mean()),
                                   paired_delta_std_m=float(delta.std(ddof=1)) if len(delta)>1 else 0.,
                                   eskf_lower_rmse_runs=int(np.sum(delta<0))))
    write_csv(out/'paired_comparisons.csv', paired)
    lines = ['# Offline simulation results', '',
             'Synthetic analytic truth only. No new hardware or flight experiment was performed.', '',
             'Frozen protocol: 100 Hz IMU, 10 Hz position, 35 s stationary before motion, scoring 36–65 s.',
             'Noise per sample: acceleration 0.03 m/s², gyro 0.002 rad/s, position (0.03, 0.03, 0.04) m.',
             'Constant IMU biases: (0.1, -0.2, 0.08) m/s² and (0.005, -0.003, 0.001) rad/s.',
             'All estimators retain source default parameters (including acceleration_model_density=0); this is not the tuned flight configuration.',
             'Only attitude_drift adds upstream yaw drift 0.01 rad/s after motion onset; no time-varying IMU bias is injected.',
             'Spikes: +0.24 m in x at 50, 51, 52, 53, 54 s. Dropouts start at 50 s, end exclusive.',
             'Each method shares exact sensor arrays and timestamps. Stored IMU outputs are predictions before same-stamp position correction.',
             'Challenge/recovery windows are specified in per_run_metrics.csv. Variability is across seeds, not across high-rate samples.', '',
             '| Scenario | Method | Full horizontal RMSE mean ± SD (m) | Challenge RMSE mean (m) | Coverage |',
             '|---|---|---:|---:|---:|']
    for r in summaries:
        if r['window'] != 'full':
            continue
        c = next(x for x in summaries if x['scenario']==r['scenario'] and x['method']==r['method'] and x['window']=='challenge')
        lines.append(f"| {r['scenario']} | {r['method']} | {r['horizontal_rmse_m_mean']:.5f} ± {r['horizontal_rmse_m_std']:.5f} | {c['horizontal_rmse_m_mean']:.5f} | {r['coverage_mean']:.3%} |")
    lines.extend(['', 'Negative paired differences favor ESKF; all comparisons, including regressions, are retained.',
                  'AST loading excludes ROS imports/node wrappers; the legacy numerical function/class bodies are unchanged.',
                  'This batch is controlled synthetic evidence, not real-flight accuracy or an exhaustive robustness benchmark.',
                  'No significance or real-time claim is made. Elapsed times include desktop execution and process contention.'])
    (out/'report.md').write_text('\n'.join(lines)+'\n', encoding='utf-8')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--repeats', type=int, default=20)
    parser.add_argument('--workers', type=int, default=4)
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    if args.repeats < 1 or args.workers < 1:
        parser.error('repeats and workers must be positive')
    out = args.output_dir.resolve()
    out.mkdir(parents=True, exist_ok=True)
    for name in ('runs', 'traces'):
        (out/name).mkdir(exist_ok=True)
    sources = [Path(__file__), PACKAGE/'scripts/imu_position_ekf_node.py',
               PACKAGE/'src/gnss_filter/eskf.py', PACKAGE/'src/gnss_filter/eskf_runtime.py']
    manifest = dict(protocol='simulation_suite_v1', seeds=list(range(SEED_START, SEED_START+args.repeats)),
                    scenarios=SCENARIOS, dt_s=DT, duration_s=END, motion_start_s=MOTION,
                    score_start_s=SCORE, python=sys.version, numpy=np.__version__,
                    platform=platform.platform(), workers=args.workers,
                    source_sha256={str(p.relative_to(PACKAGE)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources})
    (out/'manifest.json').write_text(json.dumps(manifest, indent=2), encoding='utf-8')
    results = []
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        jobs = [pool.submit(run_seed, seed, str(out)) for seed in manifest['seeds']]
        for job in as_completed(jobs):
            result = job.result()
            results.append(result)
            print(f"Completed seed {result['seed']}: {len(results)}/{args.repeats}", flush=True)
    summarize(sorted(results, key=lambda r:r['seed']), out)
    print(f'Results: {out}', flush=True)


if __name__ == '__main__':
    main()
