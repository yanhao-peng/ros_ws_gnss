#!/usr/bin/env python3
"""Mechanism study with development-only selection and held-out evaluation.

Synthetic local-position observations, no flight hardware. The gyro-only
upstream attitude is an explicitly limited frontend, not a flight-controller
attitude simulation. A reference-attitude control exposes that dependency.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
import hashlib
import json
import math
from pathlib import Path
import platform
import sys

import numpy as np
from run_simulation_suite import load_legacy, write_csv, PACKAGE
from gnss_filter.eskf import (GRAVITY, InertialEskf, quaternion_exp,
    quaternion_product, quaternion_difference, rotation_matrix)
from gnss_filter.eskf_runtime import ImuPositionEskf

DT, END, MOTION, SCORE = .01, 95., 35., 40.
SCENARIOS = ('mild_constant', 'dynamic_constant', 'dynamic_drift',
             'dynamic_drift_drop1', 'dynamic_drift_drop2', 'reference_attitude_drift')
DEV_SEEDS = list(range(2026111200, 2026111203))
TEST_SEEDS = list(range(2026111300, 2026111320))
PROFILES = {'legacy_default': {'acceleration_noise': .30},
            'legacy_matched': {'acceleration_noise': .03},
            'eskf_default': {},
            'eskf_matched': {'acceleration_noise': .03, 'gyro_noise': .002},
            'eskf_tracking': {'gyro_bias_random_walk': .001}}


class FixedGyroBiasEskf(InertialEskf):
    """Deterministic calibrated gyro bias: remove its covariance AND diffusion.

    All remaining prediction, correction, guards, and initialization are the
    original implementation. No runtime flight class is modified.
    """
    def initialize(self, *args):
        super().initialize(*args)
        self.covariance[12:15, :] = 0.
        self.covariance[:, 12:15] = 0.
        self.gyro_bias_random_walk = 0.


def translation(t, scale=1.):
    u = max(0., t-MOTION)
    amplitudes = scale*np.array([3., 2., .4])
    rates = np.array([.30, .23, .19])
    s, c = np.sin(rates*u), np.cos(rates*u)
    p = amplitudes*(1.-c)**2
    v = amplitudes*2.*(1.-c)*s*rates
    a = amplitudes*2.*rates**2*(s*s+(1.-c)*c)
    return p, v, a


def attitude_matrix(t, scale=1.):
    u = max(0., t-MOTION)
    a = translation(t, scale)[2]
    thrust = a+np.array([0., 0., GRAVITY])
    b3 = thrust/np.linalg.norm(thrust)
    yaw = .6*math.sin(.24*u)**2
    heading = np.array([math.cos(yaw), math.sin(yaw), 0.])
    b2 = np.cross(b3, heading)
    b2 /= np.linalg.norm(b2)
    return np.column_stack((np.cross(b2, b3), b2, b3))


def matrix_quaternion(r):
    # Rotations here are within the positive-trace branch, well away from pi.
    w = .5*math.sqrt(1.+np.trace(r))
    return np.array([r[2,1]-r[1,2], r[0,2]-r[2,0], r[1,0]-r[0,1], 4*w*w])/(4*w)


def gyro_truth(t, scale=1.):
    h = 1.e-4
    r = attitude_matrix(t, scale)
    derivative = (attitude_matrix(t+h, scale)-attitude_matrix(t-h, scale))/(2*h)
    skew = r.T@derivative
    return np.array([skew[2,1]-skew[1,2], skew[0,2]-skew[2,0], skew[1,0]-skew[0,1]])*.5


def bias(t, drifting):
    # Controlled ramp, reaching (0.005,-0.004,0.003) rad/s added bias at 95 s.
    # This is a sensitivity setting, not a measured MPU/flight-controller spec.
    return np.array([.005, -.003, .001])+(
        np.array([.0001, -.00008, .00006])*max(0., t-45.) if drifting else 0.)


def base_motion(scale):
    times = np.arange(round(END/DT)+1)*DT
    arrays = []
    for t in times:
        mid = max(0., t-DT/2)
        r = attitude_matrix(mid, scale)
        a = translation(mid, scale)[2]
        arrays.append(np.r_[translation(t, scale)[0],
                            matrix_quaternion(attitude_matrix(t, scale)),
                            r.T@(a+np.array([0.,0.,GRAVITY])), gyro_truth(mid, scale)])
    return times, np.array(arrays)


def generate(seed, scenario, cached):
    scale = .25 if scenario == 'mild_constant' else 1.
    times, ideal = cached[scale]
    rng = np.random.default_rng(seed)
    n = len(times)
    acceleration = ideal[:,7:10]+[.1,-.2,.08]+rng.normal(0.,.03,(n,3))
    drifting = 'drift' in scenario
    bg = np.array([bias(t-DT/2, drifting) for t in times])
    gyro = ideal[:,10:13]+bg+rng.normal(0.,.002,(n,3))
    position = ideal[:,:3]+rng.normal(0.,[.03,.03,.04],(n,3))
    attitude_noise = rng.normal(0.,.003,(n,3))
    # Shared gyro-derived frontend: stationary calibration then open-loop gyro.
    calibrated = gyro[times < 30.].mean(axis=0)
    q = np.array([0.,0.,0.,1.])
    events = []
    for i,t in enumerate(times):
        if t > MOTION:
            q = quaternion_product(q, quaternion_exp((gyro[i]-calibrated)*DT))
            q /= np.linalg.norm(q)
        observed_q = q.copy()
        if scenario == 'reference_attitude_drift':
            observed_q = quaternion_product(ideal[i,3:7], quaternion_exp(attitude_noise[i]))
        events.append((t, 'imu', observed_q, acceleration[i], gyro[i]))
        if i % 10 == 0:
            duration = 1. if scenario.endswith('drop1') else 2. if scenario.endswith('drop2') else 0.
            if not (75. <= t < 75.+duration):
                events.append((t, 'position', position[i]))
    return events


def simulate(events, family, options, fixed=False):
    est = load_legacy()(**options) if family == 'legacy' else ImuPositionEskf(**options)
    if fixed:
        est.filter = FixedGyroBiasEskf(**options)
    rows, rejects = [], {}
    for e in events:
        t = e[0]
        if e[1] == 'position':
            accepted, reason = est.add_position(t,e[2])
            if not accepted:
                rejects[reason] = rejects.get(reason,0)+1
            continue
        _,_,q,a,w = e
        state = est.add_imu(t,q,a) if family=='legacy' else est.add_imu(t,q,a,w)
        if state is not None and t >= SCORE:
            orientation = q if family=='legacy' else state[6:10]
            bg = np.full(3,np.nan) if family=='legacy' else state[13:16]
            rows.append(np.r_[t,state[:6],orientation,bg])
    if not rows:
        raise ValueError('no outputs')
    return np.array(rows), dict(resets=est.reset_count,rejections=rejects,
                               calibration_restarts=getattr(est,'calibration_restarts',0))


def metrics(arr, scenario):
    scale = .25 if scenario == 'mild_constant' else 1.
    ref = np.array([np.r_[*translation(t,scale)[:2]] for t in arr[:,0]])
    e = arr[:,1:7]-ref
    ae = np.array([np.linalg.norm(quaternion_difference(matrix_quaternion(attitude_matrix(t,scale)),q))
                   for t,q in zip(arr[:,0],arr[:,7:11])])
    bg = np.array([bias(t,'drift' in scenario) for t in arr[:,0]])
    be = arr[:,11:14]-bg
    duration = 1. if scenario.endswith('drop1') else 2.
    windows = dict(full=(SCORE,END),late=(65.,95.),challenge=(75.,75.+duration))
    result = []
    for name,(start,stop) in windows.items():
        mask = (arr[:,0]>=start)&(arr[:,0]<(stop+1.e-8 if name in ('full','late') else stop))
        expected=round((stop-start)/DT)+(name in ('full','late'))
        ep=e[mask]
        if not len(ep):
            raise ValueError('empty scoring window')
        result.append(dict(window=name,coverage=len(ep)/expected,
            horizontal_rmse_m=float(np.sqrt(np.mean(np.sum(ep[:,:2]**2,axis=1)))),
            vertical_rmse_m=float(np.sqrt(np.mean(ep[:,2]**2))),
            velocity_rmse_mps=float(np.sqrt(np.mean(np.sum(ep[:,3:]**2,axis=1)))),
            attitude_rmse_deg=float(np.sqrt(np.mean(ae[mask]**2))*180./np.pi),
            gyro_bias_rmse_radps=None if np.isnan(be).any() else float(np.sqrt(np.mean(np.sum(be[mask]**2,axis=1))))))
    return result


def run_job(seed, phase, selection, directory):
    out = Path(directory)
    cached={scale:base_motion(scale) for scale in (.25,1.)}
    rows, diagnostics = [], {}
    for scenario in SCENARIOS:
        events=generate(seed,scenario,cached)
        digest=hashlib.sha256()
        for e in events:
            digest.update(e[1].encode())
            digest.update(np.asarray(np.r_[e[0],*e[2:]],dtype='<f8').tobytes())
        methods = list(PROFILES) if phase=='dev' else ['legacy','eskf','eskf_fixed_bg']
        for method in methods:
            profile=method if phase=='dev' else selection['legacy' if method=='legacy' else 'eskf']
            family='legacy' if method.startswith('legacy') else 'eskf'
            arr,diag=simulate(events,family,PROFILES[profile],fixed=method=='eskf_fixed_bg')
            for metric in metrics(arr,scenario):
                rows.append(dict(seed=seed,scenario=scenario,method=method,profile=profile,**metric))
            diagnostics[scenario+'/'+method]=dict(input_sha256=digest.hexdigest(),**diag)
            if phase=='test' and seed==TEST_SEEDS[0]:
                np.savetxt(out/'traces'/f'{scenario}_{method}.csv',arr,delimiter=',',
                    header='time_s,x,y,z,vx,vy,vz,qx,qy,qz,qw,bgx,bgy,bgz',comments='')
    result=dict(seed=seed,rows=rows,diagnostics=diagnostics)
    (out/'runs'/f'{seed}.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')
    return result


def aggregate(results,out):
    rows=[r for result in results for r in result['rows']]
    write_csv(out/'per_run_metrics.csv',rows)
    grouped={}
    for row in rows:
        grouped.setdefault((row['scenario'],row['method'],row['window']),[]).append(row)
    summary=[]
    for (scenario,method,window),values in grouped.items():
        r=dict(scenario=scenario,method=method,window=window,repeats=len(values))
        for key in ('coverage','horizontal_rmse_m','vertical_rmse_m','velocity_rmse_mps','attitude_rmse_deg','gyro_bias_rmse_radps'):
            data=[v[key] for v in values if v[key] is not None]
            r[key+'_mean']=float(np.mean(data)) if data else None
            r[key+'_std']=float(np.std(data,ddof=1)) if len(data)>1 else None
        summary.append(r)
    write_csv(out/'summary.csv',summary)
    return rows,summary


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--phase',choices=['dev','test'],required=True)
    parser.add_argument('--output-dir',type=Path,required=True)
    parser.add_argument('--selection',type=Path)
    parser.add_argument('--workers',type=int,default=4)
    args=parser.parse_args()
    if args.workers<1:
        parser.error('workers must be positive')
    selection=None
    if args.phase=='test':
        if not args.selection:
            parser.error('test requires frozen development selection')
        selection=json.loads(args.selection.read_text(encoding='utf-8'))
    out=args.output_dir.resolve()
    out.mkdir(parents=True,exist_ok=True)
    if (out/'manifest.json').exists():
        parser.error('use a new output directory to preserve prior results')
    for name in ('runs','traces'):
        (out/name).mkdir(exist_ok=True)
    seeds=DEV_SEEDS if args.phase=='dev' else TEST_SEEDS
    sources=[Path(__file__),PACKAGE/'scripts/run_simulation_suite.py',PACKAGE/'scripts/imu_position_ekf_node.py',
             PACKAGE/'src/gnss_filter/eskf.py',PACKAGE/'src/gnss_filter/eskf_runtime.py']
    manifest=dict(protocol='bias_mechanism_v1',phase=args.phase,seeds=seeds,scenarios=SCENARIOS,
        profiles=PROFILES,selection=selection,selection_sha256=hashlib.sha256(args.selection.read_bytes()).hexdigest() if args.selection else None,
        python=sys.version,numpy=np.__version__,platform=platform.platform(),
        source_sha256={str(p.relative_to(PACKAGE)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources})
    if selection and selection['source_sha256'] != manifest['source_sha256']:
        parser.error('source differs from frozen development selection')
    for source in sources:
        target=out/'sources'/source.relative_to(PACKAGE)
        target.parent.mkdir(parents=True,exist_ok=True)
        target.write_bytes(source.read_bytes())
    (out/'manifest.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
    results=[]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        jobs=[pool.submit(run_job,s,args.phase,selection,str(out)) for s in seeds]
        for job in as_completed(jobs):
            results.append(job.result())
            print(f'{args.phase}: {len(results)}/{len(seeds)} seeds completed',flush=True)
    rows,summary=aggregate(sorted(results,key=lambda x:x['seed']),out)
    if args.phase=='dev':
        # Equal weight per scenario and seed. Coverage loss incurs a penalty;
        # selection cannot improve by dropping difficult output intervals.
        scores={m:float(np.mean([r['horizontal_rmse_m']+10.*max(0.,1.-r['coverage'])
                  for r in rows if r['method']==m and r['window']=='full'])) for m in PROFILES}
        chosen={family:min((m for m in PROFILES if m.startswith(family)),key=lambda m:scores[m]) for family in ('legacy','eskf')}
        chosen.update(objective='equal-weight full-window horizontal RMSE + 10m * missing-output fraction',
                      development_seeds=seeds,development_scores=scores,
                      source_sha256=manifest['source_sha256'])
        (out/'frozen_selection.json').write_text(json.dumps(chosen,indent=2),encoding='utf-8')
        print(json.dumps(chosen,indent=2),flush=True)
    print(str(out),flush=True)


if __name__=='__main__':
    main()
