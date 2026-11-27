"""Paired recorded-parameter replay with exact independent dropout branches."""
import copy
from collections import deque
from concurrent.futures import ProcessPoolExecutor,as_completed
import hashlib
import inspect
import json
from pathlib import Path
import sys
import numpy as np

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
sys.path.insert(0,str(ROOT/'src/gnss_filter/scripts'))
sys.path.insert(0,str(ROOT/'analysis/real_replay_20261111'))
from run_simulation_suite import load_legacy,write_csv
from run_bias_mechanism_experiment import FixedGyroBiasEskf
from replay_frozen import sample,static_summary
from gnss_filter.eskf import InertialEskf
from gnss_filter.eskf_runtime import ImuPositionEskf

METHODS=('legacy','eskf','eskf_fixed_bg')
METRICS=('horizontal_rmse_m','vertical_rmse_m','spatial_rmse_m')


class Engine:
    def __init__(self,method,flight):
        self.method=method
        if method=='legacy':self.est=load_legacy()(**flight['legacy_options'])
        else:
            opts=flight['eskf_options']
            self.est=ImuPositionEskf(**opts)
            if method=='eskf_fixed_bg':
                allowed=set(inspect.signature(InertialEskf).parameters)
                self.est.filter=FixedGyroBiasEskf(**{k:v for k,v in opts.items() if k in allowed})
        self.first_output=None
        self.last_row=None
        self.recent_rows=deque(maxlen=100)
        self.reasons={}

    def diag(self):
        return dict(resets=self.est.reset_count,rejected_positions=self.est.rejected_position_count,
            accepted_positions=self.est.accepted_position_count,
            calibration_restarts=getattr(self.est,'calibration_restarts',None),
            first_output_s=self.first_output,mode=self.est.mode,reasons=self.reasons.copy())

    def step(self,data,index,hidden=None):
        kind,i=data['order'][index]
        before=self.est.rejected_position_count
        if kind==1:
            row=data['position'][i]
            if hidden and hidden[0]<=row[0]<hidden[1]:return None
            accepted,reason=self.est.add_position(row[0],row[1:4])
            if not accepted:self.reasons[reason]=self.reasons.get(reason,0)+1
            return None
        row=data['imu'][i]
        if not (row[12] and row[13]):return None
        q=row[1:5] if row[11] else None
        if self.method=='legacy':
            state=self.est.add_imu(row[0],q,row[5:8]) if q is not None else None
        else:state=self.est.add_imu(row[0],q,row[5:8],row[8:11])
        rejected=self.est.rejected_position_count-before
        if rejected:
            reason=getattr(self.est,'last_rejection','internal')
            self.reasons[reason]=self.reasons.get(reason,0)+rejected
        if state is None:return None
        if not np.all(np.isfinite(state)):raise FloatingPointError('nonfinite filter state')
        qout=q if self.method=='legacy' else state[6:10]
        if abs(np.linalg.norm(qout)-1.)>1.e-5:raise FloatingPointError('invalid quaternion')
        bg=np.full(3,np.nan) if self.method=='legacy' else state[13:16]
        ba=np.full(3,np.nan) if self.method=='legacy' else state[10:13]
        value=np.r_[row[0],state[:6],qout,bg,ba]
        if self.first_output is None:self.first_output=float(row[0])
        self.last_row=value.copy()
        self.recent_rows.append(value.copy())
        return value


def nominal(engine,data,windows,route):
    captures={};rows=[];before_route=None;after_route=None
    indices={}
    for window in windows:indices.setdefault(window['branch_index'],[]).append(window['id'])
    for i in range(len(data['order'])):
        if i in indices:
            snap=copy.deepcopy(engine)
            for name in indices[i]:captures[name]=snap
        if before_route is None and data['receipt'][i]>=route[0]:before_route=engine.diag()
        if after_route is None and data['receipt'][i]>=route[1]:after_route=engine.diag()
        value=engine.step(data,i)
        if value is not None:rows.append(value)
    assert sum(engine.reasons.values())==engine.est.rejected_position_count
    return np.array(rows).reshape((-1,17)),captures,dict(final=engine.diag(),before_route=before_route,after_route=after_route)


def branch(snapshot,data,window):
    engine=copy.deepcopy(snapshot)
    # Position callbacks may arrive just after an IMU with a later header stamp.
    # Retain already-emitted prefix outputs to bracket the first hidden stamp;
    # these outputs preceded the hidden observation and contain no leakage.
    rows=[r.copy() for r in engine.recent_rows]
    for i in range(window['branch_index'],window['stop_index']):
        value=engine.step(data,i,(window['start_s'],window['end_s']))
        if value is not None:rows.append(value)
    assert sum(engine.reasons.values())==engine.est.rejected_position_count
    return np.array(rows).reshape((-1,17)),engine.diag()


def score(predictions,reference):
    valid={m:np.all(np.isfinite(p),axis=1) for m,p in predictions.items()}
    common=np.logical_and.reduce(list(valid.values()))
    results={}
    for m,p in predictions.items():
        e=p[common]-reference[common]
        result=dict(reference_samples=len(reference),scored_common_samples=int(common.sum()),
            own_coverage=float(valid[m].mean()),common_coverage=float(common.mean()))
        result.update(horizontal_rmse_m=float(np.sqrt(np.mean(np.sum(e[:,:2]**2,axis=1)))) if len(e) else None,
            vertical_rmse_m=float(np.sqrt(np.mean(e[:,2]**2))) if len(e) else None,
            spatial_rmse_m=float(np.sqrt(np.mean(np.sum(e**2,axis=1)))) if len(e) else None)
        results[m]=result
    return results


def run_flight(flight):
    path=HERE/'data'/flight['data_file']
    assert hashlib.sha256(path.read_bytes()).hexdigest()==flight['extracted_sha256']
    with np.load(path) as loaded:data={k:loaded[k] for k in loaded.files}
    arrs={};captures={};diags={};traces={m:{} for m in METHODS}
    for method in METHODS:
        arr,caps,diag=nominal(Engine(method,flight),data,flight['windows'],flight['route_s'])
        arrs[method],captures[method],diags[method]=arr,caps,diag
        traces[method]['normal']=arr
        print('flight %d nominal %s complete'%(flight['index'],method),flush=True)
    p=data['position']
    route=(p[:,0]>=flight['route_s'][0])&(p[:,0]<flight['route_s'][1])
    normal=score({m:sample(a,p[route,0]) for m,a in arrs.items()},p[route,1:4])
    for method,a in arrs.items():
        expected=data['imu'][(data['imu'][:,0]>=flight['route_s'][0])&(data['imu'][:,0]<flight['route_s'][1]),0]
        normal[method]['imu_output_coverage']=float(np.mean(np.isin(expected,a[:,0])))
        normal[method]['route_resets']=diags[method]['after_route']['resets']-diags[method]['before_route']['resets']
        normal[method]['route_rejected_positions']=diags[method]['after_route']['rejected_positions']-diags[method]['before_route']['rejected_positions']
    static=static_summary(arrs,*flight['static_s'])
    windows=[]
    for window in flight['windows']:
        output={};end_diags={}
        for method in METHODS:
            a,d=branch(captures[method][window['id']],data,window)
            output[method]=a;end_diags[method]=d
            traces[method][window['id']]=a
        for period,start,stop in [('held_out',window['start_s'],window['end_s']),
                                  ('recovery_consistency',window['end_s'],window['end_s']+2.)]:
            refs=p[(p[:,0]>=start)&(p[:,0]<stop)]
            scored=score({m:sample(a,refs[:,0]) for m,a in output.items()},refs[:,1:4])
            for method,metric in scored.items():
                prefix=captures[method][window['id']].diag();end=end_diags[method]
                windows.append(dict(flight=flight['index'],window_id=window['id'],leg=window['leg'],
                    duration_s=window['duration_s'],period=period,method=method,
                    start_s=start,end_s=stop,resets_after_branch=end['resets']-prefix['resets'],
                    rejections_after_branch=end['rejected_positions']-prefix['rejected_positions'],**metric))
    for method in METHODS:np.savez_compressed(HERE/'traces'/('flight%d_%s.npz'%(flight['index'],method)),**traces[method])
    result=dict(flight=flight['index'],flight_id=flight['flight_id'],normal=normal,static=static,windows=windows,diagnostics=diags)
    (HERE/'runs'/('flight%d.json'%flight['index'])).write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')
    return result


def summarize(results):
    rows=[row for result in results for row in result['windows']]
    write_csv(HERE/'window_metrics.csv',rows)
    grouped={}
    for row in rows:grouped.setdefault((row['flight'],row['duration_s'],row['period'],row['method']),[]).append(row)
    per_flight=[]
    for (flight,duration,period,method),values in grouped.items():
        r=dict(flight=flight,duration_s=duration,period=period,method=method,leg_windows=len(values),
            minimum_own_coverage=min(v['own_coverage'] for v in values),
            minimum_common_coverage=min(v['common_coverage'] for v in values))
        for key in METRICS:
            data=[v[key] for v in values if v[key] is not None]
            r[key]=float(np.mean(data)) if len(data)==4 else None
        per_flight.append(r)
    write_csv(HERE/'per_flight_metrics.csv',per_flight)
    summary=[]
    for duration in (.5,1.,2.):
        for period in ('held_out','recovery_consistency'):
            for method in METHODS:
                values=[r for r in per_flight if r['duration_s']==duration and r['period']==period and r['method']==method]
                r=dict(duration_s=duration,period=period,method=method,independent_flights=len(values),
                    minimum_coverage=min(v['minimum_common_coverage'] for v in values))
                for key in METRICS:
                    data=[v[key] for v in values if v[key] is not None]
                    r[key+'_mean']=float(np.mean(data)) if len(data)==3 else None
                    r[key+'_std']=float(np.std(data,ddof=1)) if len(data)==3 else None
                summary.append(r)
    write_csv(HERE/'summary.csv',summary)
    paired=[]
    for duration in (.5,1.,2.):
        for baseline in ('legacy','eskf_fixed_bg'):
            for key in METRICS:
                lookup={(r['flight'],r['method']):r[key] for r in per_flight if r['duration_s']==duration and r['period']=='held_out'}
                a=np.array([lookup[(i,baseline)] for i in (1,2,3)],dtype=float)
                b=np.array([lookup[(i,'eskf')] for i in (1,2,3)],dtype=float)
                delta=b-a
                paired.append(dict(duration_s=duration,baseline=baseline,metric=key,
                    pairs=3,eskf_minus_baseline_mean=float(delta.mean()),
                    paired_difference_std=float(delta.std(ddof=1)),eskf_lower_runs=int(np.sum(delta<0))))
    write_csv(HERE/'paired_comparisons.csv',paired)
    (HERE/'all_results.json').write_text(json.dumps(results,indent=2,allow_nan=False),encoding='utf-8')


def main():
    protocol=json.loads((HERE/'protocol.json').read_text())
    for name,digest in protocol['estimator_source_sha256'].items():
        assert hashlib.sha256((ROOT/name).read_bytes()).hexdigest()==digest
    results=[]
    with ProcessPoolExecutor(max_workers=3) as pool:
        jobs=[pool.submit(run_flight,f) for f in protocol['flights']]
        for job in as_completed(jobs):
            result=job.result();results.append(result)
            print('Completed flight',result['flight'],flush=True)
    summarize(sorted(results,key=lambda r:r['flight']))
    print('All recorded-parameter comparisons complete.',flush=True)


if __name__=='__main__':main()
