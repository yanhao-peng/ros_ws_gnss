"""Frozen-profile replay: static from scratch; flight shared-prior reinit.

No measurement corruption except predeclared held-out position windows. Held
out positions are correlated prediction proxies, never positioning truth.
"""
import hashlib
import json
from pathlib import Path
import sys
import numpy as np

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
sys.path.insert(0,str(ROOT/'src/gnss_filter/scripts'))
from run_bias_mechanism_experiment import FixedGyroBiasEskf, PROFILES
from run_simulation_suite import load_legacy, write_csv
from gnss_filter.eskf import quaternion_difference
from gnss_filter.eskf_runtime import ImuPositionEskf

METHODS=('legacy','eskf','eskf_fixed_bg')
FROZEN=ROOT/'analysis/bias_mechanism_20261111/dev_v1/frozen_selection.json'


def estimator(method,selection,prior=None):
    options=PROFILES[selection['legacy' if method=='legacy' else 'eskf']]
    e=load_legacy()(**options) if method=='legacy' else ImuPositionEskf(**options)
    if method=='eskf_fixed_bg':e.filter=FixedGyroBiasEskf(**options)
    if prior:
        ba=np.array(prior['calibrated_accelerometer_bias_mps2'])
        bg=np.array(prior['calibrated_gyro_bias_radps'])
        if method=='legacy':
            e.body_acceleration_bias=ba.copy()
        else:
            e.calibrated_accel_bias=ba.copy()
            e.calibrated_gyro_bias=bg.copy()
    return e


def run(data,method,selection,hidden=None,prior=None):
    est=estimator(method,selection,prior)
    imu,position=data['imu'],data['position']
    rows,rejections=[],{}
    entry_resets=0
    first_imu=True
    for kind,index in data['ordering']:
        if kind==1:
            row=position[index]
            if hidden and hidden[0]<=row[0]<hidden[1]:continue
            accepted,reason=est.add_position(row[0],row[2:5])
            if not accepted:rejections[reason]=rejections.get(reason,0)+1
            continue
        row=imu[index]
        if not (row[13] and row[14]):continue
        q=row[2:6] if row[12] else None
        rejected_before=est.rejected_position_count
        resets_before=est.reset_count
        state=(est.add_imu(row[0],q,row[6:9]) if method=='legacy' and q is not None
            else None if method=='legacy' else est.add_imu(row[0],q,row[6:9],row[9:12]))
        # Future-dated positions can be queued, then rejected inside add_imu.
        # Count those as well as direct add_position rejections.
        added=est.rejected_position_count-rejected_before
        if added:
            reason=getattr(est,'last_rejection','internal')
            rejections[reason]=rejections.get(reason,0)+added
        if first_imu and prior:
            entry_resets=est.reset_count-resets_before
        first_imu=False
        if state is not None:
            if not np.all(np.isfinite(state)):raise ValueError('nonfinite replay output')
            rows.append(np.r_[row[0],state[:6],q if method=='legacy' else state[6:10],
                np.full(3,np.nan) if method=='legacy' else state[13:16],
                np.full(3,np.nan) if method=='legacy' else state[10:13]])
    arr=np.array(rows).reshape((-1,17))
    assert sum(rejections.values())==est.rejected_position_count
    return arr,dict(mode=est.mode,outputs=len(arr),resets=est.reset_count-entry_resets,
        runtime_reset_counter_total=est.reset_count,warm_start_entry_resets=entry_resets,
        rejected_positions=est.rejected_position_count,
        calibration_restarts=getattr(est,'calibration_restarts',None),rejections=rejections,
        calibrated=bool(est.calibrated))


def sample(arr,times,max_bracket=.02):
    """Interpolate within neighboring IMU outputs only; no gap bridging."""
    out=np.full((len(times),3),np.nan)
    if not len(arr):return out
    high=np.searchsorted(arr[:,0],times,side='left')
    exact=(high<len(arr))
    exact[exact]=np.abs(arr[high[exact],0]-times[exact])<1.e-9
    out[exact]=arr[high[exact],1:4]
    mask=(high>0)&(high<len(arr))&~exact
    ids=np.where(mask)[0]
    valid=(arr[high[ids],0]-arr[high[ids]-1,0])<=max_bracket
    ids=ids[valid]
    right=high[ids];left=right-1
    alpha=(times[ids]-arr[left,0])/(arr[right,0]-arr[left,0])
    out[ids]=arr[left,1:4]+alpha[:,None]*(arr[right,1:4]-arr[left,1:4])
    return out


def static_summary(arrs,start=35.,stop=95.):
    common=None
    for arr in arrs.values():
        t=arr[(arr[:,0]>=start)&(arr[:,0]<=stop),0]
        common=t if common is None else np.intersect1d(common,t)
    assert len(common)>100
    result={}
    for method,arr in arrs.items():
        s=arr[np.searchsorted(arr[:,0],common)]
        centered=s[:,1:4]-s[:,1:4].mean(axis=0)
        q=s[:,7:11]
        _,vectors=np.linalg.eigh(q.T@q)
        meanq=vectors[:,-1]
        angular=np.array([np.linalg.norm(quaternion_difference(meanq,qi)) for qi in q])
        result[method]=dict(common_samples=len(s),
            horizontal_rms_about_own_mean_m=float(np.sqrt(np.mean(np.sum(centered[:,:2]**2,axis=1)))),
            vertical_std_m=float(centered[:,2].std()),
            velocity_rms_mps=float(np.sqrt(np.mean(np.sum(s[:,4:7]**2,axis=1)))),
            orientation_rms_about_own_mean_deg=float(np.sqrt(np.mean(angular**2))*180/np.pi))
    return result


def main():
    selection=json.loads(FROZEN.read_text())
    for name,digest in selection['source_sha256'].items():
        assert hashlib.sha256((ROOT/'src/gnss_filter'/name).read_bytes()).hexdigest()==digest
    static_meta=json.loads((HERE/'data/static_metadata.json').read_text())
    flight_meta=json.loads((HERE/'data/flight_metadata.json').read_text())
    flight_summary=json.loads((ROOT/'analysis/outdoor_square_20261026/eskf_flight_20261026T123440Z_5e7dc8/flight_summary.json').read_text())
    route=[flight_summary['legs'][0]['command_at_s'],flight_summary['legs'][-1]['interval_end_s']]
    prior=flight_meta['statuses'][0]['status']
    assert prior['mode']=='running' and prior['calibration_progress']==1.
    protocol=dict(selection=selection,selection_sha256=hashlib.sha256(FROZEN.read_bytes()).hexdigest(),
        data_sha256={name:hashlib.sha256((HERE/'data'/f'{name}.npz').read_bytes()).hexdigest() for name in ('static','flight')},
        static_score_s=[35.,95.],flight_route_s=route,
        windows={'static':[[50.,51.],[65.,67.]],'flight':[
            [route[0]+2.,route[0]+3.],
            [flight_summary['legs'][1]['command_at_s']+2.,flight_summary['legs'][1]['command_at_s']+4.]]},
        flight_initialization='Common recorded pre-bag calibrated accel/gyro biases, actual upstream attitude, first valid position, zero velocity; no pre-bag trajectory/state/covariance copied.',
        shared_flight_calibration={k:prior[k] for k in ('calibrated_accelerometer_bias_mps2','calibrated_gyro_bias_radps')},
        flight_first_status_receipt_s=flight_meta['statuses'][0]['receipt_s'],
        interpolation='linear between adjacent IMU outputs only; max bracket 0.02 s; no extrapolation',
        limitation='Held-out same-controller local positions are correlated prediction proxies; no independent true position, attitude or gyro-bias reference.')
    # Write the full scoring protocol before numerical replay.
    (HERE/'replay_protocol.json').write_text(json.dumps(protocol,indent=2),encoding='utf-8')
    result=dict(static={},flight={},held_out=[],limitations=protocol['limitation'])
    for name,meta in (('static',static_meta),('flight',flight_meta)):
        with np.load(HERE/'data'/f'{name}.npz') as file:data={k:file[k] for k in file.files}
        arrs={}
        for method in METHODS:
            arr,diag=run(data,method,selection,prior=prior if name=='flight' else None)
            arrs[method]=arr
            result[name][method]=diag
            np.savetxt(HERE/'traces'/f'{name}_{method}.csv',arr,delimiter=',',
                header='time_s,x,y,z,vx,vy,vz,qx,qy,qz,qw,bgx,bgy,bgz,bax,bay,baz',comments='')
        if name=='static':result['static_common_grid']=static_summary(arrs)
        if name=='flight':
            # Directly test whether the recording supports normal runtime
            # calibration. Do not shorten calibration to force an output.
            _,diag=run(data,'eskf',selection)
            result['flight_from_scratch_feasibility']=diag
            for method,arr in arrs.items():
                expected=data['imu'][(data['imu'][:,0]>=route[0])&(data['imu'][:,0]<route[1]),0]
                coverage=float(np.mean(np.isin(expected,arr[:,0])))
                result['flight'][method]['route_output_coverage']=coverage
        for start,stop in protocol['windows'][name]:
            for method in METHODS:
                arr,diag=run(data,method,selection,hidden=(start,stop),prior=prior if name=='flight' else None)
                p=data['position']
                reference=p[(p[:,0]>=start)&(p[:,0]<stop)]
                pred=sample(arr,reference[:,0])
                valid=np.all(np.isfinite(pred),axis=1)
                error=pred[valid]-reference[valid,2:5]
                result['held_out'].append(dict(dataset=name,method=method,start_s=start,end_s=stop,
                    reference_samples=len(reference),scored_samples=int(valid.sum()),coverage=float(valid.mean()),
                    horizontal_prediction_proxy_rmse_m=float(np.sqrt(np.mean(np.sum(error[:,:2]**2,axis=1)))) if len(error) else None,
                    vertical_prediction_proxy_rmse_m=float(np.sqrt(np.mean(error[:,2]**2))) if len(error) else None,
                    **diag))
    (HERE/'results/replay_metrics.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')
    write_csv(HERE/'results/held_out_metrics.csv',result['held_out'])
    print(json.dumps(result,indent=2))


if __name__=='__main__':main()
