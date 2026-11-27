"""Extract immutable raw inputs, recorded parameters and preregistered windows."""
import hashlib
import inspect
import json
from pathlib import Path
import sys
import numpy as np

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
SOURCE=ROOT/'analysis/onsite_prepare_20261111'
sys.path.append(str(ROOT/'tmp/real_bag_deps'))
sys.path.insert(0,str(ROOT/'src/gnss_filter/scripts'))
from rosbags.highlevel import AnyReader
from ruamel.yaml import YAML
from run_simulation_suite import load_legacy
from gnss_filter.eskf import InertialEskf
from gnss_filter.eskf_runtime import ImuPositionEskf


def options(raw,allowed):
    result={k:v for k,v in raw.items() if k in allowed and k not in ('self','filter_options')}
    result['position_sigma']=[raw['position_sigma'],raw['position_sigma'],raw['vertical_position_sigma']]
    return result


def main():
    manifest=json.loads((SOURCE/'collection_manifest.json').read_text())
    protocol=dict(source='newly acquired 2026-11-11 complete recordings',methods=['legacy','eskf','eskf_fixed_bg'],
        initialization='Each method starts empty at the first raw input; unchanged 30 s calibration. No copied online state.',
        parameters='Recorded acquisition parameters, no selection based on these replay outcomes; ESKF model density 0.3.',
        windows='For each of four legs, start at command+2 s, hide position observations for 0.5,1,2 s; independent branch replay.',
        references='Held-out flight-controller local positions, not independent positioning truth.',
        aggregation='Average four leg-window RMSE values within each flight, then mean and sample SD across three flights.',
        recovery_s=2.,interpolation_max_bracket_s=.02,flights=[])
    for trial in manifest['trials']:
        full=SOURCE/trial['full_session_id'];flight=SOURCE/trial['flight_id']
        audit=json.loads((full/'finalization_audit.json').read_text())
        digest=hashlib.sha256((full/'telemetry.bag').read_bytes()).hexdigest()
        assert digest==audit['bag_sha256']
        params=YAML(typ='safe').load((full/'parameters.yaml').read_text())
        ek=options(params['imu_position_eskf'],set(inspect.signature(ImuPositionEskf).parameters)|set(inspect.signature(InertialEskf).parameters))
        kf=options(params['imu_position_ekf'],set(inspect.signature(load_legacy()).parameters))
        summary=json.loads((flight/'flight_summary.json').read_text())
        with AnyReader([flight/'flight.bag']) as reader:auto_start=reader.start_time
        imu,position,order,receipt=[],[],[],[]
        with AnyReader([full/'telemetry.bag']) as reader:
            origin=reader.start_time
            offset=(auto_start-origin)/1e9
            route=[offset+summary['legs'][0]['command_at_s'],offset+summary['legs'][-1]['interval_end_s']]
            conns=[c for c in reader.connections if c.topic in ('/imu_global_001','/odom_global_001')]
            for c,stamp,raw in reader.messages(connections=conns):
                t_receipt=(stamp-origin)/1e9
                if t_receipt>route[1]+3.:break
                msg=reader.deserialize(raw,c.msgtype)
                t=(msg.header.stamp.sec*10**9+msg.header.stamp.nanosec-origin)/1e9
                if c.topic=='/imu_global_001':
                    q,a,w=msg.orientation,msg.linear_acceleration,msg.angular_velocity
                    imu.append([t,q.x,q.y,q.z,q.w,a.x,a.y,a.z,w.x,w.y,w.z,
                        msg.orientation_covariance[0]>=0,msg.linear_acceleration_covariance[0]>=0,msg.angular_velocity_covariance[0]>=0])
                    order.append([0,len(imu)-1])
                else:
                    p=msg.pose.pose.position
                    position.append([t,p.x,p.y,p.z]);order.append([1,len(position)-1])
                receipt.append(t_receipt)
        imu,position,order,receipt=np.array(imu),np.array(position),np.array(order,dtype=int),np.array(receipt)
        assert np.all(np.isfinite(imu)) and np.all(np.isfinite(position))
        assert np.all(np.diff(imu[:,0])>0) and np.all(np.diff(position[:,0])>0)
        assert np.all(np.diff(receipt)>=0)
        windows=[]
        for leg in summary['legs']:
            for duration in (.5,1.,2.):
                start=offset+leg['command_at_s']+2.
                stop=start+duration
                assert stop<offset+leg['interval_end_s']
                refs=np.where((position[:,0]>=start)&(position[:,0]<stop))[0]
                assert len(refs)>0
                first=int(np.where((order[:,0]==1)&np.isin(order[:,1],refs))[0][0])
                end=int(np.searchsorted(receipt,stop+2.1,side='right'))
                windows.append(dict(id='leg%d_%gs'%(leg['leg'],duration),leg=leg['leg'],duration_s=duration,
                    start_s=start,end_s=stop,branch_index=first,stop_index=end,reference_samples=len(refs)))
        path=HERE/'data'/f"flight{trial['independent_flight_index']}.npz"
        np.savez_compressed(path,imu=imu,position=position,order=order,receipt=receipt)
        protocol['flights'].append(dict(index=trial['independent_flight_index'],flight_id=trial['flight_id'],
            full_session_id=trial['full_session_id'],source_bag_sha256=digest,data_file=path.name,
            extracted_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
            legacy_options=kf,eskf_options=ek,route_s=route,static_s=[offset-45.,offset],
            origin_map_m=json.loads((flight/'experiment.json').read_text())['origin_map_m'],windows=windows))
        print('Extracted flight',trial['independent_flight_index'],flush=True)
    sources=[ROOT/'src/gnss_filter/scripts/imu_position_ekf_node.py',ROOT/'src/gnss_filter/src/gnss_filter/eskf.py',
             ROOT/'src/gnss_filter/src/gnss_filter/eskf_runtime.py',ROOT/'src/gnss_filter/scripts/run_bias_mechanism_experiment.py']
    protocol['estimator_source_sha256']={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}
    (HERE/'protocol.json').write_text(json.dumps(protocol,indent=2),encoding='utf-8')
    print('Protocol frozen before numerical comparison.',flush=True)


if __name__=='__main__':main()
