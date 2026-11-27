"""Read-only ROS1 bag extraction and upstream attitude / static-rate audit."""
import hashlib
import json
from pathlib import Path
import sys
import numpy as np

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
sys.path.append(str(ROOT/'tmp/real_bag_deps'))
sys.path.insert(0,str(ROOT/'src/gnss_filter/src'))
from rosbags.highlevel import AnyReader
from gnss_filter.eskf import quaternion_difference, quaternion_exp, quaternion_product

BAGS={'static':ROOT/'test_data/eskf_static_20261022.bag',
      'flight':ROOT/'analysis/outdoor_square_20261026/eskf_flight_20261026T123440Z_5e7dc8/flight.bag'}
EXPECTED={'static':'740f036df9798cf883058453ec11a5ddff9d0b3ef02ff9a580849a5ffb531b0f',
          'flight':'40a0b7ae7b53e8356c1068093966f2ee5afe2699128757205e7b00c09dcd9cac'}


def header_time(msg,origin):
    return (msg.header.stamp.sec*10**9+msg.header.stamp.nanosec-origin)/1e9


def timing(times):
    d=np.diff(times)
    return dict(count=len(times),first_s=float(times[0]),last_s=float(times[-1]),
        average_hz=float((len(times)-1)/(times[-1]-times[0])),
        nonincreasing=int(np.sum(d<=0)),max_gap_s=float(d.max()),median_gap_s=float(np.median(d)))


def orientation_comparison(imu,position):
    # The most recent pose by header stamp; no interpolation across the held
    # upstream orientation updates. Equality identifies shared information,
    # not independent correctness or the exact MAVLink message ID.
    indices=np.searchsorted(position[:,0],imu[:,0],side='right')-1
    mask=(indices>=0)&(imu[:,12]>0)
    errors=[]
    for i,j in zip(np.where(mask)[0],indices[mask]):
        errors.append(np.linalg.norm(quaternion_difference(position[j,5:9],imu[i,2:6])))
    errors=np.array(errors)
    q=imu[:,2:6]
    changes=np.linalg.norm(np.diff(q,axis=0),axis=1)>1.e-8
    return dict(compared_samples=len(errors),median_angle_deg=float(np.median(errors)*180/np.pi),
        p95_angle_deg=float(np.quantile(errors,.95)*180/np.pi),
        fraction_angle_below_0p001_deg=float(np.mean(errors<np.deg2rad(.001))),
        consecutive_quaternion_change_fraction=float(changes.mean()),
        observed_change_rate_hz=float(changes.sum()/(imu[-1,0]-imu[0,0])))


def audit_static(imu):
    rows=[]
    for start,end in ((0.,30.),(35.,55.),(55.,75.),(75.,95.)):
        s=imu[(imu[:,0]>=start)&(imu[:,0]<end)]
        rows.append(dict(start_s=start,end_s=end,samples=len(s),
            gyro_mean_radps=s[:,9:12].mean(axis=0).tolist(),
            gyro_std_radps=s[:,9:12].std(axis=0,ddof=1).tolist(),
            accel_norm_mean_mps2=float(np.linalg.norm(s[:,6:9],axis=1).mean())))
    means=np.array([r['gyro_mean_radps'] for r in rows])
    drift=means[-1]-means[0]
    # Independent gyro-only integration after calibrating on 0–30 s.
    subset=imu[(imu[:,0]>=35.)&(imu[:,0]<=95.)]
    q=subset[0,2:6].copy()
    baseline=means[0]
    errors=[]
    for previous,current in zip(subset[:-1],subset[1:]):
        q=quaternion_product(q,quaternion_exp((current[9:12]-baseline)*(current[0]-previous[0])))
        q/=np.linalg.norm(q)
        errors.append(np.linalg.norm(quaternion_difference(current[2:6],q)))
    result=dict(windows=rows,last_minus_calibration_mean_radps=drift.tolist(),
        mean_change_norm_radps=float(np.linalg.norm(drift)),
        gyro_integrated_vs_upstream_final_deg=float(errors[-1]*180/np.pi),
        gyro_integrated_vs_upstream_rms_deg=float(np.sqrt(np.mean(np.square(errors)))*180/np.pi),
        interpretation='Static measured-rate means are bias proxies; no independent attitude/bias truth. Integration disagreement is not attitude error truth.')
    return result


def main():
    report={}
    for name,path in BAGS.items():
        digest=hashlib.sha256(path.read_bytes()).hexdigest()
        assert digest==EXPECTED[name], 'original bag hash changed'
        imu,position,online,statuses,controls=[],[],[],[],[]
        with AnyReader([path]) as reader:
            origin=reader.start_time
            topics={'/imu_global_001','/odom_global_001','/odom_global_eskf',
                    '/imu_position_eskf/status','/eskf_control/status'}
            connections=[c for c in reader.connections if c.topic in topics]
            ordering=[]
            for c,receipt,raw in reader.messages(connections=connections):
                msg=reader.deserialize(raw,c.msgtype)
                t=(receipt-origin)/1e9
                if c.topic=='/imu_global_001':
                    q,a,w=msg.orientation,msg.linear_acceleration,msg.angular_velocity
                    imu.append([header_time(msg,origin),t,q.x,q.y,q.z,q.w,a.x,a.y,a.z,w.x,w.y,w.z,
                        msg.orientation_covariance[0]>=0,msg.linear_acceleration_covariance[0]>=0,msg.angular_velocity_covariance[0]>=0])
                    ordering.append([0,len(imu)-1])
                elif c.topic in ('/odom_global_001','/odom_global_eskf'):
                    p,q=msg.pose.pose.position,msg.pose.pose.orientation
                    rows=position if c.topic=='/odom_global_001' else online
                    rows.append([header_time(msg,origin),t,p.x,p.y,p.z,q.x,q.y,q.z,q.w])
                    if c.topic=='/odom_global_001':ordering.append([1,len(position)-1])
                elif c.topic=='/imu_position_eskf/status':
                    statuses.append(dict(receipt_s=t,status=json.loads(msg.data)))
                else:
                    controls.append(dict(receipt_s=t,status=json.loads(msg.data)))
            counts={c.topic:c.msgcount for c in reader.connections}
            duration=(reader.end_time-reader.start_time)/1e9
        imu,position,online=np.array(imu),np.array(position),np.array(online)
        assert np.all(np.isfinite(imu)) and np.all(np.isfinite(position))
        assert np.all(np.diff(imu[:,0])>0) and np.all(np.diff(position[:,0])>0)
        np.savez_compressed(HERE/'data'/f'{name}.npz',imu=imu,position=position,online=online,ordering=np.array(ordering,dtype=int))
        metadata=dict(path=str(path),sha256=digest,bag_origin_ns=origin,bag_duration_s=duration,
            topic_counts=counts,statuses=statuses,controls=controls,
            imu_columns=['header_s','receipt_s','qx','qy','qz','qw','ax','ay','az','wx','wy','wz','q_valid','a_valid','w_valid'],
            pose_columns=['header_s','receipt_s','x','y','z','qx','qy','qz','qw'])
        (HERE/'data'/f'{name}_metadata.json').write_text(json.dumps(metadata,indent=2),encoding='utf-8')
        audit=dict(sha256=digest,bag_duration_s=duration,imu_timing=timing(imu[:,0]),position_timing=timing(position[:,0]),
            max_imu_receipt_minus_header_s=float(np.max(imu[:,1]-imu[:,0])),
            orientation_valid_fraction=float(imu[:,12].mean()),quaternion_norm_range=[float(x) for x in (np.linalg.norm(imu[:,2:6],axis=1).min(),np.linalg.norm(imu[:,2:6],axis=1).max())],
            imu_vs_pose_attitude=orientation_comparison(imu,position),
            initial_online_status=statuses[0],last_online_status=statuses[-1])
        if name=='static':audit['static_rate_audit']=audit_static(imu)
        report[name]=audit
    (HERE/'sensor_audit.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(json.dumps({k:{'duration_s':v['bag_duration_s'],'imu_timing':v['imu_timing'],
        'imu_vs_pose_attitude':v['imu_vs_pose_attitude'],
        **({'static_rate_audit':v['static_rate_audit']} if k=='static' else {})} for k,v in report.items()},indent=2))


if __name__=='__main__':main()
