"""Apply the existing held-out replay protocol to the new B-feedback recording."""

import csv
import hashlib
import inspect
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
WORKSPACE = HERE.parents[1]
PRIOR = HERE.parent/'new_flight_comparison_20261111'
sys.path.insert(0, str(PRIOR))
sys.path.append(str(HERE.parent/'abc_preparation_20261112/_bag_deps'))

import run_comparison as comparison
from extract_inputs import options
from rosbags.highlevel import AnyReader
from ruamel.yaml import YAML
from score_square import event_time, rows, xyz


def extract(bag, command_times, scoring_end):
    imu, positions, order, receipt = [], [], [], []
    with AnyReader([bag]) as reader:
        base = reader.start_time
        channels = [item for item in reader.connections if item.topic in ('/imu_global_001','/odom_global_001')]
        for channel, stamp, raw in reader.messages(connections=channels):
            if stamp/1e9 > scoring_end+3:
                break
            message = reader.deserialize(raw, channel.msgtype)
            header = message.header.stamp
            t = (header.sec*10**9+header.nanosec-base)/1e9
            if channel.topic == '/imu_global_001':
                q, a, w = message.orientation, message.linear_acceleration, message.angular_velocity
                order.append((0,len(imu)))
                imu.append((t,q.x,q.y,q.z,q.w,a.x,a.y,a.z,w.x,w.y,w.z,
                            message.orientation_covariance[0]>=0,
                            message.linear_acceleration_covariance[0]>=0,
                            message.angular_velocity_covariance[0]>=0))
            else:
                p = message.pose.pose.position
                order.append((1,len(positions)))
                positions.append((t,p.x,p.y,p.z))
            receipt.append((stamp-base)/1e9)
    data = dict(imu=np.array(imu),position=np.array(positions),order=np.array(order,dtype=int),receipt=np.array(receipt))
    for name in ('imu','position'):
        if not np.all(np.isfinite(data[name])) or not np.all(np.diff(data[name][:,0])>0):
            raise ValueError(f'Nonfinite or non-monotonic {name} stamps')
    commands = np.array(command_times+[scoring_end])-base/1e9
    windows = []
    for leg, (start, finish) in enumerate(zip(commands,commands[1:]),1):
        for duration in (.5,1.,2.):
            left, right = start+2,start+2+duration
            if right >= finish:
                raise ValueError(f'Leg {leg} too short for the existing held-out protocol')
            p = data['position'][:,0]
            withheld = np.flatnonzero((p>=left)&(p<right))
            first = np.flatnonzero((data['order'][:,0]==1)&np.isin(data['order'][:,1],withheld))[0]
            windows.append(dict(id=f'leg{leg}_{duration:g}s',leg=leg,duration_s=duration,
                 start_s=float(left),end_s=float(right),branch_index=int(first),
                 stop_index=int(np.searchsorted(data['receipt'],right+2.1,side='right')),
                 reference_samples=len(withheld)))
    return data, windows, commands, base/1e9


def main():
    backup = HERE/'B_v8_verified'
    full, = backup.glob('paper_square_round_*')
    flight, = backup.glob('paper_flight_B_*')
    log = (full/'trial_B/route.log').read_text()
    start = event_time(log,'Takeoff height observed')
    end = event_time(log,'Four legs observed complete')
    started = event_time(log,'Square origin')
    targets = json.loads((flight/'experiment.json').read_text())['targets_map_m']
    commands = []
    for row in rows(HERE/'B_v8_plot_csv/reference_target.csv'):
        t = float(row['bag_time_s'])
        if start<=t<=end and len(commands)<4 and np.linalg.norm(np.array(xyz(row))-targets[len(commands)+1])<1e-5:
            commands.append(t)
    if len(commands)!=4:
        raise ValueError('Missing complete four-leg reference')
    params = YAML(typ='safe').load((full/'trial_B/parameters.yaml').read_text())
    legacy = options(params['paper_comparison_legacy_filter'],set(inspect.signature(comparison.load_legacy()).parameters))
    eskf = options(params['imu_position_eskf'],set(inspect.signature(comparison.ImuPositionEskf).parameters)|
                   set(inspect.signature(comparison.InertialEskf).parameters))
    data, windows, route, base = extract(full/'telemetry.bag', commands, end)
    if started-base < 45:
        raise ValueError('Less than 45 seconds of data before route initialization')

    # Redirect the existing evaluator to a separate output tree, preserving earlier results.
    output = HERE/'B_v8_held_out_replay'
    output.mkdir(exist_ok=False)
    for name in ('data','traces','runs'):
        (output/name).mkdir()
    data_path = output/'data/flight1.npz'
    np.savez_compressed(data_path, **data)
    spec = dict(index=1, flight_id=flight.name, data_file=data_path.name,
                extracted_sha256=hashlib.sha256(data_path.read_bytes()).hexdigest(),
                legacy_options=legacy, eskf_options=eskf, route_s=[float(route[0]),float(route[-1])],
                static_s=[started-base-45,started-base], windows=windows)
    (output/'protocol.json').write_text(json.dumps(dict(flight=spec,source_group='B',independent_flights=1,
        source_bag_sha256=hashlib.sha256((full/'telemetry.bag').read_bytes()).hexdigest(),
        evaluator_sha256=hashlib.sha256((PRIOR/'run_comparison.py').read_bytes()).hexdigest(),
        purpose='Additional replay on a new KF-controlled recording with its frozen field parameters',
        reference='Withheld onboard FCU position; tracking was not changed by offline methods'),indent=2))
    comparison.HERE = output
    result = comparison.run_flight(spec)
    summary = []
    for duration in (.5,1.,2.):
        for method in ('legacy','eskf_fixed_bg','eskf'):
            scored = [row for row in result['windows'] if row['period']=='held_out' and
                      row['duration_s']==duration and row['method']==method]
            record = dict(duration_s=duration,method=method,independent_flights=1,leg_windows=len(scored),
                          minimum_common_coverage=min(row['common_coverage'] for row in scored))
            for metric in comparison.METRICS:
                record[metric] = float(np.mean([row[metric] for row in scored])) if all(row[metric] is not None for row in scored) else None
            summary.append(record)
    with (output/'held_out_summary.csv').open('w',newline='') as file:
        writer = csv.DictWriter(file,fieldnames=list(summary[0]));writer.writeheader();writer.writerows(summary)
    print(json.dumps(summary,indent=2))


if __name__ == '__main__':
    main()
