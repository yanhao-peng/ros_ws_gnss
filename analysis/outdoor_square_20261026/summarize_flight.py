#!/usr/bin/env python3
"""Read recorded telemetry only; never connects to a flight controller."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
import rosbag


def summarize(folder):
    metadata = json.loads((folder/'experiment.json').read_text())
    bag_path = folder/'flight.bag'
    origin = np.array(metadata['origin_map_m'])
    targets = np.array(metadata['targets_map_m'])
    positions = {'raw': [], 'fused': []}
    controls, references, batteries, modes = [], [], [], []
    topic_counts = {}
    with rosbag.Bag(str(bag_path)) as bag:
        t0, t1 = bag.get_start_time(), bag.get_end_time()
        for topic, message, receipt in bag.read_messages():
            t = receipt.to_sec()-t0
            topic_counts[topic] = topic_counts.get(topic, 0)+1
            if topic in ('/odom_global_001', '/odom_global_eskf'):
                p = message.pose.pose.position
                key = 'raw' if topic.endswith('001') else 'fused'
                positions[key].append([t, p.x, p.y, p.z])
            elif topic == '/eskf_control/status':
                controls.append((t, json.loads(message.data)))
            elif topic == '/eskf_control/target':
                p = message.point
                point = np.array([p.x, p.y, p.z])
                if not references or np.linalg.norm(point-references[-1][1]) > 1e-5:
                    references.append((t, point))
            elif topic == '/battery_state':
                batteries.append([t, message.voltage])
            elif topic == '/fcu_bridge_001/fcu_base_mode':
                modes.append([t, message.data])
    assert metadata['outcome'] == 'landed_observed' and metadata['error'] is None
    assert metadata['recorder_exit_code'] == 0 and metadata['landing_voltage'] == 5.1
    assert targets.shape == (5, 3)
    assert len(references) == 5, 'recorded target changes must include hold and all four legs'
    np.testing.assert_allclose(np.array([p for _, p in references]), targets, atol=1e-5)
    fused = np.array(positions['fused'])
    raw = np.array(positions['raw'])
    assert not modes[-1][1] & 0x80, 'final recorded heartbeat must report motors stopped'
    assert abs(np.median(raw[-10:, 3])-origin[2]) < .15, 'final FCU height must be near ground'
    assert abs(np.median(fused[-10:, 3])-origin[2]) < .15, 'final ESKF height must be near ground'
    landing_time = next(t for t, c in controls if c['stage'] == 'landing')
    active_time = next(t for t, c in controls if c['stage'] == 'active')
    legs = []
    for index in range(1, 5):
        start = references[index][0]
        end = references[index+1][0] if index < 4 else landing_time
        samples = fused[(fused[:, 0] >= start) & (fused[:, 0] < end)]
        distance = np.linalg.norm(samples[:, 1:3]-targets[index, :2], axis=1)
        within = (distance <= .5) & (np.abs(samples[:, 3]-targets[index, 2]) <= .5)
        best, since, completed = 0., None, None
        for row, inside in zip(samples, within):
            if inside:
                if since is None:
                    since = row[0]
                dwell = row[0]-since
                best = max(best, dwell)
                if completed is None and dwell >= 2.:
                    completed = row[0]
            else:
                since = None
        assert best >= 2.0 and completed is not None, 'corner {} did not hold within tolerance'.format(index)
        nearest = int(np.argmin(distance))
        raw_samples = raw[(raw[:, 0] >= start) & (raw[:, 0] < end)]
        raw_min = np.linalg.norm(raw_samples[:, 1:3]-targets[index, :2], axis=1).min()
        legs.append(dict(leg=index, target_relative_xyz_m=(targets[index]-origin).tolist(),
                         command_at_s=float(start), interval_end_s=float(end),
                         arrival_dwell_completed_at_s=float(completed) if completed else None,
                         longest_continuous_dwell_s=float(best),
                         minimum_fused_horizontal_error_m=float(distance[nearest]),
                         minimum_fcu_horizontal_error_m=float(raw_min),
                         nearest_fused_position_relative_m=(samples[nearest, 1:]-origin).tolist()))
    route = fused[(fused[:, 0] >= references[1][0]) & (fused[:, 0] < landing_time)]
    raw_interp = np.column_stack([np.interp(route[:, 0], raw[:, 0], raw[:, axis])
                                  for axis in range(1, 4)])
    difference = route[:, 1:]-raw_interp
    summary = dict(
        flight_id=folder.name, method=metadata['method'],
        result='four_legs_observed_complete_and_landed',
        evidence_scope='FCU and ESKF telemetry; no independent surveyed position ground truth',
        bag_sha256=hashlib.sha256(bag_path.read_bytes()).hexdigest(),
        started_utc=metadata['started_utc'], finished_utc=metadata['finished_utc'],
        bag_duration_s=t1-t0, square_tracking_duration_s=landing_time-references[1][0],
        active_control_duration_s=landing_time-active_time,
        planned_square_side_m=5.0, requested_height_m=1.0,
        arrival_radius_m=.5, required_arrival_dwell_s=2.0,
        landing_voltage=metadata['landing_voltage'],
        acceleration_model_density=metadata['acceleration_model_density'],
        route_height_relative_range_m=[float(route[:, 3].min()-origin[2]),
                                       float(route[:, 3].max()-origin[2])],
        route_horizontal_extent_m=(route[:, 1:3].max(axis=0)-route[:, 1:3].min(axis=0)).tolist(),
        route_max_raw_fused_horizontal_difference_m=float(np.linalg.norm(difference[:, :2], axis=1).max()),
        route_max_raw_fused_vertical_difference_m=float(np.abs(difference[:, 2]).max()),
        recorded_voltage_range_v=[float(min(v for _, v in batteries)),
                                  float(max(v for _, v in batteries))],
        final_bag_base_mode=int(modes[-1][1]),
        landing_outcome=metadata['outcome'], recorder_exit_code=metadata['recorder_exit_code'],
        legs=legs, topic_counts=topic_counts)
    (folder/'flight_summary.json').write_text(json.dumps(summary, indent=2)+'\n')
    with (folder/'trajectory.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['t_s', 'eskf_x_relative_m', 'eskf_y_relative_m', 'eskf_z_relative_m',
                         'fcu_x_relative_m', 'fcu_y_relative_m', 'fcu_z_relative_m'])
        # Export at 10 Hz; leave the full-rate original data untouched in bag.
        for stamp in np.arange(max(raw[0, 0], fused[0, 0]), min(raw[-1, 0], fused[-1, 0]), .1):
            points = [np.array([np.interp(stamp, arr[:, 0], arr[:, axis])
                                for axis in range(1, 4)])-origin for arr in (fused, raw)]
            writer.writerow([stamp, *points[0], *points[1]])
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    summarize(parser.parse_args().folder)
