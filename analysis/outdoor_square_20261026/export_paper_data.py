#!/usr/bin/env python3
"""Export a completed recording; no ROS node, network publisher or actuation."""
import csv
import json
from pathlib import Path
import sys

import rosbag


def export(folder):
    destination = folder/'paper_source_data'
    destination.mkdir(exist_ok=True)
    rows = {name: [] for name in ('eskf', 'fcu', 'battery', 'control', 'mode')}
    with rosbag.Bag(str(folder/'flight.bag')) as bag:
        t0 = bag.get_start_time()
        for topic, message, receipt in bag.read_messages():
            t = receipt.to_sec()-t0
            if topic in ('/odom_global_001', '/odom_global_eskf'):
                p = message.pose.pose.position
                rows['fcu' if topic.endswith('001') else 'eskf'].append([t, p.x, p.y, p.z])
            elif topic == '/battery_state':
                rows['battery'].append([t, message.voltage])
            elif topic == '/eskf_control/status':
                c = json.loads(message.data)
                rows['control'].append([t, c['stage'], c['reason'], c['target_commands']])
            elif topic == '/fcu_bridge_001/fcu_base_mode':
                rows['mode'].append([t, message.data])
    for name, data in rows.items():
        with (destination/(name+'.csv')).open('w', newline='') as stream:
            writer = csv.writer(stream)
            columns = (['t_s', 'x_map_m', 'y_map_m', 'z_map_m'] if name in ('eskf', 'fcu')
                       else ['t_s', 'voltage_v'] if name == 'battery'
                       else ['t_s', 'stage', 'reason', 'target_commands'] if name == 'control'
                       else ['t_s', 'base_mode'])
            writer.writerow(columns)
            writer.writerows(data)
    for name in ('experiment.json', 'flight_summary.json'):
        (destination/name).write_text((folder/name).read_text(), encoding='utf-8')
    print(json.dumps({name: len(data) for name, data in rows.items()}))


if __name__ == '__main__':
    export(Path(sys.argv[1]))
