#!/usr/bin/env python3
"""Reproduce figures and descriptive errors from an archived completed flight."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.transforms import ScaledTranslation

from audit_panel_alignment import require_matplotlib_panel_alignment

COLORS = ['#286CB0', '#008C95', '#9061A8', '#C78227']
BLUE, GREY, RED, GREEN = '#286CB0', '#989EA5', '#B54B49', '#537E52'
mpl.rcParams.update({
    'font.family': 'sans-serif', 'font.sans-serif': ['Arial', 'DejaVu Sans'],
    'font.size': 7.5, 'axes.titlesize': 8.5, 'axes.labelsize': 7.5,
    'xtick.labelsize': 7, 'ytick.labelsize': 7, 'legend.fontsize': 7,
    'axes.spines.top': False, 'axes.spines.right': False,
    'axes.linewidth': .65, 'xtick.major.width': .6, 'ytick.major.width': .6,
    'xtick.major.size': 2.5, 'ytick.major.size': 2.5,
    'svg.fonttype': 'none', 'pdf.fonttype': 42, 'legend.frameon': False,
    'lines.solid_capstyle': 'round', 'savefig.facecolor': 'white',
})


def dump_csv(path, header, rows):
    with path.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.writer(stream)
        writer.writerow(header)
        writer.writerows(rows)


def extract(folder, out):
    # Reading the backup is independent of the aircraft and WiFi.
    try:
        from rosbags.highlevel import AnyReader
    except ImportError:
        sys.path.append(str(Path.home()/'.cache/codex-figure-deps'))
        from rosbags.highlevel import AnyReader
    metadata = json.loads((folder/'experiment.json').read_text())
    summary = json.loads((folder/'flight_summary.json').read_text())
    bag = folder/'flight.bag'
    assert hashlib.sha256(bag.read_bytes()).hexdigest() == summary['bag_sha256']
    origin = np.array(metadata['origin_map_m'])
    data = {k: [] for k in ('eskf', 'fcu', 'battery', 'control', 'mode')}
    mapping = {'/odom_global_001': 'fcu', '/odom_global_eskf': 'eskf',
               '/battery_state': 'battery', '/eskf_control/status': 'control',
               '/fcu_bridge_001/fcu_base_mode': 'mode'}
    with AnyReader([bag]) as reader:
        connections = [c for c in reader.connections if c.topic in mapping]
        for connection, stamp, raw in reader.messages(connections=connections):
            message = reader.deserialize(raw, connection.msgtype)
            t = (stamp-reader.start_time)/1e9
            kind = mapping[connection.topic]
            if kind in ('eskf', 'fcu'):
                p = message.pose.pose.position
                xyz = np.array([p.x, p.y, p.z])-origin
                data[kind].append([t, *xyz])
            elif kind == 'battery':
                data[kind].append([t, message.voltage])
            elif kind == 'mode':
                data[kind].append([t, message.data])
            else:
                status = json.loads(message.data)
                data[kind].append([t, status['stage'], status['reason']])
    for kind in ('eskf', 'fcu', 'battery', 'mode'):
        data[kind] = np.array(data[kind], dtype=float)
        assert np.all(np.isfinite(data[kind]))
        assert np.all(np.diff(data[kind][:, 0]) > 0), 'timestamps must be strictly increasing'
    source = out/'source_data'
    source.mkdir(exist_ok=True)
    for kind, rows in data.items():
        header = (['t_recording_s', 'x_relative_m', 'y_relative_m', 'z_relative_m']
                  if kind in ('eskf', 'fcu') else ['t_recording_s', 'voltage_v']
                  if kind == 'battery' else ['t_recording_s', 'base_mode']
                  if kind == 'mode' else ['t_recording_s', 'stage', 'reason'])
        dump_csv(source/(kind+'.csv'), header, rows)
    (source/'experiment.json').write_text(json.dumps(metadata, indent=2)+'\n')
    (source/'flight_summary.json').write_text(json.dumps(summary, indent=2)+'\n')
    manifest = {path.name: hashlib.sha256(path.read_bytes()).hexdigest()
                for path in source.iterdir() if path.suffix in ('.csv', '.json') and path.name != 'manifest.json'}
    (source/'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
    return data, metadata, summary


def load_export(out):
    source = out/'source_data'
    manifest = json.loads((source/'manifest.json').read_text())
    for name, digest in manifest.items():
        assert hashlib.sha256((source/name).read_bytes()).hexdigest() == digest
    data = {}
    for name in ('eskf', 'fcu', 'battery', 'mode'):
        data[name] = np.loadtxt(source/(name+'.csv'), delimiter=',', skiprows=1)
        assert np.all(np.isfinite(data[name])) and np.all(np.diff(data[name][:, 0]) > 0)
    with (source/'control.csv').open(encoding='utf-8', newline='') as stream:
        data['control'] = list(csv.reader(stream))[1:]
    metadata = json.loads((source/'experiment.json').read_text())
    summary = json.loads((source/'flight_summary.json').read_text())
    return data, metadata, summary


def weights(times, start, end):
    assert len(times) >= 2 and np.all(np.diff(times) > 0)
    edges = np.r_[start, (times[1:]+times[:-1])/2, end]
    result = np.diff(edges)
    assert np.all(result > 0) and abs(result.sum()-(end-start)) < 1e-8
    return result


def describe(values, weight):
    return dict(mean=float(np.average(values, weights=weight)),
                mae=float(np.average(abs(values), weights=weight)),
                rmse=float(np.sqrt(np.average(values**2, weights=weight))),
                max_abs=float(abs(values).max()))


def errors(data, summary, out):
    waypoints = np.array([[0., 0.], [5., 0.], [5., 5.], [0., 5.], [0., 0.]])
    result, error_rows = {}, []
    for source in ('eskf', 'fcu'):
        rows, per_leg = [], []
        for i, leg in enumerate(summary['legs']):
            start, end = leg['command_at_s'], leg['interval_end_s']
            values = data[source]
            selected = values[(values[:, 0] >= start) & (values[:, 0] < end)]
            direction = waypoints[i+1]-waypoints[i]
            progress = np.clip(((selected[:, 1:3]-waypoints[i]) @ direction)/25., 0., 1.)
            closest = waypoints[i]+progress[:, None]*direction
            horizontal = np.linalg.norm(selected[:, 1:3]-closest, axis=1)
            height = selected[:, 3]-1.
            w = weights(selected[:, 0], start, end)
            leg_rows = np.column_stack([selected[:, 0], np.full(len(selected), i+1),
                                       horizontal, height, w])
            rows.append(leg_rows)
            per_leg.append(dict(leg=i+1, sample_count=len(selected),
                                horizontal_path_error_m=describe(horizontal, w),
                                altitude_error_m=describe(height, w)))
        rows = np.concatenate(rows)
        result[source] = dict(sample_count=len(rows), per_leg=per_leg,
                              horizontal_path_error_m=describe(rows[:, 2], rows[:, 4]),
                              altitude_error_m=describe(rows[:, 3], rows[:, 4]),
                              spatial_path_rmse_m=float(np.sqrt(np.average(
                                  rows[:, 2]**2+rows[:, 3]**2, weights=rows[:, 4]))))
        if source == 'eskf':
            error_rows = rows
            dump_csv(out/'source_data'/'route_errors.csv',
                     ['t_recording_s', 'leg', 'horizontal_segment_distance_m',
                      'altitude_error_m', 'time_weight_s'], rows)
    end = summary['legs'][-1]['interval_end_s']
    home = data['eskf'][(data['eskf'][:, 0] >= end-2.) & (data['eskf'][:, 0] < end)]
    w = weights(home[:, 0], end-2., end)
    mean_position = np.average(home[:, 1:4], axis=0, weights=w)
    result['home_hold_last_2_s'] = dict(mean_relative_position_m=mean_position.tolist(),
        horizontal_distance_of_mean_m=float(np.linalg.norm(mean_position[:2])),
        mean_horizontal_distance_m=float(np.average(np.linalg.norm(home[:, 1:3], axis=1), weights=w)))
    result.update(units='m except where explicitly labelled', independent_flights=1,
        definitions={'horizontal_path_error': 'Euclidean XY distance to the finite active reference segment; no time-parametrized reference is available',
                     'altitude_error': 'ESKF relative height minus 1.0 m during the four-leg interval',
                     'aggregation': 'Time-weighted mean, MAE and RMSE over all full-rate samples; maximum is observed sample maximum',
                     'absolute_localization_accuracy': 'Not identifiable without independent ground truth'},
        interval_s=[summary['legs'][0]['command_at_s'], end],
        source_counts={k: len(v) for k, v in data.items()},
        excluded_from_route_metrics='Initialization, climb, and descent; included in the main full-flight figure',
        source_bag_sha256=summary['bag_sha256'])
    (out/'error_metrics.json').write_text(json.dumps(result, indent=2)+'\n')
    return result, error_rows


def panel(ax, label, title):
    transform = ax.transAxes + ScaledTranslation(-17/72, 10/72, ax.figure.dpi_scale_trans)
    if ax.name == '3d':
        ax.text2D(0, 1, label, transform=transform, fontweight='bold', fontsize=10)
    else:
        ax.text(0, 1, label, transform=transform, fontweight='bold', fontsize=10)
    ax.set_title(title, loc='left', pad=10)


def save(fig, out, name):
    fig.canvas.draw()
    require_matplotlib_panel_alignment(fig, json_out=out/(name+'.alignment.json'),
        overlay_svg=out/(name+'.alignment.svg'), tolerance_pt=1.5,
        gutter_tolerance_pt=1.5, require_panel_labels=True, strict=True)
    fig.savefig(out/(name+'.pdf'))
    fig.savefig(out/(name+'.svg'))
    fig.savefig(out/(name+'.png'), dpi=300)
    fig.savefig(out/(name+'.tiff'), dpi=600, pil_kwargs={'compression': 'tiff_lzw'})
    plt.close(fig)


def main_figure(data, metadata, summary, out):
    # Geometry yields square upper plot areas and matched lower plot widths.
    width_mm = 180.
    height_mm = (width_mm*.825/2.4)/(.78/2.43*(8/7))
    fig = plt.figure(figsize=(width_mm/25.4, height_mm/25.4))
    grid = fig.add_gridspec(2, 2, left=.115, right=.94, bottom=.12, top=.90,
                            wspace=.4, hspace=.43, height_ratios=[4/3, 1])
    a = fig.add_subplot(grid[0, 0])
    b = fig.add_subplot(grid[0, 1], projection='3d')
    b.patch.set_visible(False)
    c = fig.add_subplot(grid[1, 0])
    d = fig.add_subplot(grid[1, 1])
    for ax, label, title in zip([a, b, c, d], 'abcd',
            ['Planar trajectory', 'Complete flight in 3D', 'Altitude regulation', 'Battery voltage']):
        panel(ax, label, title)
    xyz = data['eskf']
    start = summary['legs'][0]['command_at_s']
    end = summary['legs'][-1]['interval_end_s']
    square = np.array([[0, 0, 1], [5, 0, 1], [5, 5, 1], [0, 5, 1], [0, 0, 1]])
    a.plot(square[:, 0], square[:, 1], '--', color=GREEN, lw=1.15, zorder=1)
    b.plot(square[:, 0], square[:, 1], square[:, 2], '--', color=GREEN, lw=1.1)
    for ax in (a, b):
        for index, leg in enumerate(summary['legs']):
            segment = xyz[(xyz[:, 0] >= leg['command_at_s']) &
                          (xyz[:, 0] <= leg['interval_end_s'])]
            coords = [segment[:, 1], segment[:, 2]] + ([segment[:, 3]] if ax is b else [])
            ax.plot(*coords, color=COLORS[index], lw=1.2)
        for mask, color in ((xyz[:, 0] < start, GREY), (xyz[:, 0] >= end, RED)):
            segment = xyz[mask]
            coords = [segment[:, 1], segment[:, 2]] + ([segment[:, 3]] if ax is b else [])
            ax.plot(*coords, color=color, lw=1.)
    a.scatter(square[:4, 0], square[:4, 1], s=10, facecolors='white', edgecolors=GREEN, linewidths=.8, zorder=5)
    a.scatter(0, 0, marker='o', s=20, facecolors='white', edgecolors='#353535', zorder=6)
    a.scatter(xyz[-1, 1], xyz[-1, 2], marker='^', s=21, c=RED, zorder=7)
    b.scatter(0, 0, 0, marker='o', s=18, facecolors='white', edgecolors='#353535', depthshade=False)
    b.scatter(*xyz[-1, 1:4], marker='^', s=22, c=RED, depthshade=False)
    for x, y, label, dx, dy in [(0, 0, 'Home', 2, -13), (5, 0, 'WP1', -15, -13),
                               (5, 5, 'WP2', -15, 7), (0, 5, 'WP3', 2, 7)]:
        a.annotate(label, (x, y), xytext=(dx, dy), textcoords='offset points', fontsize=7)
    for x, y, text, color, angle in [(2.5, .47, 'Leg 1', COLORS[0], 0),
            (4.5, 2.5, 'Leg 2', COLORS[1], 90), (2.5, 4.5, 'Leg 3', COLORS[2], 0),
            (.5, 2.5, 'Leg 4', COLORS[3], 90)]:
        a.text(x, y, text, color=color, rotation=angle, rotation_mode='anchor',
               ha='center', va='center', fontsize=7.5)
    a.legend(handles=[Line2D([], [], ls='--', color=GREEN, label='Reference: 5 m square'),
                      Line2D([], [], marker='o', ls='none', mfc='white', color='#353535', label='Takeoff origin'),
                      Line2D([], [], marker='^', ls='none', color=RED, label='Final ground estimate')],
             loc='center', handlelength=2.1, labelspacing=.5)
    a.set(xlim=(-.6, 5.6), ylim=(-.6, 5.6), xticks=range(6), yticks=range(6),
          xlabel='x (m)', ylabel='y (m)')
    a.set_aspect('equal', adjustable='box')
    a.grid(False)
    b.set(xlim=(-.4, 5.4), ylim=(-.4, 5.4), zlim=(min(-.08, float(xyz[:, 3].min())-.03), 1.18),
          xticks=[0, 2.5, 5], yticks=[0, 2.5, 5], zticks=[0, .5, 1.],
          xlabel='x (m)', ylabel='y (m)', zlabel='Height (m)')
    b.set_box_aspect((1, 1, .70), zoom=.89)
    b.view_init(elev=25, azim=-56)
    b.tick_params(pad=0, labelsize=7)
    b.xaxis.labelpad = b.yaxis.labelpad = 1
    b.zaxis.labelpad = 2
    for axis in (b.xaxis, b.yaxis, b.zaxis):
        axis.pane.set_visible(False)
        axis._axinfo['grid'].update(color='#E4E6E8', linewidth=.45)
    raw = data['fcu']
    c.axvspan(start, end, color='#F1F6F9', zorder=0)
    c.plot(raw[:, 0], raw[:, 3], color=GREY, lw=.75, label='FCU estimate', zorder=2)
    c.plot(xyz[:, 0], xyz[:, 3], color=BLUE, lw=1., label='ESKF estimate', zorder=3)
    c.axhline(1., ls='--', lw=.85, color=GREEN, label='Target: 1 m')
    c.set(xlim=(0, 50), ylim=(-.15, 1.45), xticks=range(0, 51, 10),
          yticks=[0, .5, 1.], xlabel='Time since recording started (s)', ylabel='Relative height (m)')
    c.text((start+end)/2, 1.30, 'Square route', ha='center', fontsize=7, color='#536879')
    c.legend(loc='center', bbox_to_anchor=(.5, .36), ncol=1,
             frameon=False, handlelength=1.8, borderaxespad=0., fontsize=7)
    voltage = data['battery']
    d.step(voltage[:, 0], voltage[:, 1], where='post', color=RED, lw=1.15, label='Recorded voltage')
    d.axhline(metadata['landing_voltage'], color='#686D74', ls='--', lw=.9)
    d.set(xlim=(0, 50), ylim=(4.9, 8.6), xticks=range(0, 51, 10),
          yticks=[5.1, 6, 7, 8], xlabel='Time since recording started (s)', ylabel='Voltage (V)')
    d.text(2., 5.35, 'Landing threshold: 5.1 V', color='#686D74', fontsize=7)
    d.text(25., 8.17, 'Minimum: {:.2f} V'.format(voltage[:, 1].min()), ha='center', fontsize=7, color=RED)
    for ax in (c, d):
        ax.grid(axis='y', color='#E5E7E9', lw=.5)
    save(fig, out, 'flight_overview')


def error_figure(rows, metrics, summary, out):
    fig, axes = plt.subplots(2, 1, figsize=(180/25.4, 100/25.4), sharex=True)
    fig.subplots_adjust(left=.115, right=.975, top=.87, bottom=.15, hspace=.62)
    t = rows[:, 0]-rows[0, 0]
    for ax, label, title in zip(axes, 'ab', ['Horizontal distance to active segment', 'Altitude error relative to 1 m']):
        panel(ax, label, title)
        ax.grid(axis='y', lw=.5, color='#E5E7E9')
        for leg in summary['legs'][1:]:
            ax.axvline(leg['command_at_s']-summary['legs'][0]['command_at_s'], color='#D8DDE1', ls=':', lw=.7)
        ax.set_xlim(0, 32.)
    axes[0].plot(t, rows[:, 2]*100, color=BLUE, lw=1.)
    axes[1].plot(t, rows[:, 3]*100, color=BLUE, lw=1.)
    axes[1].axhline(0, color='#777777', ls='--', lw=.75)
    axes[0].set(ylabel='Path error (cm)', ylim=(0, 22), yticks=[0, 10, 20])
    axes[1].set(ylabel='Height error (cm)', xlabel='Time since square tracking started (s)', ylim=(-16, 5), yticks=[-10, 0])
    axes[0].text(.985, .82, 'RMSE = {:.2f} cm'.format(metrics['eskf']['horizontal_path_error_m']['rmse']*100),
                 transform=axes[0].transAxes, ha='right', fontsize=7.5)
    axes[1].text(.985, .82, 'RMSE = {:.2f} cm'.format(metrics['eskf']['altitude_error_m']['rmse']*100),
                 transform=axes[1].transAxes, ha='right', fontsize=7.5)
    save(fig, out, 'tracking_errors')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--flight', type=Path, default=Path(__file__).resolve().parents[1]/'eskf_flight_20261026T123440Z_5e7dc8')
    args = parser.parse_args()
    output = Path(__file__).resolve().parent
    data, metadata, summary = (extract(args.flight, output) if (args.flight/'flight.bag').exists()
                               else load_export(output))
    metrics, rows = errors(data, summary, output)
    main_figure(data, metadata, summary, output)
    error_figure(rows, metrics, summary, output)
    print(json.dumps({'eskf': metrics['eskf'], 'home': metrics['home_hold_last_2_s']}, indent=2))
