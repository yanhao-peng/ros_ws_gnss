#!/usr/bin/env python3
"""Refine the completed-flight figure; preserve observations and audit definitions."""
import csv
import json
from pathlib import Path

import numpy as np
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.transforms import ScaledTranslation

import flight_data as source
from audit_panel_alignment import require_matplotlib_panel_alignment

BLUE = '#326C99'
REFERENCE = '#60676D'
GREY = '#A4ABB0'
RED = '#B75955'
LIGHT = '#F0F3F5'

mpl.rcParams.update({
    'font.family': 'sans-serif', 'font.sans-serif': ['Arial', 'DejaVu Sans'],
    'font.size': 7.5, 'axes.titlesize': 8, 'axes.labelsize': 7.5,
    'xtick.labelsize': 7, 'ytick.labelsize': 7, 'legend.fontsize': 7,
    'axes.spines.top': False, 'axes.spines.right': False,
    'axes.linewidth': .6, 'xtick.major.width': .6, 'ytick.major.width': .6,
    'xtick.major.size': 2.5, 'ytick.major.size': 2.5,
    'legend.frameon': False, 'svg.fonttype': 'none', 'pdf.fonttype': 42,
    'lines.solid_capstyle': 'round', 'savefig.facecolor': 'white',
})


def label(ax, letter, title, pad=9):
    trans = ax.transAxes + ScaledTranslation(-15/72, pad/72, ax.figure.dpi_scale_trans)
    if ax.name == '3d':
        ax.text2D(0, 1, letter, transform=trans, fontweight='bold', fontsize=9)
    else:
        ax.text(0, 1, letter, transform=trans, fontweight='bold', fontsize=9)
    ax.set_title(title, loc='left', pad=pad)


def save(fig, directory, name, exclude=()):
    fig.canvas.draw()
    require_matplotlib_panel_alignment(fig, json_out=directory/(name+'.alignment.json'),
        overlay_svg=directory/(name+'.alignment.svg'), exclude_axes=exclude,
        tolerance_pt=1.5, gutter_tolerance_pt=1.5, require_panel_labels=True, strict=True)
    fig.savefig(directory/(name+'.pdf'))
    fig.savefig(directory/(name+'.svg'))
    fig.savefig(directory/(name+'.png'), dpi=300)
    fig.savefig(directory/(name+'.tiff'), dpi=600, pil_kwargs={'compression': 'tiff_lzw'})
    plt.close(fig)


def audit_metrics(data, summary, prior, rows, directory):
    points = data['eskf']
    start, end = prior['interval_s']
    route = points[(points[:, 0] >= start) & (points[:, 0] < end)]
    assert len(route) == len(rows)
    corners = np.array([[0., 0.], [5., 0.], [5., 5.], [0., 5.], [0., 0.]])
    distances = []
    for a, b in zip(corners[:-1], corners[1:]):
        v = b-a
        fraction = np.clip((route[:, 1:3]-a)@v/(v@v), 0., 1.)
        distances.append(np.linalg.norm(route[:, 1:3]-(a+fraction[:, None]*v), axis=1))
    geometric = np.min(distances, axis=0)
    assert np.all(geometric <= rows[:, 2]+1e-10)
    w = rows[:, 4]
    height_mean = float(np.average(route[:, 3], weights=w))
    variation = source.describe(route[:, 3]-height_mean, w)
    stopped = data['mode'][(data['mode'][:, 1].astype(int)&128) == 0]
    first_armed = data['mode'][(data['mode'][:, 1].astype(int)&128) != 0][0, 0]
    stopped = stopped[stopped[:, 0] > first_armed]
    first_stop = float(stopped[0, 0])
    after = points[points[:, 0] >= first_stop]
    switches = []
    for leg in summary['legs'][1:]:
        index = int(np.searchsorted(rows[:, 0], leg['command_at_s']))
        switches.append(dict(command_time_s=leg['command_at_s'],
            previous_segment_distance_m=float(rows[index-1, 2]),
            new_segment_distance_m=float(rows[index, 2]),
            whole_square_distance_at_new_sample_m=float(geometric[index])))
    metrics = dict(independent_flights=1, sample_count=len(route),
        whole_square_distance_m=source.describe(geometric, w),
        active_segment_distance_m=prior['eskf']['horizontal_path_error_m'],
        altitude_target_error_m=prior['eskf']['altitude_error_m'],
        altitude_mean_m=height_mean,
        altitude_variation_about_mean_m=variation,
        approach_last_2_s=prior['home_hold_last_2_s'],
        final_motor_stopped_record=dict(sample_count=len(after),
            final_relative_xyz_m=after[-1, 1:].tolist(),
            final_horizontal_distance_m=float(np.linalg.norm(after[-1, 1:3])),
            limitation='Single post-stop position sample; not a stationary landing accuracy estimate'),
        segment_switches=switches,
        definitions={
            'whole_square_distance': 'Minimum XY distance to any of the four finite reference segments; geometric route conformance without time/phase correspondence',
            'active_segment_distance': 'XY distance to the finite commanded segment currently active; includes finite start-point gaps when corners switch before exact convergence',
            'altitude_target_error': 'Signed relative height minus 1 m; retains systematic bias and transient variation',
            'altitude_variation': 'Variation about this flight mean, not a replacement for target-relative RMSE',
            'approach_last_2_s': 'Includes residual approach motion inside the 0.5 m arrival region; not ground landing error',
            'absolute_accuracy': 'Unavailable without independent ground truth'},
        source_bag_sha256=summary['bag_sha256'])
    (directory/'metric_audit.json').write_text(json.dumps(metrics, indent=2)+'\n')
    source.dump_csv(directory/'metric_comparison.csv',
        ['t_recording_s', 'leg', 'whole_square_distance_m', 'active_segment_distance_m',
         'altitude_target_error_m', 'time_weight_s'],
        np.column_stack([rows[:, 0:2], geometric, rows[:, 2:5]]))
    return metrics, geometric


def overview(data, metadata, summary, metrics, directory):
    width_mm = 180.
    plot_width_mm = width_mm*.83/2.30
    height_mm = plot_width_mm/(.82/2.35*1.2)
    fig = plt.figure(figsize=(width_mm/25.4, height_mm/25.4))
    grid = fig.add_gridspec(2, 2, left=.11, right=.94, top=.91, bottom=.09,
                            wspace=.30, hspace=.35, height_ratios=[1.5, 1.])
    a = fig.add_subplot(grid[0, 0])
    b = fig.add_subplot(grid[0, 1], projection='3d')
    b.patch.set_visible(False)
    c = fig.add_subplot(grid[1, 0])
    d = fig.add_subplot(grid[1, 1])
    for ax, letter, title in zip([a, b, c, d], 'abcd',
        ['Planar route tracking', 'Flight trajectory', 'Height regulation', 'Battery voltage']):
        label(ax, letter, title)
    values = data['eskf']
    start = summary['legs'][0]['command_at_s']
    end = summary['legs'][-1]['interval_end_s']
    reference = np.array([[0, 0, 1], [5, 0, 1], [5, 5, 1], [0, 5, 1], [0, 0, 1]])
    a.plot(reference[:, 0], reference[:, 1], color=REFERENCE, ls=(0, (4, 2)), lw=.9, zorder=1)
    b.plot(*reference.T, color=REFERENCE, ls=(0, (4, 2)), lw=.85)
    for ax in (a, b):
        for mask, color in [(values[:, 0] < start, GREY),
                ((values[:, 0] >= start)&(values[:, 0] <= end), BLUE),
                (values[:, 0] >= end, RED)]:
            part = values[mask]
            coordinates = [part[:, 1], part[:, 2]]+([part[:, 3]] if ax is b else [])
            ax.plot(*coordinates, color=color, lw=1.05)
    a.scatter(reference[:4, 0], reference[:4, 1], s=10, facecolors='white',
              edgecolors=REFERENCE, lw=.7, zorder=5)
    a.scatter(*values[-1, 1:3], marker='^', color=RED, s=20, zorder=6)
    for xy, text, shift in [((0, 0), 'Home', (3, -12)), ((5, 0), '1', (-1, -12)),
                           ((5, 5), '2', (0, 6)), ((0, 5), '3', (0, 6))]:
        a.annotate(text, xy, xytext=shift, textcoords='offset points', fontsize=7, ha='center' if text != 'Home' else 'left')
    for tail, head in [((2.2, 0), (2.7, 0)), ((5, 2.2), (5, 2.7)),
                       ((2.7, 5), (2.2, 5)), ((0, 2.7), (0, 2.2))]:
        a.annotate('', xy=head, xytext=tail,
                   arrowprops=dict(arrowstyle='-|>', color=BLUE, lw=.8, mutation_scale=7))
    a.legend(handles=[Line2D([], [], color=BLUE, lw=1.1, label='ESKF trajectory'),
                      Line2D([], [], color=REFERENCE, ls='--', lw=.9, label='Reference square')],
             loc='upper left', bbox_to_anchor=(.12, .87), handlelength=2.3, labelspacing=.35)
    a.set(xlim=(-.55, 5.55), ylim=(-.55, 5.55), xticks=range(6), yticks=range(6),
          xlabel='x (m)', ylabel='y (m)')
    a.set_aspect('equal', adjustable='box')
    # A declared home zoom distinguishes approach residual from the final ground sample.
    home = a.inset_axes([.42, .20, .45, .45])
    home.set_aspect('equal', adjustable='box')
    returning = values[(values[:, 0] >= summary['legs'][-1]['command_at_s']) & (values[:, 0] < end)]
    descent = values[values[:, 0] >= end]
    home.plot(returning[:, 1]*100, returning[:, 2]*100, color=BLUE, lw=.9)
    home.plot(descent[:, 1]*100, descent[:, 2]*100, color=RED, lw=.9)
    home.scatter(0, 0, s=16, marker='+', color=REFERENCE, lw=.8, zorder=5)
    home.scatter(*returning[-1, 1:3]*100, s=11, facecolors='white', edgecolors=BLUE, lw=.7, zorder=6)
    home.scatter(*values[-1, 1:3]*100, s=15, marker='^', color=RED, zorder=7)
    home.set(xlim=(-25, 25), ylim=(-12, 38), xticks=[-20, 0, 20], yticks=[0, 20],
             xlabel='x (cm)', ylabel='y (cm)')
    home.set_title('Home detail', fontsize=7, loc='right', pad=3)
    home.tick_params(labelsize=6.5, pad=1, length=2)
    home.xaxis.label.set_size(6.5)
    home.yaxis.label.set_size(6.5)
    home.xaxis.labelpad = home.yaxis.labelpad = 1
    for spine in home.spines.values():
        spine.set_visible(True)
        spine.set_color('#B0B6BA')
        spine.set_linewidth(.5)
    b.scatter(0, 0, 0, s=16, facecolors='white', edgecolors=REFERENCE, lw=.7, depthshade=False)
    b.scatter(*values[-1, 1:4], marker='^', s=18, color=RED, depthshade=False)
    zmin = min(-.08, float(values[:, 3].min())-.03)
    b.set(xlim=(-.4, 5.4), ylim=(-.4, 5.4), zlim=(zmin, 1.2),
          xticks=[0, 2.5, 5], yticks=[0, 2.5, 5], zticks=[0, 1],
          xlabel='x (m)', ylabel='y (m)', zlabel='Height (m)')
    b.set_box_aspect((5.8, 5.8, 1.2-zmin), zoom=.86)
    b.view_init(elev=27, azim=-57)
    b.tick_params(pad=0, labelsize=7)
    b.xaxis.labelpad = 5
    b.yaxis.labelpad = 2
    b.zaxis.labelpad = 1
    for axis in (b.xaxis, b.yaxis, b.zaxis):
        axis.pane.set_visible(False)
        axis._axinfo['grid'].update(color='#E6E8EA', linewidth=.4)
    b.text2D(.5, .89, 'Equal metric scale in x, y and z', ha='center',
             transform=b.transAxes, color=REFERENCE, fontsize=7)
    fcu = data['fcu']
    c.axvspan(start, end, color=LIGHT, zorder=0)
    c.plot(fcu[:, 0], fcu[:, 3], color=GREY, lw=.7, label='FCU estimate')
    c.plot(values[:, 0], values[:, 3], color=BLUE, lw=1., label='ESKF estimate')
    c.axhline(1, color=REFERENCE, ls='--', lw=.8, label='Reference: 1 m')
    c.text((start+end)/2, 1.24, 'Square tracking', ha='center', color=REFERENCE, fontsize=7)
    c.set(xlim=(0, 50), ylim=(-.16, 1.4), xticks=range(0, 51, 10), yticks=[0, .5, 1.],
          xlabel='Time from recording onset (s)', ylabel='Relative height (m)')
    c.legend(loc='center', bbox_to_anchor=(.52, .34), fontsize=6.8, handlelength=1.8,
             labelspacing=.25, borderaxespad=0)
    voltage = data['battery']
    d.step(voltage[:, 0], voltage[:, 1], where='post', color=BLUE, lw=1.05)
    d.axhline(metadata['landing_voltage'], color=RED, ls=(0, (4, 2)), lw=.8)
    d.text(2, 5.32, 'Landing threshold: 5.1 V', color=RED, fontsize=7)
    d.text(27, 7.54, 'Minimum: {:.2f} V'.format(voltage[:, 1].min()), color=BLUE, ha='center', fontsize=7)
    d.set(xlim=(0, 50), ylim=(4.9, 8.6), xticks=range(0, 51, 10), yticks=[5.1, 6, 7, 8],
          xlabel='Time from recording onset (s)', ylabel='Voltage (V)')
    c.grid(False)
    d.grid(axis='y', color='#E4E7E9', lw=.45)
    save(fig, directory, 'flight_overview_refined', exclude=[home])


def error_comparison(rows, geometric, metrics, summary, directory):
    fig, axes = plt.subplots(2, 1, figsize=(180/25.4, 108/25.4), sharex=True)
    fig.subplots_adjust(left=.11, right=.96, top=.82, bottom=.14, hspace=.62)
    t = rows[:, 0]-summary['legs'][0]['command_at_s']
    for ax, letter, title in zip(axes, 'ab', ['Horizontal deviation: two reference definitions', 'Height error relative to the 1 m target']):
        label(ax, letter, title, pad=26 if letter == 'a' else 9)
        for leg in summary['legs'][1:]:
            ax.axvline(leg['command_at_s']-summary['legs'][0]['command_at_s'], color='#D9DEE1', ls=':', lw=.6)
        ax.grid(axis='y', color='#E4E7E9', lw=.45)
        ax.set_xlim(0, 32)
    axes[0].plot(t, rows[:, 2]*100, color=GREY, lw=.8,
                 label='Active segment: RMSE {:.2f} cm'.format(metrics['active_segment_distance_m']['rmse']*100))
    axes[0].plot(t, geometric*100, color=BLUE, lw=1.,
                 label='Whole square: RMSE {:.2f} cm'.format(metrics['whole_square_distance_m']['rmse']*100))
    handles, labels = axes[0].get_legend_handles_labels()
    axes[0].legend(handles[::-1], labels[::-1], loc='lower left', bbox_to_anchor=(0, 1.03),
                   fontsize=7, ncol=2, borderaxespad=0, columnspacing=2)
    axes[0].set_title('Horizontal deviation: two reference definitions', loc='left', pad=26)
    axes[0].set(ylabel='Horizontal distance (cm)', ylim=(0, 24), yticks=[0, 10, 20])
    axes[1].plot(t, rows[:, 3]*100, color=BLUE, lw=1.)
    axes[1].axhline(0, color=REFERENCE, ls='--', lw=.7)
    axes[1].text(.985, .84, 'Target-relative RMSE {:.2f} cm'.format(metrics['altitude_target_error_m']['rmse']*100),
                 transform=axes[1].transAxes, ha='right', fontsize=7)
    axes[1].set(ylabel='Height error (cm)', xlabel='Time from square-tracking onset (s)',
                ylim=(-16, 5), yticks=[-10, 0])
    save(fig, directory, 'tracking_error_definitions')


if __name__ == '__main__':
    out = Path(__file__).resolve().parent
    data, metadata, summary = source.load_export(out)
    prior, rows = source.errors(data, summary, out)
    metrics, geometric = audit_metrics(data, summary, prior, rows, out)
    overview(data, metadata, summary, metrics, out)
    error_comparison(rows, geometric, metrics, summary, out)
    print(json.dumps(metrics, indent=2))
