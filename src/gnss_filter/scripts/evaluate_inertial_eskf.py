#!/usr/bin/env python3
"""Compare the legacy KF and nonlinear ESKF on identical sensor inputs.

Bag spread is repeatability, held-out local positions are a prediction proxy;
neither establishes absolute accuracy. Synthetic data has explicit ground truth.
Run in a sourced ROS environment so the unchanged legacy module can be imported.
"""

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import time

import numpy as np

from gnss_filter.eskf import GRAVITY, quaternion_exp
from gnss_filter.eskf_runtime import ImuPositionEskf
from imu_position_ekf_node import ImuPositionEkf


def load_bag(path):
    import rosbag
    events = []
    origin = None
    with rosbag.Bag(str(path)) as recording:
        for topic, message, _ in recording.read_messages(topics=["/imu_global_001", "/odom_global_001"]):
            stamp = message.header.stamp.to_sec()
            if origin is None:
                origin = stamp
            stamp -= origin
            if topic == "/imu_global_001":
                if message.angular_velocity_covariance[0] < 0. or message.linear_acceleration_covariance[0] < 0.:
                    continue
                q, a, w = message.orientation, message.linear_acceleration, message.angular_velocity
                quaternion = [q.x, q.y, q.z, q.w] if message.orientation_covariance[0] >= 0. else None
                events.append((stamp, "imu", quaternion, [a.x, a.y, a.z], [w.x, w.y, w.z]))
            else:
                p = message.pose.pose.position
                events.append((stamp, "position", np.array([p.x, p.y, p.z])))
    if not events:
        raise ValueError("recording contains no sensor messages")
    return events


def synthetic_truth(stamp):
    elapsed = max(0., stamp-30.)
    acceleration, rate = .2, .25
    return np.array([acceleration/rate**2*(1.-math.cos(rate*elapsed)),
                     acceleration/rate**2*(rate*elapsed-math.sin(rate*elapsed)), 0.])


def synthetic_events():
    rng = np.random.RandomState(20261022)
    result = []
    for index in range(16001):
        stamp = index * .005
        elapsed = max(0., stamp-30.)
        angle = .25*elapsed
        # Upstream attitude acquires a yaw drift after calibration. The gyro
        # supplies actual angular motion plus its own constant, calibrated bias.
        quaternion = quaternion_exp(np.array([0., 0., angle+.01*elapsed]))
        bias = np.array([.1+.002*elapsed, -.2, .08])
        force = np.array([.2 if elapsed > 0. else 0., 0., GRAVITY])
        omega = np.array([.005, -.003, .001+(.25 if elapsed > 0. else 0.)])
        result.append((stamp, "imu", quaternion, force+bias+rng.normal(0., .03, 3),
                       omega+rng.normal(0., .002, 3)))
        if index % 20 == 0:
            result.append((stamp, "position", synthetic_truth(stamp)+rng.normal(0., [.03, .03, .04])))
    return result


def run_filter(events, nonlinear, windows=()):
    estimator = ImuPositionEskf() if nonlinear else ImuPositionEkf()
    times, positions, velocities = [], [], []
    started = time.perf_counter()
    for event in events:
        stamp, kind = event[:2]
        if kind == "position":
            if not any(start <= stamp <= end for start, end in windows):
                estimator.add_position(stamp, event[2])
            continue
        _, _, quaternion, acceleration, angular_velocity = event
        if nonlinear:
            state = estimator.add_imu(stamp, quaternion, acceleration, angular_velocity)
        elif quaternion is not None:
            state = estimator.add_imu(stamp, quaternion, acceleration)
        else:
            state = None
        if state is not None:
            times.append(stamp)
            positions.append(state[:3].copy())
            velocities.append(state[3:6].copy())
    processing_seconds = time.perf_counter()-started
    times, positions, velocities = np.asarray(times), np.asarray(positions), np.asarray(velocities)
    if len(times) < 2:
        raise ValueError("{} did not produce estimates; mode={}, calibration_restarts={}".format(
            "ESKF" if nonlinear else "legacy KF", estimator.mode,
            getattr(estimator, "calibration_restarts", 0)))
    return dict(times=times, positions=positions, velocities=velocities, diagnostics=dict(
        mode=estimator.mode, outputs=len(times), processing_seconds=processing_seconds,
        output_rate_hz=float((len(times)-1)/(times[-1]-times[0])),
        accepted_positions=estimator.accepted_position_count,
        rejected_positions=estimator.rejected_position_count, resets=estimator.reset_count,
        calibration_restarts=getattr(estimator, "calibration_restarts", 0)))


def spread(values):
    centered = values-values.mean(axis=0)
    return dict(horizontal_rms_about_mean_m=float(np.sqrt(np.mean(np.sum(centered[:, :2]**2, axis=1)))),
                vertical_std_m=float(np.std(values[:, 2])))


def sample_estimates(result, stamps):
    return np.column_stack([np.interp(stamps, result["times"], result["positions"][:, axis])
                            for axis in range(3)])


def horizontal_rmse(values, reference):
    return float(np.sqrt(np.mean(np.sum((values[:, :2]-reference[:, :2])**2, axis=1))))


def evaluate(events, output_dir, stationary=False, synthetic=False, bag=None):
    output_dir.mkdir(parents=True, exist_ok=True)
    raw_times = np.array([event[0] for event in events if event[1] == "position"])
    raw_positions = np.array([event[2] for event in events if event[1] == "position"])
    nominal = {name: run_filter(events, nonlinear) for name, nonlinear in (("legacy_kf", False), ("eskf", True))}
    analysis_start = 35.
    metrics = dict(source="synthetic_seed_20261022" if synthetic else str(bag),
                   duration_seconds=float(max(event[0] for event in events)),
                   analysis_start_seconds=analysis_start,
                   limitations="Static spread is repeatability. Held-out local-position RMSE is a prediction proxy, not surveyed absolute accuracy.",
                   estimators={name: dict(result["diagnostics"]) for name, result in nominal.items()},
                   held_out_prediction={})
    if bag:
        metrics["bag_sha256"] = hashlib.sha256(bag.read_bytes()).hexdigest()
    if stationary:
        metrics["raw_position"] = spread(raw_positions[raw_times >= analysis_start])
    for name, result in nominal.items():
        mask = result["times"] >= analysis_start
        if stationary:
            metrics["estimators"][name].update(spread(result["positions"][mask]))
            metrics["estimators"][name]["velocity_rms_mps"] = float(np.sqrt(np.mean(np.sum(result["velocities"][mask]**2, axis=1))))
        if synthetic:
            truth = np.array([synthetic_truth(stamp) for stamp in result["times"][mask]])
            metrics["estimators"][name]["truth_horizontal_rmse_m"] = horizontal_rmse(result["positions"][mask], truth)
    for start, duration in ((50., 1.), (65., 2.)):
        end = start+duration
        mask = (raw_times >= start) & (raw_times <= end)
        if end > metrics["duration_seconds"] or not np.any(mask):
            continue
        stamps = raw_times[mask]
        reference = np.array([synthetic_truth(stamp) for stamp in stamps]) if synthetic else raw_positions[mask]
        row = dict(start_seconds=start, duration_seconds=duration,
                   reference="synthetic_ground_truth" if synthetic else "held_out_local_positions")
        for name, nonlinear in (("legacy_kf", False), ("eskf", True)):
            result = run_filter(events, nonlinear, [(start, end)])
            if stamps[0] < result["times"][0] or stamps[-1] > result["times"][-1]:
                raise ValueError("estimates do not cover held-out window")
            row[name+"_horizontal_rmse_m"] = horizontal_rmse(sample_estimates(result, stamps), reference)
        metrics["held_out_prediction"][str(duration)] = row
    with (output_dir/"metrics.json").open("w", encoding="utf-8") as output:
        json.dump(metrics, output, indent=2, sort_keys=True, allow_nan=False)
    stamps = nominal["eskf"]["times"]
    with (output_dir/"estimates.csv").open("w", encoding="utf-8", newline="") as output:
        writer = csv.writer(output)
        writer.writerow(["time_s", "legacy_x", "legacy_y", "legacy_z", "eskf_x", "eskf_y", "eskf_z"])
        old_positions = sample_estimates(nominal["legacy_kf"], stamps)
        writer.writerows(np.column_stack([stamps, old_positions, nominal["eskf"]["positions"]]))
    print(json.dumps(metrics, indent=2, sort_keys=True), flush=True)
    return metrics


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--bag", type=Path)
    source.add_argument("--synthetic", action="store_true")
    parser.add_argument("--stationary", action="store_true", help="Only for a recording independently confirmed stationary")
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    events = synthetic_events() if args.synthetic else load_bag(args.bag)
    evaluate(events, args.output_dir, stationary=args.stationary, synthetic=args.synthetic, bag=args.bag)


if __name__ == "__main__":
    main()
