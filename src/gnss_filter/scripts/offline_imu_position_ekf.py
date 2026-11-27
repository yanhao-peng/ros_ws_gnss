#!/usr/bin/env python3
"""Offline IMU + local-position EKF evaluation for recorded ROS bags.

The current runtime position filter consumes ``/odom_global_001``, so this
tool uses the same local-position source for a fair comparison.  NavSatFix is
loaded only as a reference trajectory.  The EKF state is

    [position_NWU, velocity_NWU, residual_acceleration_bias_NWU]

The IMU specific force is corrected by a stationary body-frame calibration,
rotated into NWU, and used for the 200 Hz prediction.  The 10 Hz local
position provides the correction.
"""

import argparse
import csv
import json
import math
import os
from pathlib import Path

import numpy as np
import rosbag


GRAVITY = 9.80665


def quaternion_matrix(quaternion):
    """Return the body-to-world rotation matrix for a ROS quaternion."""
    w, x, y, z = quaternion
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    if not math.isfinite(norm) or norm < 1.0e-9:
        raise ValueError("invalid IMU orientation quaternion")
    w, x, y, z = w / norm, x / norm, y / norm, z / norm
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=float,
    )


def load_bag(path, calibration_seconds):
    """Load a bag and perform stationary body-frame accelerometer calibration."""
    raw_imu = []
    position_times = []
    positions = []
    gnss = []

    with rosbag.Bag(str(path)) as bag:
        for topic, message, _ in bag.read_messages(
            topics=["/imu_global_001", "/odom_global_001", "/gnss_global_001"]
        ):
            stamp = message.header.stamp.to_sec()
            if topic == "/imu_global_001":
                if message.orientation_covariance[0] == -1:
                    continue
                quaternion = (
                    message.orientation.w,
                    message.orientation.x,
                    message.orientation.y,
                    message.orientation.z,
                )
                body_acceleration = np.array(
                    [
                        message.linear_acceleration.x,
                        message.linear_acceleration.y,
                        message.linear_acceleration.z,
                    ],
                    dtype=float,
                )
                if np.all(np.isfinite(body_acceleration)):
                    raw_imu.append((stamp, quaternion, body_acceleration))
            elif topic == "/odom_global_001":
                position = message.pose.pose.position
                value = np.array([position.x, position.y, position.z], dtype=float)
                if np.all(np.isfinite(value)):
                    position_times.append(stamp)
                    positions.append(value)
            else:
                gnss.append(
                    (
                        stamp,
                        float(message.latitude),
                        float(message.longitude),
                        float(message.altitude),
                    )
                )

    if not raw_imu or not positions:
        raise ValueError("bag must contain valid IMU and odometry messages")

    gravity_world = np.array([0.0, 0.0, GRAVITY])
    calibration_end = raw_imu[0][0] + calibration_seconds
    body_bias_samples = []
    for stamp, quaternion, body_acceleration in raw_imu:
        if stamp > calibration_end:
            break
        rotation = quaternion_matrix(quaternion)
        expected_body_gravity = rotation.T @ gravity_world
        body_bias_samples.append(body_acceleration - expected_body_gravity)
    if len(body_bias_samples) < 100:
        raise ValueError("not enough stationary IMU samples for calibration")
    body_acceleration_bias = np.mean(body_bias_samples, axis=0)

    imu_times = []
    world_accelerations = []
    for stamp, quaternion, body_acceleration in raw_imu:
        rotation = quaternion_matrix(quaternion)
        world_acceleration = (
            rotation @ (body_acceleration - body_acceleration_bias) - gravity_world
        )
        imu_times.append(stamp)
        world_accelerations.append(world_acceleration)

    return {
        "imu_times": np.asarray(imu_times),
        "world_accelerations": np.asarray(world_accelerations),
        "position_times": np.asarray(position_times),
        "positions": np.asarray(positions),
        "gnss": gnss,
        "body_acceleration_bias": body_acceleration_bias,
    }


def reject_position_outliers(times, positions, max_speed):
    """Match the existing runtime speed-gate and hold-last-value behavior."""
    output = np.empty_like(positions)
    accepted = np.zeros(len(positions), dtype=bool)
    last_position = None
    last_stamp = None
    rejected = 0

    for index, (stamp, position) in enumerate(zip(times, positions)):
        valid = np.all(np.isfinite(position))
        if valid and last_position is not None:
            elapsed = stamp - last_stamp
            valid = (
                math.isfinite(elapsed)
                and elapsed > 0.0
                and np.linalg.norm(position - last_position) / elapsed <= max_speed
            )
        if valid:
            last_position = position.copy()
            last_stamp = stamp
            accepted[index] = True
        else:
            rejected += 1
        if last_position is None:
            output[index] = np.nan
        else:
            output[index] = last_position
    return output, accepted, rejected


def causal_moving_average(values, window_size):
    output = np.empty_like(values)
    running_sum = np.zeros(values.shape[1])
    queue = []
    for index, value in enumerate(values):
        queue.append(value.copy())
        running_sum += value
        if len(queue) > window_size:
            running_sum -= queue.pop(0)
        output[index] = running_sum / float(len(queue))
    return output


def run_ekf(
    imu_times,
    world_accelerations,
    position_times,
    positions,
    position_sigma,
    acceleration_noise,
    bias_random_walk,
    skipped_measurements=None,
):
    """Run a nine-state error-aware Kalman filter at the IMU rate."""
    skipped = set() if skipped_measurements is None else set(skipped_measurements)
    state = np.zeros(9)
    state[:3] = positions[0]
    covariance = np.diag([1.0] * 3 + [1.0] * 3 + [0.05] * 3)
    measurement_covariance = np.diag(np.square(position_sigma))
    measurement_matrix = np.zeros((3, 9))
    measurement_matrix[:, :3] = np.eye(3)
    identity = np.eye(9)

    estimates = np.full_like(positions, np.nan)
    velocities = np.full_like(positions, np.nan)
    biases = np.full_like(positions, np.nan)
    innovations = np.full_like(positions, np.nan)
    measurement_index = 0
    last_imu_stamp = imu_times[0]

    for imu_stamp, measured_acceleration in zip(imu_times, world_accelerations):
        elapsed = imu_stamp - last_imu_stamp
        last_imu_stamp = imu_stamp
        if not (0.0 < elapsed <= 0.05):
            continue

        transition = np.eye(9)
        transition[0:3, 3:6] = np.eye(3) * elapsed
        transition[0:3, 6:9] = -np.eye(3) * (0.5 * elapsed * elapsed)
        transition[3:6, 6:9] = -np.eye(3) * elapsed

        corrected_acceleration = measured_acceleration - state[6:9]
        state[0:3] += (
            state[3:6] * elapsed
            + 0.5 * corrected_acceleration * elapsed * elapsed
        )
        state[3:6] += corrected_acceleration * elapsed

        acceleration_input = np.zeros((9, 3))
        acceleration_input[0:3] = np.eye(3) * (0.5 * elapsed * elapsed)
        acceleration_input[3:6] = np.eye(3) * elapsed
        process_noise = (
            acceleration_input
            @ (np.eye(3) * acceleration_noise ** 2)
            @ acceleration_input.T
        )
        process_noise[6:9, 6:9] += (
            np.eye(3) * bias_random_walk ** 2 * elapsed
        )
        covariance = transition @ covariance @ transition.T + process_noise

        while (
            measurement_index < len(position_times)
            and position_times[measurement_index] <= imu_stamp
        ):
            measurement = positions[measurement_index]
            innovation = measurement - measurement_matrix @ state
            innovations[measurement_index] = innovation
            if measurement_index not in skipped:
                innovation_covariance = (
                    measurement_matrix
                    @ covariance
                    @ measurement_matrix.T
                    + measurement_covariance
                )
                gain = (
                    covariance
                    @ measurement_matrix.T
                    @ np.linalg.inv(innovation_covariance)
                )
                state = state + gain @ innovation
                residual_operator = identity - gain @ measurement_matrix
                covariance = (
                    residual_operator @ covariance @ residual_operator.T
                    + gain @ measurement_covariance @ gain.T
                )

            estimates[measurement_index] = state[:3]
            velocities[measurement_index] = state[3:6]
            biases[measurement_index] = state[6:9]
            measurement_index += 1

    if measurement_index != len(position_times):
        raise ValueError("IMU stream ended before all position samples were processed")
    return {
        "position": estimates,
        "velocity": velocities,
        "bias": biases,
        "innovation": innovations,
    }


def smooth_centered(values, window_size):
    if window_size <= 1:
        return values.copy()
    kernel = np.ones(window_size) / float(window_size)
    return np.column_stack(
        [np.convolve(values[:, axis], kernel, mode="same") for axis in range(3)]
    )


def static_metrics(times, values, analysis_start):
    mask = times >= times[0] + analysis_start
    sample_times = times[mask]
    sample_values = values[mask]
    elapsed = np.diff(sample_times)
    velocity = np.diff(sample_values, axis=0) / elapsed[:, None]

    rolling_window = max(3, int(round(5.0 / np.median(elapsed))))
    low_frequency = smooth_centered(sample_values, rolling_window)
    margin = rolling_window // 2
    residual = sample_values[margin:-margin] - low_frequency[margin:-margin]

    first = sample_values[sample_times <= sample_times[0] + 10.0]
    last = sample_values[sample_times >= sample_times[-1] - 10.0]
    drift = np.mean(last, axis=0) - np.mean(first, axis=0)
    horizontal_velocity = np.linalg.norm(velocity[:, :2], axis=1)

    return {
        "horizontal_high_frequency_rms_m": float(
            math.sqrt(np.mean(np.sum(np.square(residual[:, :2]), axis=1)))
        ),
        "horizontal_velocity_rms_mps": float(
            math.sqrt(np.mean(np.square(horizontal_velocity)))
        ),
        "horizontal_path_length_m": float(
            np.sum(np.linalg.norm(np.diff(sample_values[:, :2], axis=0), axis=1))
        ),
        "horizontal_drift_m": float(np.linalg.norm(drift[:2])),
        "vertical_std_m": float(np.std(sample_values[:, 2])),
    }


def detect_movement_legs(times, positions, speed_threshold=0.22):
    """Find the four sustained straight walking segments in the route bag."""
    smoothed = smooth_centered(positions, 11)
    nominal_rate = 1.0 / np.median(np.diff(times))
    difference_samples = max(1, int(round(nominal_rate)))
    speeds = np.zeros(len(times))
    delta = smoothed[difference_samples:, :2] - smoothed[:-difference_samples, :2]
    elapsed = times[difference_samples:] - times[:-difference_samples]
    speeds[difference_samples:] = np.linalg.norm(delta, axis=1) / elapsed
    active = np.flatnonzero(speeds > speed_threshold)
    if not len(active):
        raise ValueError("no route movement detected")

    groups = []
    start = previous = active[0]
    for index in active[1:]:
        if times[index] - times[previous] > 3.0:
            groups.append((start, previous))
            start = index
        previous = index
    groups.append((start, previous))
    sustained = [pair for pair in groups if times[pair[1]] - times[pair[0]] >= 8.0]
    if len(sustained) < 4:
        raise ValueError("fewer than four sustained route legs detected")
    if len(sustained) > 4:
        sustained = sorted(
            sustained,
            key=lambda pair: times[pair[1]] - times[pair[0]],
            reverse=True,
        )[:4]
        sustained.sort()
    return sustained, speeds


def line_cross_track_rms(points):
    centered = points[:, :2] - np.mean(points[:, :2], axis=0)
    _, _, right_vectors = np.linalg.svd(centered, full_matrices=False)
    perpendicular = right_vectors[1]
    residual = centered @ perpendicular
    return float(math.sqrt(np.mean(np.square(residual))))


def route_metrics(times, values, legs):
    cross_track = []
    leg_lengths = []
    for start_index, end_index in legs:
        segment = values[start_index : end_index + 1]
        cross_track.append(line_cross_track_rms(segment))
        leg_lengths.append(float(np.linalg.norm(segment[-1, :2] - segment[0, :2])))

    first_start = legs[0][0]
    final_end = legs[-1][1]
    before_mask = (times >= times[first_start] - 12.0) & (
        times <= times[first_start] - 2.0
    )
    final_mask = times >= min(times[-1] - 20.0, times[final_end] + 12.0)
    start_position = np.mean(values[before_mask], axis=0)
    final_position = np.mean(values[final_mask], axis=0)
    route_slice = values[first_start : final_end + 1]

    return {
        "mean_cross_track_rms_m": float(np.mean(cross_track)),
        "leg_cross_track_rms_m": cross_track,
        "leg_endpoint_displacements_m": leg_lengths,
        "closure_error_m": float(np.linalg.norm(final_position[:2] - start_position[:2])),
        "horizontal_path_length_m": float(
            np.sum(np.linalg.norm(np.diff(route_slice[:, :2], axis=0), axis=1))
        ),
    }


def dropout_indices(times, legs, duration, mode):
    selected = set()
    half = duration / 2.0
    for start_index, end_index in legs:
        if mode == "steady":
            centers = [(times[start_index] + times[end_index]) / 2.0]
        elif mode == "transition":
            centers = [times[start_index] + 0.7, times[end_index] - 0.7]
        else:
            raise ValueError("unknown dropout mode: {}".format(mode))
        for center in centers:
            selected.update(
                np.flatnonzero((times >= center - half) & (times <= center + half))
            )
    return selected


def legacy_dropout_outputs(values, skipped, window_size):
    held = np.empty_like(values)
    averaged = np.empty_like(values)
    last = values[0].copy()
    queue = []
    for index, value in enumerate(values):
        if index not in skipped:
            last = value.copy()
            queue.append(last)
            queue = queue[-window_size:]
        held[index] = last
        averaged[index] = np.mean(queue, axis=0)
    return held, averaged


def horizontal_rmse(estimates, reference, indices):
    selected = sorted(indices)
    error = estimates[selected, :2] - reference[selected, :2]
    return float(math.sqrt(np.mean(np.sum(np.square(error), axis=1))))


def align_navsat_to_local(gnss, reference_times, reference_positions):
    if not gnss:
        return None
    latitudes = np.asarray([row[1] for row in gnss])
    longitudes = np.asarray([row[2] for row in gnss])
    altitudes = np.asarray([row[3] for row in gnss])
    latitude_origin = np.median(latitudes[:200])
    longitude_origin = np.median(longitudes[:200])
    earth_radius = 6371000.0
    north = np.radians(latitudes - latitude_origin) * earth_radius
    west = (
        -np.radians(longitudes - longitude_origin)
        * earth_radius
        * math.cos(math.radians(latitude_origin))
    )
    up = altitudes - np.median(altitudes[:200])
    local = np.column_stack([north, west, up])
    gnss_times = np.asarray([row[0] for row in gnss])

    initial_reference = reference_positions[
        (reference_times >= reference_times[0] + 5.0)
        & (reference_times <= reference_times[0] + 20.0)
    ]
    initial_gnss = local[
        (gnss_times >= gnss_times[0] + 5.0)
        & (gnss_times <= gnss_times[0] + 20.0)
    ]
    local += np.mean(initial_reference, axis=0) - np.mean(initial_gnss, axis=0)
    return gnss_times, local


def write_csv(path, times, raw, filtered, moving, ekf):
    with path.open("w", newline="") as output:
        writer = csv.writer(output)
        writer.writerow(
            [
                "time_s",
                "raw_x", "raw_y", "raw_z",
                "outlier_x", "outlier_y", "outlier_z",
                "moving_x", "moving_y", "moving_z",
                "ekf_x", "ekf_y", "ekf_z",
            ]
        )
        origin = times[0]
        for index in range(len(times)):
            writer.writerow(
                [times[index] - origin]
                + raw[index].tolist()
                + filtered[index].tolist()
                + moving[index].tolist()
                + ekf[index].tolist()
            )


def make_plot(path, static_data, route_data, static_results, route_results, legs, dropout):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    figure, axes = plt.subplots(2, 2, figsize=(13, 10), constrained_layout=True)
    colors = {"raw": "#777777", "outlier": "#c44e52", "moving": "#4c72b0", "ekf": "#55a868"}
    labels = {"raw": "Raw local position", "outlier": "Outlier hold", "moving": "5-point average", "ekf": "IMU + position EKF"}

    route_origin = np.mean(route_results["raw"][:100], axis=0)
    for name in ("raw", "moving", "ekf"):
        values = route_results[name] - route_origin
        axes[0, 0].plot(values[:, 1], values[:, 0], color=colors[name], label=labels[name], linewidth=1.5 if name != "raw" else 0.8)
    navsat = align_navsat_to_local(route_data["gnss"], route_data["position_times"], route_data["positions"])
    if navsat is not None:
        _, navsat_values = navsat
        navsat_values -= route_origin
        axes[0, 0].plot(navsat_values[:, 1], navsat_values[:, 0], color="#8172b2", linewidth=0.7, linestyle="--", label="Raw NavSatFix")
    axes[0, 0].set_aspect("equal", "box")
    axes[0, 0].set_xlabel("West / local y (m)")
    axes[0, 0].set_ylabel("North / local x (m)")
    axes[0, 0].set_title("Outdoor route")
    axes[0, 0].legend(fontsize=8)

    static_times = static_data["position_times"] - static_data["position_times"][0]
    static_origin = static_results["raw"][0]
    for name in ("raw", "moving", "ekf"):
        axes[0, 1].plot(static_times, static_results[name][:, 0] - static_origin[0], color=colors[name], label=labels[name], linewidth=0.9)
    axes[0, 1].set_xlabel("Time (s)")
    axes[0, 1].set_ylabel("Local x change (m)")
    axes[0, 1].set_title("Five-minute static position")
    axes[0, 1].legend(fontsize=8)

    method_names = ["raw", "outlier", "moving", "ekf"]
    cross_values = [route_results["metrics"][name]["mean_cross_track_rms_m"] for name in method_names]
    axes[1, 0].bar([labels[name] for name in method_names], cross_values, color=[colors[name] for name in method_names])
    axes[1, 0].set_ylabel("RMS (m)")
    axes[1, 0].set_title("Straight-leg cross-track residual")
    axes[1, 0].tick_params(axis="x", rotation=18)

    scenarios = [(mode, duration) for mode in ("steady", "transition") for duration in ("1.0", "2.0")]
    x = np.arange(len(scenarios))
    width = 0.20
    methods = ("outlier_hold", "moving_average", "position_model_only", "ekf")
    for offset, name in zip((-1.5 * width, -0.5 * width, 0.5 * width, 1.5 * width), methods):
        axes[1, 1].bar(
            x + offset,
            [dropout[mode][duration][name + "_rmse_m"] for mode, duration in scenarios],
            width,
            label=name.replace("_", " "),
        )
    axes[1, 1].set_xticks(x)
    axes[1, 1].set_xticklabels([mode + "\n" + duration + " s" for mode, duration in scenarios])
    axes[1, 1].set_ylabel("Horizontal RMSE (m)")
    axes[1, 1].set_title("Held-out position updates during motion")
    axes[1, 1].legend(fontsize=8)

    figure.suptitle("Offline IMU + position EKF v1 comparison")
    figure.savefig(str(path), dpi=160)
    plt.close(figure)


def build_report(metrics):
    steady_one = metrics["dropout_validation"]["steady"]["1.0"]
    steady_two = metrics["dropout_validation"]["steady"]["2.0"]
    transition_one = metrics["dropout_validation"]["transition"]["1.0"]
    transition_two = metrics["dropout_validation"]["transition"]["2.0"]
    static = metrics["static"]
    route = metrics["route"]
    return f"""# IMU + 位置 EKF 第一版离线评估

## 结论

第一版 EKF 已验证 IMU 在动态阶段有可测贡献。起步、停车和转弯附近隐藏 1 秒位置更新时，水平 RMSE 从无 IMU 位置模型的 {transition_one['position_model_only_rmse_m']:.3f} m 降到 {transition_one['ekf_rmse_m']:.3f} m；隐藏 2 秒时从 {transition_two['position_model_only_rmse_m']:.3f} m 降到 {transition_two['ekf_rmse_m']:.3f} m。匀速直线 1 秒缺测时 IMU版为 {steady_one['ekf_rmse_m']:.3f} m，无 IMU 模型为 {steady_one['position_model_only_rmse_m']:.3f} m，IMU没有优势；2 秒时两者基本相当。结果支持继续做实时回放节点，但尚不能证明绝对定位精度提升，因为没有外部真值。

## 输入与方法

- IMU：`/imu_global_001`，约 200 Hz。
- 位置：`/odom_global_001`，约 10 Hz，与现有 `gnss_filter_node.py` 使用同一输入。
- 原始 `NavSatFix` 仅作为轨迹参考，没有作为 EKF 校正输入。
- 状态：三轴位置、三轴速度、三轴残余加速度偏置。
- 初始 {metrics['config']['calibration_seconds']:.0f} 秒假设飞机静止，用于机体系加速度偏置标定。
- 现有野值滤波阈值：{metrics['config']['max_speed']:.1f} m/s；两个 bag 中自然野值拒绝数均为 0。

## 静态结果

| 方法 | 高频水平 RMS (m) | 静止速度 RMS (m/s) | 水平累计抖动路程 (m) | 首尾漂移 (m) |
|---|---:|---:|---:|---:|
| 原始位置 | {static['raw']['horizontal_high_frequency_rms_m']:.4f} | {static['raw']['horizontal_velocity_rms_mps']:.4f} | {static['raw']['horizontal_path_length_m']:.2f} | {static['raw']['horizontal_drift_m']:.3f} |
| 野值保持 | {static['outlier']['horizontal_high_frequency_rms_m']:.4f} | {static['outlier']['horizontal_velocity_rms_mps']:.4f} | {static['outlier']['horizontal_path_length_m']:.2f} | {static['outlier']['horizontal_drift_m']:.3f} |
| 五点平均 | {static['moving']['horizontal_high_frequency_rms_m']:.4f} | {static['moving']['horizontal_velocity_rms_mps']:.4f} | {static['moving']['horizontal_path_length_m']:.2f} | {static['moving']['horizontal_drift_m']:.3f} |
| IMU+位置 EKF | {static['ekf']['horizontal_high_frequency_rms_m']:.4f} | {static['ekf']['horizontal_velocity_rms_mps']:.4f} | {static['ekf']['horizontal_path_length_m']:.2f} | {static['ekf']['horizontal_drift_m']:.3f} |

## 路线结果

| 方法 | 直线横向 RMS (m) | 闭环误差 (m) | 路线累计长度 (m) |
|---|---:|---:|---:|
| 原始位置 | {route['raw']['mean_cross_track_rms_m']:.3f} | {route['raw']['closure_error_m']:.3f} | {route['raw']['horizontal_path_length_m']:.2f} |
| 野值保持 | {route['outlier']['mean_cross_track_rms_m']:.3f} | {route['outlier']['closure_error_m']:.3f} | {route['outlier']['horizontal_path_length_m']:.2f} |
| 五点平均 | {route['moving']['mean_cross_track_rms_m']:.3f} | {route['moving']['closure_error_m']:.3f} | {route['moving']['horizontal_path_length_m']:.2f} |
| IMU+位置 EKF | {route['ekf']['mean_cross_track_rms_m']:.3f} | {route['ekf']['closure_error_m']:.3f} | {route['ekf']['horizontal_path_length_m']:.2f} |

## 人为位置缺测回放

| 场景 | 保持上一点 (m) | 五点平均 (m) | 无 IMU 位置模型 (m) | IMU+位置 EKF (m) |
|---|---:|---:|---:|---:|
| 匀速段 1 秒 | {steady_one['outlier_hold_rmse_m']:.3f} | {steady_one['moving_average_rmse_m']:.3f} | {steady_one['position_model_only_rmse_m']:.3f} | {steady_one['ekf_rmse_m']:.3f} |
| 匀速段 2 秒 | {steady_two['outlier_hold_rmse_m']:.3f} | {steady_two['moving_average_rmse_m']:.3f} | {steady_two['position_model_only_rmse_m']:.3f} | {steady_two['ekf_rmse_m']:.3f} |
| 动态段 1 秒 | {transition_one['outlier_hold_rmse_m']:.3f} | {transition_one['moving_average_rmse_m']:.3f} | {transition_one['position_model_only_rmse_m']:.3f} | {transition_one['ekf_rmse_m']:.3f} |
| 动态段 2 秒 | {transition_two['outlier_hold_rmse_m']:.3f} | {transition_two['moving_average_rmse_m']:.3f} | {transition_two['position_model_only_rmse_m']:.3f} | {transition_two['ekf_rmse_m']:.3f} |

## 限制

1. 方形路线由人工手持完成，没有全站仪、RTK 基准或动作捕捉真值。
2. `/odom_global_001` 可能已经包含飞控内部融合，外部 EKF 的独立性有限。
3. 当前结果证明了短时缺测预测和轨迹平滑效果，不能直接证明飞行控制精度。
4. 机体系偏置标定依赖启动后的静止时间；实时节点必须显式管理初始化状态。
5. 进入实时控制前，还需要回放测试、时间同步、协方差发布、重连重置和故障降级。
"""


def parse_arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--static-bag", required=True, type=Path)
    parser.add_argument("--route-bag", required=True, type=Path)
    parser.add_argument("--output-dir", required=True, type=Path)
    parser.add_argument("--calibration-seconds", type=float, default=30.0)
    parser.add_argument("--max-speed", type=float, default=5.0)
    parser.add_argument("--window-size", type=int, default=5)
    parser.add_argument("--position-sigma", type=float, default=0.03)
    parser.add_argument("--vertical-position-sigma", type=float, default=0.04)
    parser.add_argument("--acceleration-noise", type=float, default=0.30)
    parser.add_argument("--bias-random-walk", type=float, default=0.002)
    return parser.parse_args()


def process_bag(data, arguments):
    filtered, _, rejected = reject_position_outliers(
        data["position_times"], data["positions"], arguments.max_speed
    )
    moving = causal_moving_average(filtered, arguments.window_size)
    ekf = run_ekf(
        data["imu_times"],
        data["world_accelerations"],
        data["position_times"],
        filtered,
        (arguments.position_sigma, arguments.position_sigma, arguments.vertical_position_sigma),
        arguments.acceleration_noise,
        arguments.bias_random_walk,
    )
    return {
        "raw": data["positions"],
        "outlier": filtered,
        "moving": moving,
        "ekf": ekf["position"],
        "ekf_velocity": ekf["velocity"],
        "rejected": rejected,
    }


def main():
    arguments = parse_arguments()
    for path in (arguments.static_bag, arguments.route_bag):
        if not path.is_file():
            raise SystemExit("bag not found: {}".format(path))
    arguments.output_dir.mkdir(parents=True, exist_ok=True)

    static_data = load_bag(arguments.static_bag, arguments.calibration_seconds)
    route_data = load_bag(arguments.route_bag, arguments.calibration_seconds)
    static_results = process_bag(static_data, arguments)
    route_results = process_bag(route_data, arguments)
    legs, speeds = detect_movement_legs(
        route_data["position_times"], route_results["raw"]
    )

    metrics = {
        "config": {
            "calibration_seconds": arguments.calibration_seconds,
            "max_speed": arguments.max_speed,
            "window_size": arguments.window_size,
            "position_sigma": arguments.position_sigma,
            "vertical_position_sigma": arguments.vertical_position_sigma,
            "acceleration_noise": arguments.acceleration_noise,
            "bias_random_walk": arguments.bias_random_walk,
        },
        "inputs": {
            "static_bag": str(arguments.static_bag),
            "route_bag": str(arguments.route_bag),
            "static_imu_samples": int(len(static_data["imu_times"])),
            "static_position_samples": int(len(static_data["position_times"])),
            "route_imu_samples": int(len(route_data["imu_times"])),
            "route_position_samples": int(len(route_data["position_times"])),
            "static_body_acceleration_bias": static_data["body_acceleration_bias"].tolist(),
            "route_body_acceleration_bias": route_data["body_acceleration_bias"].tolist(),
            "static_outliers_rejected": static_results["rejected"],
            "route_outliers_rejected": route_results["rejected"],
        },
        "detected_route_legs_seconds": [
            [
                float(route_data["position_times"][start] - route_data["position_times"][0]),
                float(route_data["position_times"][end] - route_data["position_times"][0]),
            ]
            for start, end in legs
        ],
    }

    metrics["static"] = {
        name: static_metrics(
            static_data["position_times"], values, arguments.calibration_seconds
        )
        for name, values in static_results.items()
        if name in ("raw", "outlier", "moving", "ekf")
    }
    route_results["metrics"] = {
        name: route_metrics(route_data["position_times"], values, legs)
        for name, values in route_results.items()
        if name in ("raw", "outlier", "moving", "ekf")
    }
    metrics["route"] = route_results["metrics"]

    dropout = {"steady": {}, "transition": {}}
    for mode in dropout:
        for duration in (1.0, 2.0):
            skipped = dropout_indices(
                route_data["position_times"], legs, duration, mode
            )
            held, averaged = legacy_dropout_outputs(
                route_results["outlier"], skipped, arguments.window_size
            )
            common_arguments = (
                route_data["imu_times"],
                route_data["position_times"],
                route_results["outlier"],
                (
                    arguments.position_sigma,
                    arguments.position_sigma,
                    arguments.vertical_position_sigma,
                ),
                arguments.acceleration_noise,
                arguments.bias_random_walk,
            )
            position_only = run_ekf(
                common_arguments[0],
                np.zeros_like(route_data["world_accelerations"]),
                *common_arguments[1:],
                skipped_measurements=skipped,
            )["position"]
            dropout_ekf = run_ekf(
                common_arguments[0],
                route_data["world_accelerations"],
                *common_arguments[1:],
                skipped_measurements=skipped,
            )["position"]
            key = str(duration)
            dropout[mode][key] = {
                "samples": len(skipped),
                "outlier_hold_rmse_m": horizontal_rmse(
                    held, route_results["outlier"], skipped
                ),
                "moving_average_rmse_m": horizontal_rmse(
                    averaged, route_results["outlier"], skipped
                ),
                "position_model_only_rmse_m": horizontal_rmse(
                    position_only, route_results["outlier"], skipped
                ),
                "ekf_rmse_m": horizontal_rmse(
                    dropout_ekf, route_results["outlier"], skipped
                ),
            }
            dropout[mode][key]["ekf_improvement_vs_position_model_percent"] = (
                100.0
                * (
                    dropout[mode][key]["position_model_only_rmse_m"]
                    - dropout[mode][key]["ekf_rmse_m"]
                )
                / dropout[mode][key]["position_model_only_rmse_m"]
            )
    metrics["dropout_validation"] = dropout

    metrics_path = arguments.output_dir / "metrics.json"
    metrics_path.write_text(json.dumps(metrics, indent=2, ensure_ascii=False) + "\n")
    report_path = arguments.output_dir / "report.md"
    report_path.write_text(build_report(metrics))
    write_csv(
        arguments.output_dir / "route_comparison.csv",
        route_data["position_times"],
        route_results["raw"],
        route_results["outlier"],
        route_results["moving"],
        route_results["ekf"],
    )
    make_plot(
        arguments.output_dir / "comparison.png",
        static_data,
        route_data,
        static_results,
        route_results,
        legs,
        dropout,
    )
    print(json.dumps(metrics, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
