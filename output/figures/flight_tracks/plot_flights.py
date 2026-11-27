"""Plot completed A/B/C square routes from archived FCU positions."""

import csv
import io
import json
import sys
import zipfile
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[2] / "analysis"
A = ROOT / "outdoor_resume_20261118"
B = ROOT / "outdoor_resume_20261119"
C = ROOT / "onsite_prepare_20261111"


def rows(file):
    return list(csv.DictReader(file))


def read_table(path):
    with path.open(encoding="utf-8-sig", newline="") as file:
        return rows(file)


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def points(table, time_key, keys):
    return np.array([[float(row[k]) for k in (time_key, *keys)] for row in table])


def scored_positions(positions, errors, time_key, expected_count):
    # Both original tables were exported from the same FCU messages.
    score_times = {float(row[time_key]) for row in errors}
    selected = positions[np.isin(positions[:, 0], list(score_times))].copy()
    assert len(selected) == len(errors) == expected_count
    return selected


def load_flights():
    if (OUT / "relative_targets.json").is_file():
        commands = read_json(OUT / "relative_targets.json")
        source = read_table(OUT / "flight_tracks.csv")
        methods = {"A": "原飞控", "B": "九状态 KF", "C1": "完整 ESKF",
                   "C2": "完整 ESKF", "C3": "完整 ESKF"}
        return [(label, method, points([r for r in source if r["flight"] == label],
                 "route_time_s", ("fcu_x_relative_m", "fcu_y_relative_m", "fcu_z_relative_m")),
                 commands[label]) for label, method in methods.items()]
    flights = []
    with zipfile.ZipFile(A / "A_plot_data.zip") as archive:
        def table(name):
            with archive.open(name) as raw:
                return rows(io.TextIOWrapper(raw, encoding="utf-8-sig"))

        pos = points(table("fcu_position.csv"), "time_s",
                     ("relative_x_m", "relative_y_m", "relative_z_m"))
        score = json.loads(archive.read("route_score.json"))
        pos = scored_positions(pos, table("route_errors.csv"), "time_s", score["scored_samples"])
    meta = read_json(next((A / "A_verified_backup").glob("paper_flight_A_*/experiment.json")))
    flights.append(("A", "原飞控", pos, meta))

    directory = B / "B_v8_plot_csv"
    pos = points(read_table(directory / "position_fcu.csv"), "bag_time_s", ("x_m", "y_m", "z_m"))
    score = read_json(directory / "route_score.json")
    pos = scored_positions(pos, read_table(directory / "route_errors.csv"), "bag_time_s", score["scored_samples"])
    meta = read_json(next((B / "B_v8_verified").glob("paper_flight_B_*/experiment.json")))
    pos[:, 1:] -= meta["origin_map_m"]
    flights.append(("B", "九状态 KF", pos, meta))

    for i, run in enumerate(sorted(C.glob("eskf_flight_*/trajectory.csv")), 1):
        legs = read_json(run.with_name("flight_summary.json"))["legs"]
        pos = points(read_table(run), "t_s", ("fcu_x_relative_m", "fcu_y_relative_m", "fcu_z_relative_m"))
        window = (pos[:, 0] >= legs[0]["command_at_s"]) & (pos[:, 0] < legs[-1]["interval_end_s"])
        flights.append((f"C{i}", "完整 ESKF", pos[window], read_json(run.with_name("experiment.json"))))
    assert len(flights) == 5
    for _, _, pos, _ in flights:
        assert np.isfinite(pos).all() and (np.diff(pos[:, 0]) > 0).all()
        pos[:, 0] -= pos[0, 0]
    return flights


def draw(flights):
    plt.rcParams.update({
        "font.family": "sans-serif", "font.sans-serif": ["Microsoft YaHei", "Arial", "DejaVu Sans"],
        "font.size": 8,
        "pdf.fonttype": 42, "svg.fonttype": "none", "axes.unicode_minus": False,
        "axes.spines.right": False, "axes.spines.top": False,
        "axes.edgecolor": "#73808a", "axes.labelcolor": "#263a48",
        "xtick.color": "#43535e", "ytick.color": "#43535e", "axes.linewidth": 0.65,
    })
    actual, reference = "#006f82", "#9c581c"
    fig, axes = plt.subplots(2, 5, figsize=(183/25.4, 95/25.4),
                             gridspec_kw={"height_ratios": [1, 0.61]})
    fig.subplots_adjust(left=0.105, right=0.982, top=0.80, bottom=0.18, wspace=0.22, hspace=0.55)
    handles = [Line2D([], [], color=actual, linewidth=1.6, label="飞控局部位置"),
               Line2D([], [], color=reference, linewidth=1.1, linestyle="--", label="指令航线 / 目标高度")]
    fig.legend(handles=handles, loc="upper center", bbox_to_anchor=(0.54, 0.985), ncol=2, frameon=False)
    heights = np.concatenate([f[2][:, 3] for f in flights])
    zmin = min(0.70, np.floor(heights.min()*10)/10)
    zmax = max(1.15, np.ceil(heights.max()*10)/10)
    xmax = np.ceil(max(f[2][-1, 0] for f in flights))
    with (OUT / "flight_tracks.csv").open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["flight", "route_time_s", "fcu_x_relative_m", "fcu_y_relative_m",
                         "fcu_z_relative_m", "target_height_relative_m"])
        for column, (label, method, pos, meta) in enumerate(flights):
            targets = np.asarray(meta["targets_map_m"]) - meta["origin_map_m"]
            assert np.allclose(targets[:, 2], targets[0, 2])
            ax, az = axes[:, column]
            ax.set_title(f"{label}  {method}", fontsize=8, fontweight="bold", pad=7)
            assert np.all((pos[:, 1:3] >= -0.55) & (pos[:, 1:3] <= 5.55))
            ax.plot(pos[:, 1], pos[:, 2], color=actual, linewidth=1.3)
            ax.plot(*targets[:, :2].T, color=reference, linestyle="--", linewidth=0.95)
            ax.set(xlim=(-0.55, 5.55), ylim=(-0.55, 5.55), xticks=[0, 2.5, 5], yticks=[0, 2.5, 5],
                   aspect="equal", adjustable="box")
            az.plot(pos[:, 0], pos[:, 3], color=actual, linewidth=1.2)
            az.hlines(targets[0, 2], pos[0, 0], pos[-1, 0], color=reference, linestyle="--", linewidth=0.95)
            az.set(xlim=(0, xmax), ylim=(zmin, zmax), xticks=[0, 10, 20, 30],
                   yticks=[0.8, 1.0, 1.2])
            if column:
                ax.tick_params(labelleft=False)
                az.tick_params(labelleft=False)
            else:
                ax.set_ylabel("相对 y（m）")
                az.set_ylabel("相对高度（m）")
            for item in (ax, az):
                item.tick_params(length=2.5, width=0.65)
            for sample in pos:
                writer.writerow([label, *sample, targets[0, 2]])
    fig.text(0.5435, 0.410, "相对 x（m）", ha="center", color="#263a48", fontsize=8)
    fig.text(0.5435, 0.038, "航段时间（s）", ha="center", color="#263a48", fontsize=8)
    auditor = Path.home() / ".codex/skills/nature-figure/scripts"
    if auditor.is_dir():
        sys.path.insert(0, str(auditor))
        from audit_panel_alignment import require_matplotlib_panel_alignment
        require_matplotlib_panel_alignment(fig, json_out=OUT / "alignment.json")
    fig.savefig(OUT / "flight_tracks.pdf", facecolor="white")
    fig.savefig(OUT / "flight_tracks.svg", facecolor="white")
    fig.savefig(OUT / "flight_tracks.png", dpi=600, facecolor="white")
    plt.close(fig)


if __name__ == "__main__":
    draw(load_flights())
