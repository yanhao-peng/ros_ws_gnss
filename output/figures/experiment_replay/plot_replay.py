"""Plot the archived flight and static position-dropout replays."""

import csv
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D

OUT = Path(__file__).resolve().parent
ANALYSIS = OUT.parents[2] / "analysis"
HISTORICAL = ANALYSIS / "new_flight_comparison_20261111"
CURRENT = ANALYSIS / "outdoor_resume_20261119/B_v8_held_out_replay"
EARLY = ANALYSIS / "real_replay_20261111/results"
DURATIONS = (0.5, 1.0, 2.0)
METHODS = {
    "legacy": ("九状态 KF", "#4d5763", "s", "--"),
    "eskf_fixed_bg": ("固定陀螺仪偏置 ESKF", "#9c581c", "^", ":"),
    "eskf": ("完整 ESKF", "#006f82", "o", "-"),
}
OFFSETS = (-0.20, 0.0, 0.20)
COMPONENTS = (("spatial", "三维"), ("horizontal", "水平"), ("vertical", "垂直"))


def read_csv(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def write_csv(filename, header, rows):
    with (OUT / filename).open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(header)
        writer.writerows(rows)


def values(rows, duration, method, component):
    return np.array([100 * float(row[f"{component}_rmse_m"]) for row in rows
                     if row["method"] == method and float(row["duration_s"]) == duration])


def apply_style():
    plt.rcParams.update({
        "font.family": "sans-serif", "font.sans-serif": ["Microsoft YaHei", "Arial", "DejaVu Sans"],
        "font.size": 8, "pdf.fonttype": 42, "svg.fonttype": "none",
        "axes.unicode_minus": False, "axes.spines.top": False, "axes.spines.right": False,
        "axes.linewidth": 0.65, "axes.edgecolor": "#72808a", "axes.labelcolor": "#263a48",
        "xtick.color": "#43535e", "ytick.color": "#43535e",
    })


def legend(fig):
    handles = [Line2D([], [], color=color, marker=marker, linestyle=line,
                      linewidth=1.1, markersize=4, label=label)
               for label, color, marker, line in METHODS.values()]
    fig.legend(handles=handles, loc="upper center", bbox_to_anchor=(0.53, 0.985),
               ncol=3, frameon=False, columnspacing=1.6, handlelength=1.8)


def panel(ax, letter, title):
    ax.set_title(f"{letter}   {title}", loc="left", fontsize=8, fontweight="bold", pad=6)
    ax.set_axisbelow(True)
    ax.grid(axis="y", color="#e3e9ec", linewidth=0.55)
    ax.tick_params(width=0.65, length=2.5)


def save(fig, name):
    auditor = Path.home() / ".codex/skills/nature-figure/scripts"
    if auditor.is_dir():
        sys.path.insert(0, str(auditor))
        from audit_panel_alignment import require_matplotlib_panel_alignment
        require_matplotlib_panel_alignment(fig, json_out=OUT / f"{name}.alignment.json")
    fig.savefig(OUT / (name + ".pdf"), facecolor="white")
    fig.savefig(OUT / (name + ".svg"), facecolor="white")
    fig.savefig(OUT / (name + ".png"), dpi=600, facecolor="white")
    plt.close(fig)


def plot_flight_replay():
    history = [r for r in read_csv(HISTORICAL / "per_flight_metrics.csv") if r["period"] == "held_out"]
    run = json.loads((CURRENT / "runs/flight1.json").read_text(encoding="utf-8"))
    recent = [r for r in run["windows"] if r["period"] == "held_out"]
    summaries = ([r for r in read_csv(HISTORICAL / "summary.csv") if r["period"] == "held_out"],
                 read_csv(CURRENT / "held_out_summary.csv"))
    assert len(history) == 27 and len(recent) == 36
    assert all(float(r["minimum_common_coverage"]) == 1 for r in history)
    assert all(float(r["common_coverage"]) == 1 for r in recent)

    fields = [f"{key}_rmse_m" for key, _ in COMPONENTS]
    write_csv("flight_replay_source.csv",
              ["batch", "replicate_type", "replicate", "duration_s", "method",
               *(f"{key}_rmse_cm" for key, _ in COMPONENTS)],
              ((batch, unit, r[unit], r["duration_s"], r["method"], *(100*float(r[k]) for k in fields))
               for batch, unit, records in (("historical_eskf", "flight", history), ("dynamic_kf", "leg", recent))
               for r in records))

    fig, axes = plt.subplots(2, 3, figsize=(183/25.4, 105/25.4))
    fig.subplots_adjust(left=0.12, right=0.985, top=0.83, bottom=0.13, hspace=0.60, wspace=0.33)
    legend(fig)
    x = np.array(DURATIONS)
    for col, (comp, component_label) in enumerate(COMPONENTS):
        for row, (records, n, batch) in enumerate(((history, 3, "ESKF 反馈"),
                                                    (recent, 4, "动态 KF 反馈"))):
            ax = axes[row, col]
            extent = 0
            for i, (method, (_, color, marker, style)) in enumerate(METHODS.items()):
                xm = x + 0.5 * OFFSETS[i]
                y = [values(records, duration, method, comp) for duration in DURATIONS]
                ymean = np.array([v.mean() for v in y])
                ysd = np.array([v.std(ddof=1) for v in y])
                extent = max(extent, *(v.max() for v in y), *(ymean + ysd if row == 0 else ymean))
                for k, duration in enumerate(DURATIONS):
                    reference = next(r for r in summaries[row]
                                     if r["method"] == method and float(r["duration_s"]) == duration)
                    assert len(y[k]) == n
                    suffix = "_mean" if row == 0 else ""
                    assert np.isclose(ymean[k], 100 * float(reference[f"{comp}_rmse_m{suffix}"]))
                    if row == 0:
                        assert np.isclose(ysd[k], 100 * float(reference[f"{comp}_rmse_m_std"]))
                    ax.scatter(xm[k] + np.linspace(-0.02, 0.02, n), y[k], s=11, color=color,
                               alpha=0.4, linewidths=0, zorder=3)
                ax.plot(xm, ymean, color=color, marker=marker, markersize=3.4,
                        linestyle=style, linewidth=1, zorder=4)
                if row == 0:
                    ax.errorbar(xm, ymean, yerr=ysd, fmt="none", color=color,
                                capsize=2, linewidth=0.75, zorder=5)
            panel(ax, "abcdef"[row * 3 + col], f"{batch} · {component_label}")
            ax.set(xlim=(0.31, 2.20), xticks=x, xticklabels=["0.5", "1", "2"])
            ax.set_ylim(0, max(extent * 1.07, (85, 85, 30)[col]))
            if row == 1:
                ax.set_xlabel("位置缺测时长（s）")
            if col == 0:
                ax.set_ylabel("预测代理 RMSE（cm）")
        limits = max(ax.get_ylim()[1] for ax in axes[:, col])
        for ax in axes[:, col]:
            ax.set_ylim(0, limits)
    save(fig, "flight_replay")


def plot_early_replay():
    records = read_csv(EARLY / "held_out_metrics.csv")
    assert len(records) == 12 and all(float(r["coverage"]) == 1 for r in records)
    write_csv("early_replay_source.csv", ["dataset", "method", "window_start_s", "window_end_s",
              "horizontal_proxy_rmse_cm", "vertical_proxy_rmse_cm", "scored_samples"], (
        (r["dataset"], r["method"], r["start_s"], r["end_s"],
         100*float(r["horizontal_prediction_proxy_rmse_m"]),
         100*float(r["vertical_prediction_proxy_rmse_m"]), r["scored_samples"]) for r in records))
    fig, axes = plt.subplots(2, 2, figsize=(183/25.4, 93/25.4))
    fig.subplots_adjust(left=0.13, right=0.983, top=0.81, bottom=0.14, hspace=0.65, wspace=0.25)
    legend(fig)
    x = np.arange(2)
    for row, (comp, component_label) in enumerate(COMPONENTS[1:]):
        for col, (dataset, label) in enumerate((("static", "静态录包"), ("flight", "动态重初始化"))):
            ax = axes[row, col]
            for i, (method, (_, color, marker, _)) in enumerate(METHODS.items()):
                pair = sorted((r for r in records if r["dataset"] == dataset and r["method"] == method),
                              key=lambda r: float(r["start_s"]))
                assert [round(float(r["end_s"]) - float(r["start_s"])) for r in pair] == [1, 2]
                errors = 100 * np.array([float(r[f"{comp}_prediction_proxy_rmse_m"]) for r in pair])
                assert np.all((errors > 0.19) & (errors < 120))
                ax.plot(x + OFFSETS[i], errors, color=color, marker=marker, markersize=5, linestyle="none")
            panel(ax, "abcd"[row * 2 + col], f"{label} · {component_label}")
            ax.set(yscale="log", ylim=(0.19, 120), yticks=[0.2, 1, 10, 100],
                   yticklabels=["0.2", "1", "10", "100"],
                   xlim=(-0.45, 1.45), xticks=x, xticklabels=["1", "2"])
            if col == 0:
                ax.set_ylabel("预测代理 RMSE（cm）")
            if row == 1:
                ax.set_xlabel("位置缺测时长（s）")
    save(fig, "early_replay")


if __name__ == "__main__":
    apply_style()
    plot_flight_replay()
    plot_early_replay()
