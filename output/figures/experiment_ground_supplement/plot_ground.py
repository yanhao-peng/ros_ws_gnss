"""Render the handheld route and static replay, and export the onboard check."""

import csv
import hashlib
import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager


OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[2]
GROUND = ROOT / "analysis/ekf_live_ground_20260920/metrics.json"
STATIC = ROOT / "analysis/eskf_20261022/results/live_static/metrics.json"
ONLINE = ROOT / "analysis/eskf_20261022/results/live_check.txt"
AUDIT_TOOLS = Path.home() / ".codex/skills/nature-figure/scripts"


def read_sources():
    route = json.loads(GROUND.read_text(encoding="utf-8-sig"))
    static = json.loads(STATIC.read_text(encoding="utf-8-sig"))
    online_text = ONLINE.read_text(encoding="utf-8-sig")
    online, _ = json.JSONDecoder().raw_decode(online_text[online_text.index("{"):])
    return route, static, online


def prepare(route, static, online):
    groups = [
        ("raw", "原始位置"), ("outlier_hold", "野值保持"),
        ("moving_average", "五点移动平均"), ("realtime_ekf", "九状态 KF"),
    ]
    route_values = [
        (label, 100 * route["comparison"][key]["cross_track_rms_m"])
        for key, label in groups
    ]
    static_values = [
        (label, 100 * static["estimators"][key]["velocity_rms_mps"])
        for key, label in [("legacy_kf", "九状态 KF"), ("eskf", "完整 ESKF")]
    ]
    rows = [("a", label, "cross_track_rms", v, "cm", GROUND.relative_to(ROOT).as_posix())
            for label, v in route_values]
    rows += [("b", label, "velocity_rms", v, "cm/s", STATIC.relative_to(ROOT).as_posix())
             for label, v in static_values]
    for key, value, unit in [
        ("output_count", online["output_count"], "count"),
        ("received_rate", online["output_rate_hz"], "Hz"),
        ("resets", online["status"]["resets"], "count"),
        ("numerical_faults", online["status"]["numerical_faults"], "count"),
        ("invalid_outputs", online["invalid_outputs"], "count"),
    ]:
        rows.append(("online_check", "完整 ESKF", key, value, unit, ONLINE.relative_to(ROOT).as_posix()))
    with (OUT / "source_data.csv").open("w", encoding="utf-8-sig", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(["panel", "series", "metric", "value", "unit", "source"])
        writer.writerows(rows)
    return route_values, static_values


def plot_panel(ax, items, colors, xmax, ticks, label, digits):
    ys = [0.6, 1.6, 2.6, 3.6] if len(items) == 4 else [1.1, 3.1]
    for y, (_, value), color in zip(ys, items, colors):
        ax.barh(y, value, height=0.45, color=color, zorder=2)
        ax.annotate(f"{value:.{digits}f}", (value, y), xytext=(4, 0),
                    textcoords="offset points", va="center", color="#263a48")
    ax.set(yticks=ys, yticklabels=[name for name, _ in items], xlim=(0, xmax),
           xticks=ticks, ylim=(4.22, 0), xlabel=label)
    ax.grid(axis="x", color="#e1e6e8", lw=0.55)
    ax.set_axisbelow(True)
    ax.tick_params(axis="y", length=0, pad=4)
    ax.tick_params(axis="x", length=2.3, width=0.6)


def draw(route_values, static_values, online):
    font_manager.findfont("Microsoft YaHei", fallback_to_default=False)
    plt.rcParams.update({
        "font.family": "sans-serif", "font.sans-serif": ["Microsoft YaHei", "Arial", "DejaVu Sans"],
        "font.size": 8, "axes.titlesize": 9,
        "axes.titlepad": 9, "axes.labelsize": 8, "axes.labelpad": 5,
        "pdf.fonttype": 42, "svg.fonttype": "none", "axes.unicode_minus": False,
        "axes.spines.top": False, "axes.spines.right": False, "axes.spines.left": False,
        "axes.linewidth": 0.6, "axes.edgecolor": "#7c8b93", "axes.labelcolor": "#263a48",
        "xtick.color": "#43535e", "ytick.color": "#43535e",
    })
    fig, (a, b) = plt.subplots(1, 2, figsize=(183 / 25.4, 72 / 25.4))
    fig.subplots_adjust(left=0.128, right=0.974, bottom=0.345, top=0.86, wspace=0.65)
    plot_panel(a, route_values, ["#85929c", "#85929c", "#85929c", "#476e89"],
               40, [0, 10, 20, 30, 40], "直线横向偏离 RMS（cm）", 2)
    plot_panel(b, static_values, ["#476e89", "#168173"], 2.05,
               [0, 0.5, 1, 1.5, 2], "静态三维速度 RMS（cm/s）", 3)
    a.set_title("a   11 m 手持直线路线", loc="left", weight="bold")
    b.set_title("b   静止录包重放", loc="left", weight="bold")
    check_text = (
        f"树莓派静止验收（45 s）    输出 {online['output_count']:,} 条"
        f"　·　接收频率 {online['output_rate_hz']:.2f} Hz"
        f"　·　运行重置 {online['status']['resets']} 次"
        f"　·　数值故障 {online['status']['numerical_faults']} 次"
    )
    fig.text(0.5, 0.055, check_text, ha="center", va="center", color="#425764", fontsize=8)
    fig.canvas.draw()
    sys.path.insert(0, str(AUDIT_TOOLS))
    from audit_panel_alignment import require_matplotlib_panel_alignment
    require_matplotlib_panel_alignment(fig, json_out=OUT / "alignment.json")
    fig.savefig(OUT / "ground_measurements.png", dpi=600, facecolor="white")
    fig.savefig(OUT / "ground_measurements.pdf", facecolor="white")
    fig.savefig(OUT / "ground_measurements.svg", facecolor="white")
    plt.close(fig)


def main():
    route, static, online = read_sources()
    assert route["counts"] == {"position": 771, "ekf": 15423}
    assert static["analysis_start_seconds"] == 35 and static["duration_seconds"] > 99
    assert online["output_count"] == 9010 and online["status"]["resets"] == 0
    draw(*prepare(route, static, online), online)
    files = (GROUND, STATIC, ONLINE)
    checksums = {f.relative_to(ROOT).as_posix(): hashlib.sha256(f.read_bytes()).hexdigest() for f in files}
    (OUT / "input_sha256.json").write_text(json.dumps(checksums, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
