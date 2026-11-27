"""Recreate the two Chinese simulation figures from archived seed-level RMSEs."""
import csv
import math
from pathlib import Path
import statistics
import sys

import matplotlib as mpl
mpl.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager, ticker
from matplotlib.lines import Line2D

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[2]
QA = OUT / "qa"
QA.mkdir(exist_ok=True)
SKILL_SCRIPTS = Path.home() / ".codex/skills/nature-figure/scripts"
sys.path.insert(0, str(SKILL_SCRIPTS))
from audit_panel_alignment import require_matplotlib_panel_alignment

for font in ("Microsoft YaHei", "Noto Sans CJK SC", "SimHei"):
    try:
        font_manager.findfont(font, fallback_to_default=False)
        break
    except ValueError:
        continue
else:
    raise RuntimeError("Install a Chinese sans-serif font to render labels.")
mpl.rcParams.update({"font.family": font, "font.size": 8, "pdf.fonttype": 42,
                     "svg.fonttype": "none", "axes.unicode_minus": False,
                     "axes.spines.top": False, "axes.spines.right": False,
                     "axes.spines.left": False, "axes.edgecolor": "#72808b",
                     "axes.linewidth": .65, "text.color": "#202932",
                     "axes.labelcolor": "#202932", "xtick.color": "#35414b",
                     "ytick.color": "#35414b", "legend.frameon": False})

STYLE = {"legacy": ("#536470", "s", "九状态 KF"),
         "eskf": ("#176b99", "o", "完整 ESKF"),
         "no_gate": ("#a75c21", "^", "关闭创新门限"),
         "fixed": ("#a75c21", "^", "固定陀螺仪偏置")}
KEY = {"legacy_kf": "legacy", "eskf": "eskf", "legacy": "legacy",
       "eskf_fixed_bg": "fixed", "eskf_no_nis_gate": "no_gate"}
source_data = []


class Batch:
    def __init__(self, folder):
        with (folder / "per_run_metrics.csv").open(encoding="utf-8-sig") as f:
            self.rows = list(csv.DictReader(f))
        with (folder / "summary.csv").open(encoding="utf-8-sig") as f:
            self.published = {(r["scenario"], r["method"], r["window"]): r
                              for r in csv.DictReader(f)}
        self.source = str((folder / "per_run_metrics.csv").relative_to(ROOT))

    def value(self, scenario, method, window, metric, scale):
        selected = [r for r in self.rows if
                    (r["scenario"], r["method"], r["window"]) == (scenario, method, window)]
        assert len(selected) == len({r["seed"] for r in selected}) == 20
        values = [float(r[metric]) for r in selected]
        mean, sd = statistics.mean(values), statistics.stdev(values)
        published = self.published[scenario, method, window]
        for stat, value in (("mean", mean), ("std", sd)):
            assert math.isclose(value, float(published[f"{metric}_{stat}"]),
                                abs_tol=1e-10, rel_tol=1e-10)
        mean, sd = mean * scale, sd * scale
        source_data.append([self.source, scenario, method, window, metric, scale, 20, mean, sd])
        return mean, sd


def points(ax, batch, cases, methods, metric, scale, xlabel, labels=True):
    offsets = [-.135, .135] if len(methods) == 2 else [-.225, 0, .225]
    for index, (_, scenario, window) in enumerate(cases):
        for offset, method in zip(offsets, methods):
            mean, sd = batch.value(scenario, method, window, metric, scale)
            color, marker, _ = STYLE[KEY[method]]
            ax.errorbar(mean, index + offset, xerr=sd, fmt=marker, color=color,
                        markerfacecolor="white" if KEY[method] != "eskf" else color,
                        markeredgewidth=.95, markersize=4.2, elinewidth=.85,
                        linestyle="none", capsize=2.0, zorder=3)
    ax.set(ylim=(len(cases)-.48, -.48), xlabel=xlabel)
    ax.set_yticks(range(len(cases)), [c[0] for c in cases] if labels else [])
    ax.tick_params(axis="y", length=0, pad=5)
    ax.tick_params(axis="x", length=2.8, pad=4)
    ax.grid(axis="x", color="#dadee0", linewidth=.55, zorder=0)
    ax.set_axisbelow(True)
    for row in range(len(cases)-1):
        ax.axhline(row+.5, color="#e2e5e7", linewidth=.45, zorder=0)


def layout(height, left, gap):
    fig, axes = plt.subplots(1, 2, figsize=(183/25.4, height/25.4))
    fig.subplots_adjust(left=left, right=.977, top=.74, bottom=.17, wspace=gap)
    return fig, axes


def finish(fig, axes, headings, methods, stem):
    for ax, (letter, title) in zip(axes, headings):
        ax.text(0, 1.06, letter, transform=ax.transAxes, weight="bold", fontsize=10,
                va="baseline", ha="left", gid=f"panel-{letter}")
        ax.text(.115, 1.06, title, transform=ax.transAxes, weight="bold",
                va="baseline", ha="left", fontsize=9)
    handles = [Line2D([], [], marker=STYLE[m][1], color=STYLE[m][0],
                      markerfacecolor=STYLE[m][0] if m == "eskf" else "white",
                      markersize=4.5, linestyle="none", label=STYLE[m][2]) for m in methods]
    fig.legend(handles=handles, loc="upper center", bbox_to_anchor=(.465,.986),
               ncol=3, handletextpad=.25, columnspacing=1.55, fontsize=8)
    fig.text(.977,.93, "均值 ± SD，n = 20", ha="right", va="center", fontsize=7.6)
    fig.canvas.draw()
    require_matplotlib_panel_alignment(fig, json_out=QA / f"{stem}_alignment.json")
    fig.savefig(OUT / f"{stem}.pdf", facecolor="white")
    fig.savefig(OUT / f"{stem}.svg", facecolor="white")
    fig.savefig(OUT / f"{stem}.png", dpi=600, facecolor="white")
    plt.close(fig)


def main():
    baseline = Batch(ROOT / "analysis/simulation_20261111/batch_v1")
    bias = Batch(ROOT / "analysis/bias_mechanism_20261111/test_v1")
    fig, (a,b) = layout(102,.158,.55)
    cases = [("正常直线","straight","full"), ("正常转弯","turn","full"),
             ("姿态漂移","attitude_drift","full"), ("缺测 0.5 s","dropout_0.5s","challenge"),
             ("缺测 1 s","dropout_1s","challenge"), ("缺测 2 s","dropout_2s","challenge"),
             ("位置跳点","spikes","challenge")]
    points(a, baseline, cases, ["legacy_kf","eskf"], "horizontal_rmse_m",100,"水平位置 RMSE（cm）")
    cases = [("全程","spikes","full"), ("跳点期间","spikes","challenge"),
             ("恢复期间","spikes","recovery")]
    points(b, baseline, cases, ["legacy_kf","eskf","eskf_no_nis_gate"],
           "horizontal_rmse_m",100,"水平位置 RMSE（cm）")
    max_x = math.ceil(max(a.get_xlim()[1], b.get_xlim()[1]))
    for ax in (a,b):
        ax.set_xlim(0,max_x)
        ax.xaxis.set_major_locator(ticker.MultipleLocator(2))
    finish(fig,(a,b),[("a","七种仿真工况"),("b","跳点工况的门限消融")],
           ["legacy","eskf","no_gate"],"simulation_conditions")

    cases = [("较缓运动 · 恒偏置","mild_constant","late"),
             ("较强运动 · 恒偏置","dynamic_constant","late"),
             ("较强运动 · 变偏置","dynamic_drift","late"),
             ("变偏置＋缺测 1 s","dynamic_drift_drop1","late"),
             ("变偏置＋缺测 2 s","dynamic_drift_drop2","late"),
             ("高质量外部姿态","reference_attitude_drift","late")]
    fig,(a,b) = layout(105,.205,.25)
    methods = ["legacy","eskf","eskf_fixed_bg"]
    points(a,bias,cases,methods,"horizontal_rmse_m",100,"水平位置 RMSE（cm，对数刻度）")
    points(b,bias,cases,methods,"attitude_rmse_deg",1,"姿态旋转角 RMSE（°）",labels=False)
    # All mean ± SD endpoints must lie on the positive half-axis.
    if any(row[-2] - row[-1] <= 0 for row in source_data
           if row[0] == bias.source and row[4] == "horizontal_rmse_m"):
        raise ValueError("Nonpositive endpoint in logarithmic position-error panel")
    a.set_xscale("log")
    a.set_xlim(1,70)
    a.set_xticks([1,2,5,10,20,50],["1","2","5","10","20","50"])
    a.xaxis.set_minor_locator(ticker.NullLocator())
    b.set_xlim(0,6.25)
    b.set_xticks([0,1,2,3,4,5,6])
    finish(fig,(a,b),[("a","后期位置误差"),("b","后期姿态误差")],
           ["legacy","eskf","fixed"],"bias_ablation")
    with (OUT/"plot_values.csv").open("w",encoding="utf-8-sig",newline="") as f:
        writer=csv.writer(f)
        writer.writerow(["source","scenario","method","window","metric","unit_scale","n","mean","sample_sd"])
        writer.writerows(source_data)
    print(f"Validated {len(source_data)} plotted values and sample SDs from seed-level data.")


if __name__ == "__main__":
    main()
