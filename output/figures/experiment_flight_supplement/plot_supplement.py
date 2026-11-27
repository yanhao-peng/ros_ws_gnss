"""Draw the supplementary historical ESKF square-route figure from archived data."""
import argparse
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
ARCHIVE = OUT.parents[2] / "analysis"
SRC = OUT / "source_data"
TEAL, BROWN, GREY = "#006f82", "#9c581c", "#53636D"
SKILLS = Path.home() / ".codex/skills/nature-figure/scripts"


def document(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def numeric(path, columns):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return np.array([[float(row[key]) for key in columns] for row in csv.DictReader(stream)])


def source(name, columns, values):
    np.savetxt(SRC / (name + ".csv"), values, delimiter=",", fmt="%.12g",
               header=",".join(columns), comments="")


def prepare():
    SRC.mkdir(exist_ok=True)
    hist = ARCHIVE / "outdoor_square_20261026/paper_figures_refined/source_data"
    route = numeric(hist / "route_errors.csv", ["t_recording_s", "leg", "horizontal_segment_distance_m", "altitude_error_m", "time_weight_s"])
    pos = numeric(hist / "eskf.csv", ["t_recording_s", "x_relative_m", "y_relative_m", "z_relative_m"])
    idx = np.searchsorted(pos[:, 0], route[:, 0])
    assert len(idx) == 6399 and np.array_equal(pos[idx, 0], route[:, 0])
    timing = document(hist / "flight_summary.json")["legs"][0]["command_at_s"]
    joined = np.column_stack((route[:, 0] - timing, pos[idx, 1:], route[:, 1:]))
    source("historical_square", ["route_time_s","x_m","y_m","z_m","leg","horizontal_distance_m","height_error_m","time_weight_s"], joined)
    meta = document(hist / "experiment.json")
    source("historical_reference", ["x_m","y_m","z_m"], np.array(meta["targets_map_m"]) - meta["origin_map_m"])

def values(name):
    return np.loadtxt(SRC / (name + ".csv"), delimiter=",", skiprows=1, ndmin=2)


def panels():
    figure, axes = plt.subplots(1, 3, figsize=(183/25.4, 66/25.4))
    figure.subplots_adjust(left=.096, right=.985, bottom=.24, top=.77, wspace=.51)
    for ax in axes:
        ax.tick_params(length=3, width=.65, pad=2)
    return figure, axes


def panel_title(axis, text):
    axis.set_title(text, loc="left", fontsize=9, weight="bold", pad=9)


def save(figure, name):
    figure.canvas.draw()
    if SKILLS.is_dir():
        sys.path.insert(0, str(SKILLS))
        from audit_panel_alignment import require_matplotlib_panel_alignment
        require_matplotlib_panel_alignment(figure, json_out=OUT / (name+".alignment.json"))
    figure.savefig(OUT / f"{name}.pdf", facecolor="white")
    figure.savefig(OUT / f"{name}.svg", facecolor="white")
    figure.savefig(OUT / f"{name}.png", dpi=600, facecolor="white")
    plt.close(figure)


def historic():
    data, target = values("historical_square"), values("historical_reference")
    t, x, y, _, leg, e_xy, e_z, weights = data.T
    rmse = 100 * np.sqrt(np.average(np.stack((e_xy**2, e_z**2)), weights=weights, axis=1))
    assert np.allclose(rmse, [4.69, 7.23], atol=.005)
    fig, (map_ax, horiz, vertical) = panels()
    panel_title(map_ax, "a    平面航迹")
    panel_title(horiz, "b    距当前航段的水平偏差")
    panel_title(vertical, "c    相对目标的高度偏差")
    map_ax.plot(x, y, lw=1.35, color=TEAL)
    map_ax.plot(target[:, 0], target[:, 1], ls="--", color=BROWN, lw=.85)
    # Equal axis scaling; use data limits so the three plot rectangles stay aligned.
    map_ax.set(xlim=(-.45, 5.45), ylim=(-.45, 5.45), xlabel="相对 x（m）", ylabel="相对 y（m）",
               xticks=[0, 2.5, 5], yticks=[0, 2.5, 5], aspect="equal", adjustable="datalim")
    for ax, err, label in [(horiz,e_xy,"水平偏差（cm）"), (vertical,e_z,"高度偏差（cm）")]:
        ax.plot(t, 100 * err, color=TEAL, lw=1.05)
        for k in np.flatnonzero(np.diff(leg)) + 1:
            ax.axvline(t[k], color="#bdc7cc", lw=.6, ls=":", zorder=0)
        ax.set(xlim=(0,32), xticks=[0,10,20,30], xlabel="航段时间（s）", ylabel=label)
    horiz.set(ylim=(0,22), yticks=[0,5,10,15,20])
    vertical.axhline(0, color=BROWN, ls="--", lw=.75, zorder=0)
    handles = [Line2D([],[],color=TEAL, lw=1.4,label="ESKF 记录"),
               Line2D([],[],color=BROWN, lw=.9,ls="--",label="指令参考"),
               Line2D([],[],color="#89969d", lw=.9,ls=":",label="航段切换")]
    fig.legend(handles=handles, loc="upper center", bbox_to_anchor=(.52,1.02), ncol=3,
               frameon=False, handlelength=2.3, columnspacing=2)
    save(fig, "historical_eskf_square")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--extract", action="store_true", help="regenerate figure data from local archives")
    if parser.parse_args().extract:
        prepare()
    plt.rcParams.update({"font.family":"sans-serif","font.sans-serif":["Microsoft YaHei","Noto Sans CJK SC","DejaVu Sans"],
                         "font.size":8,"pdf.fonttype":42,"svg.fonttype":"none","axes.unicode_minus":False,
                         "axes.spines.right":False,"axes.spines.top":False,"axes.linewidth":.65,
                         "axes.edgecolor":"#73808a","xtick.color":"#43535e","ytick.color":"#43535e",
                         "axes.labelcolor":"#263a48","axes.labelpad":4})
    historic()




