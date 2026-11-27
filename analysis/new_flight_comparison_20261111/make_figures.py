"""Recorded-flight prediction consistency; n=3 flights, mean +/- sample SD."""
import csv
from pathlib import Path
import sys
import numpy as np

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
sys.path.append(str(ROOT/'tmp/paper_plot_deps'))
sys.path.insert(0,str(Path.home()/'.codex/skills/nature-figure/scripts'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from audit_panel_alignment import require_matplotlib_panel_alignment

plt.rcParams.update({'font.family':'sans-serif','font.sans-serif':['Arial','DejaVu Sans'],
    'font.size':7.,'axes.labelsize':7.,'xtick.labelsize':6.5,'ytick.labelsize':6.5,
    'legend.fontsize':6.5,'pdf.fonttype':42,'svg.fonttype':'none',
    'axes.spines.top':False,'axes.spines.right':False,'axes.linewidth':.65,
    'lines.linewidth':.85,'savefig.facecolor':'white'})
METHODS=['legacy','eskf_fixed_bg','eskf']
LABELS={'legacy':'Legacy KF','eskf_fixed_bg':'Fixed-bias ESKF','eskf':'Full ESKF'}
COLORS={'legacy':'#6D7075','eskf_fixed_bg':'#88B7C9','eskf':'#20558A'}
MARKERS={'legacy':'s','eskf_fixed_bg':'^','eskf':'o'}


def draw(ax,rows,key,ylabel):
    groups=[0.,1.3,2.6]
    offsets=[-.26,0.,.26]
    for center,duration in zip(groups,(.5,1.,2.)):
        values=np.array([[float(next(r for r in rows if r['flight']==str(flight) and r['method']==method
            and float(r['duration_s'])==duration)[key])*100 for method in METHODS] for flight in (1,2,3)])
        for i in range(3):
            xs=np.array(offsets)+center+(i-1)*.025
            ax.plot(xs,values[i],color='#C9CDD2',lw=.6,zorder=1)
            for j,method in enumerate(METHODS):
                ax.scatter(xs[j],values[i,j],s=12,marker=MARKERS[method],facecolors='white',
                    edgecolors=COLORS[method],linewidths=.6,zorder=3)
        for j,method in enumerate(METHODS):
            ax.errorbar(center+offsets[j],values[:,j].mean(),yerr=values[:,j].std(ddof=1),
                fmt=MARKERS[method],markersize=4.,color=COLORS[method],
                elinewidth=1.,capsize=2.5,capthick=.8,zorder=4)
    ax.set_xticks(groups,['0.5','1','2'])
    ax.set_xlabel('Position gap (s)')
    ax.set_ylabel(ylabel)
    ax.set_xlim(-.55,3.15)
    ax.set_ylim(bottom=0.)
    ax.grid(axis='y',color='#E8EAED',lw=.45,zorder=0)
    ax.set_axisbelow(True)


def legend(fig):
    handles=[Line2D([],[],marker=MARKERS[m],color=COLORS[m],linestyle='none',markersize=4,label=LABELS[m]) for m in METHODS]
    fig.legend(handles=handles,loc='upper center',bbox_to_anchor=(.52,.99),ncol=3,
        frameon=False,columnspacing=1.3,handletextpad=.45)


def save(fig,name):
    path=HERE/'figures'/name
    fig.canvas.draw()
    require_matplotlib_panel_alignment(fig,json_out=str(path)+'.alignment.json',
        overlay_svg=str(path)+'.alignment.svg',tolerance_pt=1.5,gutter_tolerance_pt=1.5,strict=True)
    fig.savefig(str(path)+'.pdf')
    fig.savefig(str(path)+'.svg')
    fig.savefig(str(path)+'.png',dpi=300)
    fig.savefig(str(path)+'.tiff',dpi=600,pil_kwargs={'compression':'tiff_lzw'})
    plt.close(fig)


def main():
    with (HERE/'per_flight_metrics.csv').open(encoding='utf-8-sig') as f:
        rows=[r for r in csv.DictReader(f) if r['period']=='held_out']
    fig,ax=plt.subplots(figsize=(125/25.4,90/25.4))
    fig.subplots_adjust(left=.15,right=.98,bottom=.18,top=.84)
    draw(ax,rows,'spatial_rmse_m','3D prediction RMSE (cm)')
    legend(fig)
    save(fig,'spatial_prediction')
    fig,axes=plt.subplots(1,2,figsize=(180/25.4,82/25.4))
    fig.subplots_adjust(left=.085,right=.985,bottom=.20,top=.82,wspace=.35)
    for ax,key,label,panel in zip(axes,['horizontal_rmse_m','vertical_rmse_m'],
            ['Horizontal prediction RMSE (cm)','Vertical prediction RMSE (cm)'],['a','b']):
        draw(ax,rows,key,label)
        ax.text(-.14,1.04,panel,transform=ax.transAxes,fontweight='bold',fontsize=8.,ha='left',va='bottom')
    legend(fig)
    save(fig,'prediction_components')
    caption=('Each open point is one flight, averaging four independently replayed leg windows. '
        'Solid points and bars: mean and sample SD across three flights. Thin gray lines pair methods within flight. '
        'All flights and methods are retained. Reference: withheld flight-controller local position, not independent ground truth. '
        'No hypothesis tests were performed. Category/point offsets are for display only. '
        'Fixed-bias ESKF treats its calibrated gyro bias as deterministic; its covariance and diffusion are removed. '
        'Horizontal and vertical components are reported together to expose regressions.')
    (HERE/'figures/captions.txt').write_text(caption+'\n',encoding='utf-8')
    print('Created spatial and component figures.')


if __name__=='__main__':main()
