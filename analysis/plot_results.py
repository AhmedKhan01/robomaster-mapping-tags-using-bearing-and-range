"""Publication figures from audited Phase 5 tables; no robot connection."""
import csv
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Ellipse

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'output';FIG=ROOT/'figures'
FIG.mkdir(exist_ok=True)
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'axes.spines.top':False,'axes.spines.right':False})
COLORS=['#2166ac','#1b9e77','#e6ab02','#d95f02','#7570b3']


def read(name):
    with (OUT/name).open() as f:return list(csv.DictReader(f))


def save(fig,name):
    fig.savefig(FIG/(name+'.png'),dpi=220,bbox_inches='tight')
    fig.savefig(FIG/(name+'.pdf'),bbox_inches='tight')
    plt.close(fig)


def main():
    full=json.loads((OUT/'recomputed_full_results.json').read_text())
    trials=read('trial_table.csv');errors=read('trial_errors.csv')
    # Coordinate convention and user-reported reference geometry.
    fig,ax=plt.subplots(figsize=(8,3.5))
    ax.plot([0,2.4],[0,0],'--',color='.55',lw=1)
    ax.plot([2.4,2.4],[-.45,.58],color='.5',lw=1.5,label='Assumed common tag depth')
    ax.scatter([0,1.2],[0,0],s=55,c=['#222222','#777777'],zorder=3)
    ax.annotate('Starting camera\n(0, 0)',(0,0),xytext=(0,-38),textcoords='offset points',ha='center')
    ax.annotate('Nominal halfway\n(1.2, 0)',(1.2,0),xytext=(0,-38),textcoords='offset points',ha='center')
    for y,label in [(.58,'Tag 2: +0.580 m'),(0,'Tag 1: 0'),(-.45,'Tag 3: -0.450 m')]:
        ax.scatter(2.4,y,c='#2166ac',s=60,marker='s')
        ax.annotate(label,(2.4,y),xytext=(12,0),textcoords='offset points',va='center')
    ax.annotate('',xy=(.5,.56),xytext=(0,.56),arrowprops=dict(arrowstyle='->',color='black'))
    ax.annotate('+x forward',(.25,.56),xytext=(0,7),textcoords='offset points',ha='center')
    ax.annotate('',xy=(0,.52),xytext=(0,.15),arrowprops=dict(arrowstyle='->',color='black'))
    ax.text(-.08,.34,'+y left',rotation=90,va='center',ha='right')
    ax.set(xlim=(-.3,3.12),ylim=(-.72,.82),xlabel='x from starting camera (m)',ylabel='y (m)')
    ax.grid(alpha=.15);save(fig,'coordinate_setup')

    # One conditional 95% contour per tag and trial; reference y1 fixed by definition.
    fig,axes=plt.subplots(1,3,figsize=(9,3.1))
    for i,ax in enumerate(axes):
        tag=i+1;yref=[0,.58,-.45][i]
        for result,color in zip(full,COLORS):
            x=np.array(result['recomputed']['state_m']);P=np.array(result['recomputed']['covariance_m2'])
            y=0. if tag==1 else x[tag]
            if tag==1:
                radius=2.448*np.sqrt(P[0,0]);ax.plot([x[0]-radius,x[0]+radius],[0,0],color=color,lw=1.5)
            else:
                C=P[np.ix_([0,tag],[0,tag])];vals,vecs=np.linalg.eigh(C)
                angle=np.degrees(np.arctan2(vecs[1,1],vecs[0,1]))
                ax.add_patch(Ellipse((x[0],y),2*2.448*np.sqrt(vals[1]),2*2.448*np.sqrt(vals[0]),
                                     angle=angle,fill=False,edgecolor=color,lw=1.5))
            ax.scatter(x[0],y,s=20,color=color,label=f'Trial {result["trial"]}')
        ax.scatter(2.4,yref,marker='x',s=70,c='black',linewidths=2,label='Tape-based reference')
        ax.set(title=f'Tag {tag}',xlabel='x (m)',ylabel='y (m)',xlim=(2.12,2.47))
        if tag==1:ax.set_ylim(-.035,.035)
        elif tag==2:ax.set_ylim(.50,.61)
        else:ax.set_ylim(-.48,-.37)
        ax.grid(alpha=.2)
    handles,labels=axes[0].get_legend_handles_labels()
    fig.legend(handles,labels,ncol=3,loc='lower center',bbox_to_anchor=(.5,-.19),frameon=False)
    fig.tight_layout();save(fig,'tag_maps_95')

    fig,ax=plt.subplots(figsize=(8,3.6))
    for j,(pair,label) in enumerate([('12','Tags 1-2'),('13','Tags 1-3'),('23','Tags 2-3')]):
        rr=[r for r in errors if r['pair']==pair]
        xx=np.arange(1,6)+(j-1)*.07
        ax.errorbar(xx,[1000*float(r['signed_error_m']) for r in rr],
                    yerr=[1000*1.96*float(r['std_m']) for r in rr],fmt='o-',capsize=3,
                    color=['#2166ac','#1b9e77','#d95f02'][j],label=label)
    ax.axhline(0,color='black',lw=1,ls='--')
    ax.set(xlabel='Trial',ylabel='Estimate minus tape (mm)',xticks=range(1,6))
    ax.legend(ncol=3,loc='lower left',frameon=False);ax.grid(axis='y',alpha=.2)
    fig.tight_layout();save(fig,'distance_errors_95')

    fig,axes=plt.subplots(1,2,figsize=(9,3.5))
    for folder,color,label in [('range01','#777777','Earlier range run'),('range_video01','#2166ac','Recorded range run (used)')]:
        d=json.loads((ROOT/'input/calibration'/folder/'range_noise.json').read_text())
        axes[0].plot([r['camera_tape_m'] for r in d['positions']],
                     [1000*r['bias_at_position_m'] for r in d['positions']],'-o',color=color,label=label)
        axes[0].axhline(1000*d['range_bias_m'],color=color,ls=':',lw=1)
    axes[0].set(xlabel='Camera-to-plane tape distance (m)',ylabel='Apparent range bias (mm)')
    axes[0].legend(fontsize=8,frameon=False);axes[0].grid(alpha=.2)
    xx=np.arange(1,6)
    axes[1].plot(xx,[1000*(float(r['corrected_Dr_m'])-2.4) for r in trials],'o-',label='Corrected initial range',color='#2166ac')
    axes[1].plot(xx,[1000*(float(r['D_est_m'])-2.4) for r in trials],'s-',label='Final estimated D',color='#d95f02')
    axes[1].axhline(0,color='black',ls='--',lw=1)
    axes[1].set(xlabel='Trial',ylabel='Distance error relative to 2.400 m (mm)',xticks=range(1,6))
    axes[1].legend(fontsize=8,frameon=False);axes[1].grid(alpha=.2)
    fig.tight_layout();save(fig,'range_transfer')

    history=[]
    with (ROOT/'input/results/phase5_trial02/history.csv').open() as f:history=list(csv.DictReader(f))
    fig,ax=plt.subplots(figsize=(8,3.0))
    for tag,color in [('2','#2166ac'),('3','#d95f02')]:
        rr=[r for r in history if r['tag']==tag]
        ax.scatter([int(r['n']) for r in rr],[float(r['d2']) for r in rr],s=7,color=color,label=f'Tag {tag}')
    ax.axhline(3.84,color='black',ls='--',lw=1,label='Gate 3.84')
    ax.axvline(399.5,color='.5',lw=1,ls=':')
    ax.text(190,11.8,'Start readings',ha='center');ax.text(600,11.8,'Halfway readings',ha='center')
    ax.set(xlabel='Scalar update index',ylabel='Normalized innovation squared',ylim=(-.2,13),xlim=(-5,805))
    ax.legend(ncol=3,loc='center left',frameon=False);ax.grid(axis='y',alpha=.2)
    fig.tight_layout();save(fig,'trial02_gating')


if __name__=='__main__':main()
