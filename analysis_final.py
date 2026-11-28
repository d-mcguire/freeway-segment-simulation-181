"""Consolidate existing CEE181 results; run from repository root."""
from pathlib import Path
import shutil
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT = Path('final_analysis')
OUT.mkdir(exist_ok=True)

def read(path):
    return pd.read_csv(path)

def save(fig, name):
    fig.tight_layout(); fig.savefig(OUT / (name+'.png'), dpi=300); plt.close(fig)

def table(df,name):
    df.to_csv(OUT/(name+'.csv'),index=False)
    return df

metrics=['exit_rate_vph_window','total_delay_veh_h','mean_delay_s_per_request','mainline_queue_end','ramp_queue_end','ramp_requested','ramp_merged']
labels=['Exit throughput (veh/h)','Total delay (veh-h)','Mean delay (s/request)','Final mainline queue (veh)','Final ramp queue (veh)','Ramp requests','Ramp merges']
def traffic(paths, name):
    df=pd.concat([read(p+'/runs_summary.csv').assign(scenario=s) for s,p in paths],ignore_index=True)
    df['ramp_merge_pct']=100*df.ramp_merged/df.ramp_requested.replace(0,float('nan'))
    table(df,name+'_runs')
    keys=['scenario','cv_penetration']; m=metrics+['ramp_merge_pct']
    agg=df.groupby(keys)[m].agg(['mean','std']); agg.columns=['_'.join(c) for c in agg.columns]
    return table(agg.reset_index(),name+'_summary')

def plot_traffic(df, indices, name, xlabel):
    fig,axs=plt.subplots(1,len(indices),figsize=(5*len(indices),4),squeeze=False)
    for ax,i in zip(axs[0],indices):
        for cv,g in df.groupby('cv_penetration',sort=True):
            ax.errorbar(g.scenario,g[metrics[i]+'_mean'],yerr=g[metrics[i]+'_std'],marker='o',capsize=3,label=f'{cv:.0%} CV')
        ax.set(xlabel=xlabel,ylabel=labels[i]); ax.legend(); ax.grid(alpha=.2)
    save(fig,name)

base=traffic([('Mile 1','mile1_braking'),('Mile 2','enhanced_braking')],'baseline')
fig,axs=plt.subplots(1,2,figsize=(10,4))
for ax,i in zip(axs,[0,2]):
    for s,g in base.groupby('scenario'):
        ax.errorbar(g.cv_penetration*100,g[metrics[i]+'_mean'],yerr=g[metrics[i]+'_std'],marker='o',capsize=3,label=s)
    ax.set(xlabel='CV penetration (%)',ylabel=labels[i]);ax.legend();ax.grid(alpha=.2)
save(fig,'03_penetration')
fig,axs=plt.subplots(1,2,figsize=(10,4))
for cv in [0,20,50,70]:
    q=pd.concat([read(f'mile1_braking/fixed_cv{cv:02d}/seed_{s}/queues.csv') for s in range(1,6)]).groupby('time_s').mean()
    for ax,col in zip(axs,['mainline_queue','ramp_queue']): ax.plot(q.index,q[col],label=f'{cv}% CV');ax.set(xlabel='Time (s)',ylabel=col.replace('_',' ')+' (veh)');ax.legend()
save(fig,'04_queue_evolution')
b=read('mile1_braking/fixed_cv70/seed_1/paired_trajectories.csv');n=read('mile1_no_braking/fixed_cv70_nodist/seed_1/paired_trajectories.csv')
fig,ax=plt.subplots(figsize=(7,4))
for rank in [1,5,10]:
    g=b[b['rank']==rank]; h=n[n.request_id.isin(g.request_id)]; line,=ax.plot(g.time_s-600,g.speed_mps,label=f'Rank {rank}, braking');ax.plot(h.time_s-600,h.speed_mps,'--',color=line.get_color(),label=f'Rank {rank}, control')
ax.set(xlabel='Time since event (s)',ylabel='Speed (m/s)');ax.legend(fontsize=8);save(fig,'05_paired_example')
p=table(pd.concat([read(f'paired_analysis_mile{m}/pooled_outcomes.csv').assign(mile=m) for m in [1,2]]),'paired_outcomes')
def paired_plot(df,x,cols,name,group=None):
    fig,axs=plt.subplots(1,len(cols),figsize=(5*len(cols),4),squeeze=False)
    for ax,(col,label) in zip(axs[0],cols):
        for key,g in (df.groupby(group) if group else [('70% CV',df)]):
            g=g.sort_values(x);ax.plot(g[x],g[col],marker='o',label=str(key));ax.set(xlabel=x.replace('_',' '),ylabel=label);ax.legend();ax.grid(alpha=.2)
    save(fig,name)
paired_plot(p,'cv_penetration',[('affected_pct','Affected (%)'),('mean_peak_deficit_mps','Mean peak deficit (m/s)')],'06_affected','mile')
paired_plot(p,'cv_penetration',[('recovered_pct','Observed recovery (%)'),('censored_pct','Censored (%)')],'07_recovery','mile')
d=table(pd.concat([read(f'{folder}/paired_run_summary.csv').assign(mile=m) for m,folder in [(1,'mile1_detector_5s'),(2,'enhanced_detector_5s')]]),'detector_runs')
paired_plot(d.groupby(['mile','cv_penetration'],as_index=False).max_speed_deficit_mps.mean(),'cv_penetration',[('max_speed_deficit_mps','Mean run maximum deficit (m/s)')],'08_detector','mile')
h=traffic([('1.05','mile1_braking'),('1.20','headway_1.20_braking'),('1.50','headway_1.50_braking')],'headway');h=h[h.cv_penetration==.7];plot_traffic(h,[0,1],'09_headway_efficiency','ACC headway (s)')
hp=table(pd.concat([p[(p.mile==1)&(p.cv_penetration==.7)].assign(headway=1.05)]+[read(f'headway_{s}_analysis/pooled_outcomes.csv').assign(headway=float(s)) for s in ['1.20','1.50']]),'headway_recovery')
paired_plot(hp,'headway',[('affected_pct','Affected (%)'),('recovered_pct','Observed recovery (%)')],'10_headway_recovery')
t=traffic([('2000/400','mile1_braking')]+[(s.replace('_','/'),'sensitivity_demand_'+s) for s in ['1800_400','1600_400','2000_200']],'demand');t=t[t.cv_penetration.isin([0,.7])];plot_traffic(t,[0,1],'11_demand_efficiency','Mainline/ramp demand (veh/h)');plot_traffic(t,[3,4],'12_demand_queues','Mainline/ramp demand (veh/h)')
w=table(read('recovery_window_analysis/pooled_outcomes.csv'),'recovery_windows')
for m,g in w.groupby('mile'): paired_plot(g,'window_s',[('affected_pct','Affected (%)'),('recovered_pct','Observed recovery (%)')],f'13_window_mile{m}','cv_penetration')
fig,ax=plt.subplots(figsize=(10,2.4));ax.plot([0,3],[0,0],lw=4);ax.plot([2.1,2.5],[-.55,0],lw=2)
for i,x in enumerate([1,2,2.4,2.8],1): ax.scatter(x,0);ax.text(x,.13+(i%2)*.14,f'D{i}: {x} mi',ha='center')
ax.text(2.1,-.65,'Metered ramp at 2.5 mi');ax.set(xlim=(-.15,3.15),ylim=(-.8,.65),xlabel='Distance (mi)',yticks=[]);save(fig,'01_geometry')
for f in Path('platoon_results').glob('speeds_*.png'): shutil.copy2(f,OUT/('02_'+f.name))
table(read('platoon_results/summary.csv'),'platoon_summary')
print('Final figures and tables saved to',OUT)
