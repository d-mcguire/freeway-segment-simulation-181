"""Summarize matched follower outcomes without treating censored cases as failures."""
import argparse
from pathlib import Path
from collections import defaultdict
from statistics import mean, stdev
from compare_vehicle_trajectories import read
from run_simulation import write_csv
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

def summarize(rows):
    a=[r for r in rows if int(r['affected'])]; rec=[r for r in a if r['status']=='recovered']; c=[r for r in a if 'censored' in r['status']]
    if len(a)!=len(rec)+len(c): raise ValueError('Unclassified affected follower')
    return dict(tracked=len(rows),affected=len(a),recovered=len(rec),censored=len(c),affected_pct=100*len(a)/len(rows),recovered_pct=100*len(rec)/len(a) if a else None,censored_pct=100*len(c)/len(a) if a else None,mean_peak_deficit_mps=mean(float(r['peak_deficit_mps']) for r in rows),mean_recovery_s=mean(float(r['recovery_s']) for r in rec) if rec else None,exit_or_end_censored=sum(r['status']=='exit_or_end_censored' for r in c),window_censored=sum(r['status']=='window_censored' for r in c))

def main():
    p=argparse.ArgumentParser(); p.add_argument('--paired',required=True); p.add_argument('--out',required=True); a=p.parse_args(); out=Path(a.out); out.mkdir(parents=True,exist_ok=True)
    groups=defaultdict(list); seeds=defaultdict(list); seen=set()
    for r in read(Path(a.paired)/'paired_followers.csv'):
        key=(r['scenario_id'],r['seed'],r['request_id']); cv=float(r['cv_penetration'])
        if key in seen: raise ValueError(f'Duplicate follower {key}')
        seen.add(key); groups[cv].append(r); seeds[(cv,r['seed'])].append(r)
    if not groups: raise ValueError('No followers')
    pooled=[dict(cv_penetration=cv,**summarize(g)) for cv,g in sorted(groups.items())]
    per_seed=[dict(cv_penetration=cv,seed=seed,**summarize(g)) for (cv,seed),g in sorted(seeds.items())]
    write_csv(out/'pooled_outcomes.csv',pooled); write_csv(out/'seed_outcomes.csv',per_seed)
    for metric,label in [('affected_pct','Affected / tracked (%)'),('recovered_pct','Observed recovery / affected (%)'),('censored_pct','Censored / affected (%)'),('mean_peak_deficit_mps','Mean peak speed deficit (m/s)'),('mean_recovery_s','Mean recovery onset (s; recovered only)')]:
        fig,ax=plt.subplots(figsize=(6,4)); x=[100*r['cv_penetration'] for r in pooled]; y=[r[metric] if r[metric] is not None else float('nan') for r in pooled]; ax.bar(x,y,width=9,label='Pooled followers');
        for r in per_seed:
            if r[metric] is not None: ax.scatter(100*r['cv_penetration'],r[metric],color='black',s=15,zorder=3)
        ax.set(xlabel='CV penetration (%)',ylabel=label,xticks=x); fig.tight_layout(); fig.savefig(out/(metric+'.png'),dpi=180); plt.close(fig)
    print(pooled)
if __name__=='__main__': main()
