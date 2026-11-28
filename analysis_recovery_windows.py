"""Compare matched request IDs at identical times; positive deficit = braking slows vehicle."""
import argparse, csv, json
from pathlib import Path
from collections import defaultdict
from run_simulation import write_csv

def read(p):
    with p.open(newline='') as f: return list(csv.DictReader(f))

def compare(brake, baseline, out, windows=(30,60,120,180)):
    results=[]
    for p in sorted(Path(brake).glob('*/seed_*/summary.json')):
        b=json.loads(p.read_text()); q=Path(baseline)/(b['scenario_id']+'_nodist')/p.parent.name
        n=json.loads((q/'summary.json').read_text())
        for k in ('seed','dt','duration_s','warmup_s','mainline_demand_vph','ramp_demand_vph','cv_penetration','ramp_control','ramp_entry_mode','recovery_window_s','cv_headway','cv_acceleration','event_radius_m','disturbance_time_s','disturbance_target_m','brake_duration_s','brake_accel_mps2','fixed_meter_vph','meter_sensor','sensor_dropout_prob','actuator_lag_s','obs_missing_prob','obs_delay_intervals','obs_count_noise_sd'):
            if b[k]!=n[k]: raise ValueError(f'Mismatched {k}: {p}')
        if not b['disturbance'] or n['disturbance'] or b['overlap_error'] or n['overlap_error']: raise ValueError(f'Invalid pair: {p}')
        e=read(p.parent/'disturbance_event.csv')[0]; f=read(q/'disturbance_event.csv')[0]
        if not e.get('request_id') or any(e[k]!=f[k] for k in ('request_id','start_time_s','start_speed_mps','start_position_m')): raise ValueError(f'Unmatched event: {p}')
        a=read(p.parent/'paired_trajectories.csv'); z=read(q/'paired_trajectories.csv'); lookup={(r['request_id'],r['time_s']):r for r in z}; groups=defaultdict(list)
        t0=float(e['start_time_s']); dt=b['dt']; end=t0+b['recovery_window_s']
        for r in a:
            other=lookup.get((r['request_id'],r['time_s']))
            if other: groups[r['request_id']].append((float(r['time_s']),float(other['speed_mps'])-float(r['speed_mps']),int(r['rank'])))
        cohort={r['request_id'] for r in a if float(r['time_s'])==t0}; othercohort={r['request_id'] for r in z if float(r['time_s'])==t0}
        if cohort!=othercohort or any(abs(groups[i][0][1])>1e-9 for i in cohort): raise ValueError('Initial cohorts differ')
        for window in windows:
            if window>b['recovery_window_s']: raise ValueError("Window exceeds recorded data")
            end=t0+window
            for rid, series in groups.items():
                series=sorted(x for x in series if x[0]<=end+1e-8); peak=max(x[1] for x in series); affected=peak>=1; peak_i=max(range(len(series)),key=lambda i:series[i][1]); rec=None; start=None
                for t,d,_ in series[peak_i:]:
                    if d<=0.5:
                        if start is None: start=t
                        if t-start>=5-1e-8: rec=start; break
                    else: start=None
                status='unaffected' if not affected else 'recovered' if rec is not None else 'exit_or_end_censored' if series[-1][0]<end-1e-8 else 'window_censored'
                results.append(dict(window_s=window,scenario_id=b['scenario_id'],seed=b['seed'],cv_penetration=b['cv_penetration'],request_id=rid,rank=series[0][2],peak_deficit_mps=peak,affected=int(affected),response_s=next((t-t0 for t,d,_ in series if d>=1),None),recovery_s=rec-t0 if affected and rec is not None else None,status=status,last_observed_s=series[-1][0]-t0,positive_deficit_m=sum((max(0,x[1])+max(0,y[1]))/2*(y[0]-x[0]) for x,y in zip(series,series[1:]))))
    if not results: raise ValueError('No matched trajectories')
    out=Path(out); out.mkdir(parents=True,exist_ok=True); write_csv(out/'paired_followers.csv',results)
    return results

if __name__=='__main__':
    from analysis_paired import summarize
    import matplotlib.pyplot as plt
    p=argparse.ArgumentParser(); p.add_argument('--out',default='recovery_window_analysis'); a=p.parse_args()
    out=Path(a.out); out.mkdir(parents=True,exist_ok=True)
    pooled=[]; seeds=[]; followers=[]
    for mile,brake,base,prior in [(2,'enhanced_braking','enhanced_no_braking','enhanced_paired'),(1,'mile1_braking','mile1_no_braking','mile1_paired')]:
        rows=compare(brake,base,out/f'mile{mile}')
        old={(r['scenario_id'],int(r['seed']),r['request_id']):r for r in read(Path(prior)/'paired_followers.csv')}
        full=[r for r in rows if r['window_s']==180]
        assert len(full)==len(old)
        for r in full:
            o=old[(r['scenario_id'],r['seed'],r['request_id'])]
            assert r['status']==o['status'] and abs(r['peak_deficit_mps']-float(o['peak_deficit_mps']))<1e-8
            assert (r['recovery_s'] is None and not o['recovery_s']) or abs(r['recovery_s']-float(o['recovery_s']))<1e-8
        print(f'Mile {mile}: 180-second outcomes match existing analysis ({len(full)} followers)')
        g=defaultdict(list); h=defaultdict(list)
        for r in rows:
            r['mile']=mile; followers.append(r); k=(r['window_s'],r['cv_penetration']); g[k].append(r); h[k+(r['seed'],)].append(r)
        pooled.extend(dict(mile=mile,window_s=w,cv_penetration=cv,**summarize(v)) for (w,cv),v in sorted(g.items()))
        seeds.extend(dict(mile=mile,window_s=w,cv_penetration=cv,seed=seed,**summarize(v)) for (w,cv,seed),v in sorted(h.items()))
    for name,rows in [('pooled_outcomes',pooled),('seed_outcomes',seeds),('follower_outcomes',followers)]: write_csv(out/(name+'.csv'),rows)
    for metric,label in [('affected_pct','Affected / tracked (%)'),('recovered_pct','Observed recovery / affected (%)'),('censored_pct','Censored / affected (%)'),('mean_peak_deficit_mps','Mean peak deficit (m/s)'),('mean_recovery_s','Mean observed recovery onset (s)')]:
        for mile in (1,2):
            fig,ax=plt.subplots(figsize=(7,4))
            for cv in (0,.2,.5,.7):
                r=sorted((r for r in pooled if r['mile']==mile and r['cv_penetration']==cv),key=lambda r:r['window_s']); ax.plot([x['window_s'] for x in r],[x[metric] for x in r],marker='o',label=f'{cv:.0%} CV')
            ax.set(xlabel='Observation window (s)',ylabel=label,title=f'Braking at mile {mile}',xticks=[30,60,120,180]); ax.legend(); fig.tight_layout(); fig.savefig(out/f'mile{mile}_{metric}.png',dpi=180); plt.close(fig)
    print(f'Saved {len(pooled)} pooled rows and {len(seeds)} seed rows to {out}')
