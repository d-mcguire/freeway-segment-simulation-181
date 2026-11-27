"""Compare matched request IDs at identical times; positive deficit = braking slows vehicle."""
import argparse, csv, json
from pathlib import Path
from collections import defaultdict
from run_simulation import write_csv

def read(p):
    with p.open(newline='') as f: return list(csv.DictReader(f))

def compare(brake, baseline, out):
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
        for rid, series in groups.items():
            series.sort(); peak=max(x[1] for x in series); affected=peak>=1; peak_i=max(range(len(series)),key=lambda i:series[i][1]); rec=None; start=None
            for t,d,_ in series[peak_i:]:
                if d<=0.5:
                    if start is None: start=t
                    if t-start>=5-1e-8: rec=start; break
                else: start=None
            status='unaffected' if not affected else 'recovered' if rec is not None else 'exit_or_end_censored' if series[-1][0]<end-1e-8 else 'window_censored'
            results.append(dict(scenario_id=b['scenario_id'],seed=b['seed'],cv_penetration=b['cv_penetration'],request_id=rid,rank=series[0][2],peak_deficit_mps=peak,affected=int(affected),response_s=next((t-t0 for t,d,_ in series if d>=1),None),recovery_s=rec-t0 if affected and rec is not None else None,status=status,last_observed_s=series[-1][0]-t0,positive_deficit_m=sum((max(0,x[1])+max(0,y[1]))/2*(y[0]-x[0]) for x,y in zip(series,series[1:]))))
    if not results: raise ValueError('No matched trajectories')
    out=Path(out); out.mkdir(parents=True,exist_ok=True); write_csv(out/'paired_followers.csv',results)
    grouped=defaultdict(list)
    for r in results: grouped[(r['scenario_id'],r['seed'])].append(r)
    rows=[]
    for (sid,seed),g in grouped.items():
        a=sum(r['affected'] for r in g); rec=sum(r['status']=='recovered' for r in g)
        rows.append(dict(scenario_id=sid,seed=seed,n_tracked=len(g),n_affected=a,n_recovered=rec,recovery_fraction=rec/a if a else None,n_censored=sum('censored' in r['status'] for r in g),mean_peak_deficit_mps=sum(r['peak_deficit_mps'] for r in g)/len(g)))
    write_csv(out/'paired_vehicle_summary.csv',rows); return rows
if __name__=='__main__':
    p=argparse.ArgumentParser(); p.add_argument('--with-braking',required=True); p.add_argument('--without-braking',required=True); p.add_argument('--out',default='paired_vehicle_results'); a=p.parse_args(); print(compare(a.with_braking,a.without_braking,a.out))
