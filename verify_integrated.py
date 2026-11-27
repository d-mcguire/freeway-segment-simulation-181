"""Quick integrated regression and paired tracking checks."""
from tempfile import TemporaryDirectory
from pathlib import Path
from run_simulation import Scenario, run_scenario
from compare_vehicle_trajectories import compare

def main():
    with TemporaryDirectory() as tmp:
        root=Path(tmp)
        for pen in (0,.7):
            for brake,folder in ((True,'brake'),(False,'no')):
                s=run_scenario(Scenario(cv_penetration=pen, duration_s=600,warmup_s=200,disturbance_time_s=400,disturbance=brake,paired_tracking=True,fine_detectors=True),root/folder)
                assert all(s[k] for k in ('conserved_mainline','conserved_ramp','conserved_total'))
                assert not s['overlap_error'] and s['min_gap_m']>0
                assert s['ramp_blocked_braking']==s['ramp_blocked_front_braking']+s['ramp_blocked_rear_braking']
                assert s['dist_braking_steps']>0 if brake else s['dist_braking_steps']==0
        assert len(compare(root/'brake',root/'no',root/'paired'))==2
    print('Integrated smoke checks passed')
if __name__=='__main__': main()
