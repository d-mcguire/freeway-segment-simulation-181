# freeway-segment-simulation-181
 
CEE C181 (Fall 2026, Prof. Jiaqi Ma), Group 4: Jana Saadeh and Dominic McGuire.
 
**Question:** how does connected-vehicle (CV) penetration (0 / 20 / 50 / 70 %) change traffic efficiency and
braking-disturbance behavior on a 3-mile, single-lane freeway with a metered on-ramp at mile 2.5?
 
- Car following: Intelligent Driver Model (IDM). CVs are IDM drivers with a shorter desired headway
  (1.05 s vs 1.50 s) and higher maximum acceleration (1.5 vs 1.0 m/s²), plus an ACC controller wrapper
  (0.3 s actuator lag, -3.5 m/s² bound, 0.1 s update, fallback on sensor dropout).
- Ramp: gap-acceptance merging with a fixed 600 veh/h ramp meter. Demand is 2,000 veh/h mainline and 400 veh/h ramp.
- Disturbance: one human-driven vehicle brakes at -2 m/s² for 3 s at t = 600 s (mile 2.0 or mile 1.0).
- Experiments use 5 random seeds (1-5). Results are seed means; random streams are separated so seeds are paired across penetrations.
## Quick start
 
Requires Python 3.9+ and `bash`. On Windows use WSL or Git Bash.
 
```bash
python3 -m pip install -r requirements.txt     # matplotlib, pandas
python3 verify_idm.py                          # IDM numerical checks
python3 verify_integrated.py                   # integrated regression and paired-tracking checks
python3 run_simulation.py --quick              # ~10 s smoke test, writes results/
```
 
## One-command reproduction of every result
 
```bash
bash reproduce_all.sh
```
 
This runs 170 simulation runs, then writes 17 figures and 11 CSV tables to `final_analysis/` (plus the platoon figures in
`platoon_results/`). It takes about 7 minutes on a laptop-class CPU and needs internet for `pip install` the first time.
Keep the terminal open.
 
- The script refuses to run if any of its output folders already exist. Run it in a fresh clone, or move the old
  outputs away first (for example, into a folder outside the repository).
- It can be run from any directory; it changes into the repository root itself.
- Results are deterministic. Re-running gives the same numbers.
- If it stops partway, move the partial outputs away and run it again.
## Files
 
| file | role |
|---|---|
| `idm.py`, `verify_idm.py` | IDM model and its numerical checks |
| `platoon_experiment.py` | closed platoon braking experiment (0/20/50/70 % CV); writes `platoon_results/` |
| `ramp_simulation.py` | mainline entry and ramp merge gap acceptance (reused by `run_simulation.py`) |
| `freeway_simulation.py` | early single-run freeway/entry model with conservation checks |
| `detectors.py` | virtual detectors at miles 1.0, 2.0, 2.4, 2.8 (30 s intervals; time-mean and space-mean speed) |
| `observations.py` | detector defects, state estimate, 60 s flow forecasts |
| `controller.py` | ramp meters (none / fixed / ALINEA-style) and the ACC controller |
| `run_simulation.py` | integrated simulation; one folder of logs per scenario and seed |
| `verify_integrated.py` | quick regression checks: vehicle conservation, no overlaps, paired tracking |
| `analysis.py` | aggregation across seeds, paired differences, per-experiment figures |
| `compare_disturbance.py` | with-braking vs no-braking detector comparison |
| `compare_vehicle_trajectories.py` | vehicle-by-vehicle paired trajectories (braking vs matched no-braking run) |
| `analysis_paired.py` | paired outcomes: affected followers, recovery, censoring |
| `analysis_recovery_windows.py` | recovery outcomes at 30, 60, 120 and 180 s windows |
| `analysis_final.py` | final figures (`final_analysis/*.png`) and tables (`final_analysis/*.csv`) |
| `make_demo_video.py` | animated 0% vs 70% CV demonstration (see below) |
| `reproduce_all.sh` | runs everything above in order |
 
## Experiments (all in `reproduce_all.sh`)
 
| experiment | runs | output folders |
|---|---|---|
| Mid-report baseline: 4 penetrations x 5 seeds, braking at mile 2.0, with and without braking | 40 | `results_with_braking`, `results_without_braking`, `disturbance_comparison` |
| Paired braking-location experiments, mile 2.0 and mile 1.0, with and without braking | 80 | `enhanced_*`, `mile1_*`, `paired_analysis_mile1`, `paired_analysis_mile2` |
| CV headway sensitivity: 1.20 s and 1.50 s at 70% CV, mile 1.0 | 20 | `headway_*` |
| Demand sensitivity: 1800/400, 1600/400, 2000/200 veh/h (mainline/ramp), 0% and 70% CV, braking only | 30 | `sensitivity_demand_*` |
| Recovery-window sensitivity (no new runs) | 0 | `recovery_window_analysis` |
| Final figures and tables (no new runs) | 0 | `final_analysis` |
 
Total: 170 runs. The platoon experiment (`platoon_results/`) is separate and is not counted.
 
## Where each figure and table comes from
 
Final figures in `final_analysis/`:
 
| file | content |
|---|---|
| `01_geometry.png` | freeway geometry and detector locations |
| `02_speeds_*.png` | four platoon response plots (0/20/50/70 % CV) |
| `03_penetration.png` | throughput and mean delay per request vs CV penetration |
| `04_queue_evolution.png` | mainline-entry and ramp queues over time |
| `05_paired_example.png` | one seed, 70% CV: braking vs matched no-braking trajectories |
| `06_affected.png` | affected followers (%) and mean peak speed deficit |
| `07_recovery.png` | observed recovery and censoring |
| `08_detector.png` | mean run-maximum detector speed deficit |
| `09_headway_efficiency.png` | headway sensitivity: throughput and total delay |
| `10_headway_recovery.png` | headway sensitivity: affected and recovered followers |
| `11_demand_efficiency.png` | demand sensitivity: throughput and total delay |
| `12_demand_queues.png` | demand sensitivity: final mainline-entry and ramp queues |
| `13_window_mile1.png`, `13_window_mile2.png` | recovery observation-window plots |
 
Tables in `final_analysis/`: `baseline_runs.csv`, `baseline_summary.csv`, `paired_outcomes.csv`, `detector_runs.csv`,
`headway_runs.csv`, `headway_summary.csv`, `headway_recovery.csv`, `demand_runs.csv`, `demand_summary.csv`,
`recovery_windows.csv`, `platoon_summary.csv`. The headway and demand tables include extra baseline penetration rates;
filter to the intended rates when comparing.
 
Headline numbers from this repository's run (seed means, 2,000/400 veh/h):
 
| CV penetration | exit throughput (veh/h) | delay (s/request) |
|---|---|---|
| 0% | 1,760 | 171 |
| 20% | 1,846 | 149 |
| 50% | 1,998-2,000 | 114 |
| 70% | 2,113 | 90 |
 
Mile-1 paired braking outcomes (pooled followers over 5 seeds): affected followers 28.0 / 39.3 / 37.3 / 47.1 % and
recovered (of affected) 95.9 / 80.0 / 96.1 / 82.5 % at 0 / 20 / 50 / 70 % CV. Exact values are in `final_analysis/paired_outcomes.csv`.
 
## Definitions
 
- **Affected follower:** a vehicle behind the braking vehicle whose speed falls at least 1 m/s below the same vehicle's
  speed in a matched no-braking run (paired by arrival request ID and timestamp).
- **Recovered:** the deficit is at most 0.5 m/s for 5 s after its peak. Recovery time is measured from the event.
- **Censored:** the vehicle left the road, or the observation window (180 s by default) ended before recovery could be
  observed. Censoring is not proof of failed recovery.
- **Delay:** mean delay per request (s/request) includes time waiting to enter the mainline. Total delay (veh-h) is reported separately.
- Legacy pre-event-speed metrics (used in the mid-report tables) use different definitions and are not comparable to paired outcomes.
## Demonstration video
 
An animated 0% vs 70% CV comparison (same seed, same braking event at mile 1.0). Vehicles are colored by the speed
they lost relative to a matched no-braking run, with live queue, exit and affected-follower counters.
 
```bash
python3 make_demo_video.py        # writes demo_video.mp4 (90 s of video, about 2 min to render)
```
 
Needs `ffmpeg` (writes a `.gif` if it is missing). On first run the script creates `demo_runs/` and `demo_ctrl/` with
`run_simulation.py --trajectories`. Options: `--start`, `--end`, `--speedup`, `--seed`, `--out`. These folders and the video are
not needed for the other results and should not be committed.
 
## Optional: failure scenario (ACC sensor dropout)
 
Not part of `reproduce_all.sh`. Example: 70% CV with 30% sensor dropout (CVs fall back to IDM when data is missing),
braking at mile 1.0, 5 seeds:
 
```bash
python3 run_simulation.py --penetrations 0.7 --seeds 1 2 3 4 5 --disturbance-mile 1.0 --sensor-dropout 0.3 --out failure_dropout30
python3 run_simulation.py --penetrations 0.7 --seeds 1 2 3 4 5 --disturbance-mile 1.0 --sensor-dropout 0.0 --out failure_dropout0
```
 
In our check, seed-mean exit throughput fell from about 2,113 to 1,908 veh/h, delay rose from about 90 to 136 s/request, and
the final mainline-entry queue rose from about 13 to 73 vehicles. Compare `runs_summary.csv` in the two folders.
 
## Limitations
 
- CVs are IDM drivers with modified parameters plus a simple ACC wrapper, not a calibrated CACC law. Human drivers
  are deterministic IDM drivers with no reaction delay, so the baseline has no human-driven wave amplification.
- The throughput and delay gains at higher penetration follow largely from the shorter CV headway (T = 1.05 s).
- At 2,000 veh/h the mainline entry saturates near 1,800 veh/h (IDM equilibrium capacity at T = 1.5 s), so a queue forms at the
  entry at low penetration. The ramp merge model gives the mainline priority and has no acceleration lane, so about half of ramp requests merge.
  The 600 veh/h meter is above the 400 veh/h ramp demand and does not bind.
- Demand experiments use constant demand and braking only; headway sensitivity is tested at 70% CV only. The braking
  vehicle differs across penetrations (nearest human-driven vehicle upstream of the target mile); runs are paired only within a
  penetration, between braking and no-braking.
- Mile-2.0 recovery is mostly censored because followers leave the road (the exit is 1 mile downstream); use mile 1.0 for recovery.
- Five seeds give wide seed-to-seed spread for affected-follower percentages. Pooled percentages treat followers as independent.
- Ramp rejection counters record the first failed condition per attempt, not unique vehicles. Detector 5 s aggregation does not fully
  resolve a 3 s pulse. Verification and conservation checks are not empirical validation or a collision-safety proof.
## Mid-report reproduction (archived)
 
The mid-report tables (4-6) and Figures 1-4 and 9 come from the first two experiments above:
 
```bash
python3 platoon_experiment.py                  # Figures 1-4: platoon_results/speeds_*pct.png
bash reproduce_all.sh                          # or run only the results_with_braking / results_without_braking blocks in it
```
 
| report item | source |
|---|---|
| Table 4: throughput and delay | `results_with_braking/analysis_summary.csv`: `exit_rate_vph_window`, `mean_delay_s_per_request` (seconds per request, not `total_delay_veh_h`) |
| Table 5: disturbance propagation | same file: `dist_n_affected`, `dist_mean_dip_mps` |
| Table 6: disturbance recovery | `analysis_summary.csv`: `dist_recovery_fraction`; `results_with_braking/runs_summary.csv`: `dist_n_recovered` (mean over seeds) |
| Figure 9 | `results_with_braking/figures/metrics_vs_penetration.png` |
| Figures 5-8 (mid-report) | plots of the four scenario means from `analysis_summary.csv`; replaced in the final analysis by `final_analysis/03_penetration.png` to `07_recovery.png` |
 
These mid-report metrics use the legacy 60 s window definitions. Use `final_analysis/` for the final report.
 
## Repository hygiene
 
Do not commit result folders, ZIP archives, `demo_runs/`, `demo_ctrl/` or `demo_video.mp4` (see `.gitignore`). Commit source files and
documentation explicitly rather than using `git add .`. If a file named `analysis_recovery_windows` (no extension) is present, delete it: it is a
stray copy of `compare_vehicle_trajectories.py`.
 