[README (1).md](https://github.com/user-attachments/files/35536339/README.1.md)

# freeway-segment-simulation-181
CEE 181 project: 3-mile single-lane freeway, IDM car-following, metered on-ramp
at mile 2.5, connected vehicles (ACC) at 0/20/50/70 % penetration, braking disturbance.
## Run
    pip install -r requirements.txt
    python verify_idm.py                                   # IDM checks
    python run_simulation.py --quick                       # ~10 s smoke test
    python run_simulation.py --seeds 1 2 3 4 5 --ramp-control fixed alinea --trajectories
    python analysis.py                                     # tables + figures in results/
Python 3.9+
## Files
| file | role |
|---|---|
| idm.py, verify_idm.py | IDM model and its numerical checks |
| platoon_experiment.py | closed platoon braking experiment (0/20/50/70 % CV) |
| ramp_simulation.py | mainline entry, ramp merge gap acceptance (reused by run_simulation.py) |
| detectors.py | virtual detectors (30 s intervals; time-mean and space-mean speed) |
| observations.py | detector defects, state estimate, 60 s flow forecasts |
| controller.py | ramp meters (none / fixed / ALINEA-style) and the ACC controller |
| run_simulation.py | integrated simulation, one folder of logs per scenario and seed |
| analysis.py | aggregation across seeds, paired differences, figures |
## Outputs
results/runs_summary.csv (one row per run), results/<scenario>/seed_<n>/*.csv, results/figures/*.png
## Known limitations
See the notes in the design record: merge model gives the mainline priority,
placeholder controller gains and ACC bounds, one lane, deterministic IDM drivers.
## Reproducing the mid-report figures and tables
Run the following commands **from the repository root** using Python 3.9 or later. These commands reproduce the outputs from the code in this repository using the mid-report's 3-mile, single-lane freeway, 2,000 veh/h mainline demand, 400 veh/h ramp demand, fixed ramp metering, four CV penetration levels, five seeds, 1,200-second runs, 300-second warm-up, and a braking event at 600 seconds. Run them in order. The commands use separate output folders to avoid mixing braking and no-braking runs.
### 1. Install dependencies and verify IDM
```bash
python3 -m pip install -r requirements.txt
python3 verify_idm.py
```
### 2. Preliminary platoon experiment — Figures 1–4
```bash
python3 platoon_experiment.py
```
| Report figure | Generated file |
|---|---|
| Figure 1: 0% CV speed propagation | `platoon_results/speeds_00pct.png` |
| Figure 2: 20% CV speed propagation | `platoon_results/speeds_20pct.png` |
| Figure 3: 50% CV speed propagation | `platoon_results/speeds_50pct.png` |
| Figure 4: 70% CV speed propagation | `platoon_results/speeds_70pct.png` |
`platoon_results/summary.csv` contains the minimum-gap results for the four scenarios; `platoon_results/trajectories_XXpct.csv` contains vehicle-level time histories. The script also prints the 0.1 s versus 0.05 s time-step comparison.
### 3. Full freeway experiment — 20 braking runs
```bash
python3 run_simulation.py \
  --penetrations 0 0.2 0.5 0.7 \
  --seeds 1 2 3 4 5 \
  --ramp-control fixed \
  --mainline-demand 2000 \
  --ramp-demand 400 \
  --duration 1200 \
  --warmup 300 \
  --disturbance-time 600 \
  --disturbance-mile 2.0 \
  --ramp-entry match_leader \
  --out results_with_braking
python3 analysis.py --results results_with_braking
```
This generates `results_with_braking/runs_summary.csv` (one row per run), `results_with_braking/analysis_summary.csv` (mean and variability across seeds), `results_with_braking/paired_differences.csv` (paired comparisons with 0% CV), and `results_with_braking/figures/`.
### 4. No-braking comparison — 20 more runs
```bash
python3 run_simulation.py \
  --penetrations 0 0.2 0.5 0.7 \
  --seeds 1 2 3 4 5 \
  --ramp-control fixed \
  --mainline-demand 2000 \
  --ramp-demand 400 \
  --duration 1200 \
  --warmup 300 \
  --disturbance-time 600 \
  --disturbance-mile 2.0 \
  --ramp-entry match_leader \
  --no-disturbance \
  --out results_without_braking
python3 analysis.py --results results_without_braking
python3 compare_disturbance.py \
  --with-braking results_with_braking \
  --without-braking results_without_braking \
  --out disturbance_comparison
```
`disturbance_comparison/` contains the paired detector comparison CSVs. The detector measurements are aggregated over 30-second intervals, so they do not fully resolve a 3-second braking event.
### 5. Mapping the full freeway outputs to the report
| Report item | Source file and columns | How to reproduce the report item |
|---|---|---|
| Table 4: throughput and delay | `results_with_braking/analysis_summary.csv`: `exit_rate_vph_window`, `mean_delay_s_per_request` | Filter each metric and report the `mean` for the four CV scenarios. **Use seconds/request for the delay column, not `total_delay_veh_h`.** |
| Table 5: disturbance propagation | Same summary: `dist_n_affected`, `dist_mean_dip_mps` | Filter each metric and report the scenario means. |
| Table 6: disturbance recovery | `analysis_summary.csv`: `dist_recovery_fraction`; `runs_summary.csv`: `dist_n_recovered` | Report mean recovery fractions from the analysis summary. Compute the mean `dist_n_recovered` across the five seeds for each CV penetration; this metric is not included in `analysis_summary.csv`. Multiply recovery fractions by 100 for percentages. |
| Figure 5: throughput vs CV penetration | `analysis_summary.csv`: `exit_rate_vph_window` | Plot the four scenario means (the report-specific standalone figure is not created automatically). |
| Figure 6: delay vs CV penetration | `analysis_summary.csv`: `mean_delay_s_per_request` | Plot the four scenario means (standalone report figure not created automatically). |
| Figure 7: affected followers vs CV penetration | `analysis_summary.csv`: `dist_n_affected` | Plot the four scenario means (standalone report figure not created automatically). |
| Figure 8: recovery fraction vs CV penetration | `analysis_summary.csv`: `dist_recovery_fraction` | Plot the four scenario means, expressed as percentages (standalone report figure not created automatically). |
| Figure 9: multi-panel metrics across CV penetration | `results_with_braking/figures/metrics_vs_penetration.png` | Generated directly by `analysis.py`; includes individual seeds and mean ± 1 standard deviation. |
| Braking vs no-braking comparison discussion | `disturbance_comparison/` CSVs | Generated by `compare_disturbance.py`. |

**Important:** Figures 5–8 in the report are created based on the analysis CSVs. The current `analysis.py` creates a combined six-panel figure (`metrics_vs_penetration.png`) and other diagnostic plots, but does **not** generate those four standalone report figures under their report figure numbers. Recreating their exact formatting requires the original plotting steps. The commands above reproduce their underlying numerical data.


## Final project: complete reproduction workflow

Run from the repository root. Install dependencies with `python3 -m pip install -r requirements.txt`. Use fresh output directories to avoid mixing runs. All experiments retain the three-mile single-lane freeway, ramp at mile 2.5, fixed ramp control, 0.1 s simulation step, 1200 s duration, 300 s warm-up and reference event at 600 s. CV penetrations are fractions, not percentages.

### Verification and platoon experiments

```bash
python3 -m py_compile *.py
python3 verify_idm.py
python3 verify_integrated.py
python3 platoon_experiment.py
```

### Paired braking-location experiments (80 runs)

```bash
for mile in 2 1; do
  prefix=enhanced
  if [ "$mile" = 1 ]; then prefix=mile1; fi
  python3 run_simulation.py --penetrations 0 0.2 0.5 0.7 --seeds 1 2 3 4 5 --mainline-demand 2000 --ramp-demand 400 --cv-headway 1.05 --disturbance-mile "$mile" --paired-tracking --recovery-window 180 --fine-detectors --out "${prefix}_braking" || break
  python3 run_simulation.py --penetrations 0 0.2 0.5 0.7 --seeds 1 2 3 4 5 --mainline-demand 2000 --ramp-demand 400 --cv-headway 1.05 --disturbance-mile "$mile" --paired-tracking --recovery-window 180 --fine-detectors --no-disturbance --out "${prefix}_no_braking" || break
  python3 compare_vehicle_trajectories.py --with-braking "${prefix}_braking" --without-braking "${prefix}_no_braking" --out "${prefix}_paired" || break
  python3 analysis.py --results "${prefix}_braking" || break
  python3 analysis.py --results "${prefix}_no_braking" || break
  python3 analysis_paired.py --paired "${prefix}_paired" --out "paired_analysis_mile${mile}" || break
  python3 compare_disturbance.py --with-braking "${prefix}_braking" --without-braking "${prefix}_no_braking" --interval 5 --out "${prefix}_detector_5s" || break
done
```

### ACC headway sensitivity (20 additional runs)

Reuse the 70% CV mile 1 baseline at 1.05 s. Vary only ACC desired headway.

```bash
for headway in 1.20 1.50; do
  python3 run_simulation.py --penetrations 0.7 --seeds 1 2 3 4 5 --mainline-demand 2000 --ramp-demand 400 --cv-headway "$headway" --disturbance-mile 1.0 --paired-tracking --recovery-window 180 --fine-detectors --out "headway_${headway}_braking" || break
  python3 run_simulation.py --penetrations 0.7 --seeds 1 2 3 4 5 --mainline-demand 2000 --ramp-demand 400 --cv-headway "$headway" --disturbance-mile 1.0 --paired-tracking --recovery-window 180 --fine-detectors --no-disturbance --out "headway_${headway}_no_braking" || break
  python3 analysis.py --results "headway_${headway}_braking" || break
  python3 analysis.py --results "headway_${headway}_no_braking" || break
  python3 compare_vehicle_trajectories.py --with-braking "headway_${headway}_braking" --without-braking "headway_${headway}_no_braking" --out "headway_${headway}_paired" || break
  python3 analysis_paired.py --paired "headway_${headway}_paired" --out "headway_${headway}_analysis" || break
  python3 compare_disturbance.py --with-braking "headway_${headway}_braking" --without-braking "headway_${headway}_no_braking" --interval 5 --out "headway_${headway}_detector_5s" || break
done
```

### Traffic demand sensitivity (30 additional runs)

Reuse the 2000/400 veh/h mile 1 baseline. Compare 0% and 70% CV under braking only.

```bash
for pair in 1800_400 1600_400 2000_200; do
  python3 run_simulation.py --penetrations 0 0.7 --seeds 1 2 3 4 5 --mainline-demand "${pair%_*}" --ramp-demand "${pair#*_}" --cv-headway 1.05 --disturbance-mile 1.0 --paired-tracking --recovery-window 180 --fine-detectors --out "sensitivity_demand_${pair}" || break
  python3 analysis.py --results "sensitivity_demand_${pair}" || break
done
```

### Recovery-window sensitivity and final figures

No additional simulations are needed. Keep all preceding output directories in the repository root.

```bash
python3 analysis_recovery_windows.py
python3 analysis_final.py
```

The recovery-window script recomputes outcomes at 30, 60, 120 and 180 s and checks the 180 s results against existing paired outcomes. Expected outputs: 32 pooled rows and 160 seed-level rows in `recovery_window_analysis/`. The final script creates 17 PNG figures and 11 CSV tables in `final_analysis/`, assuming all four platoon figures are present.

| Final figure file | Content |
|---|---|
| `01_geometry.png` | Freeway geometry and detector locations |
| `02_speeds_*.png` | Four platoon response plots |
| `03_penetration.png` | Throughput and mean delay per request |
| `04_queue_evolution.png` | Upstream and ramp queues |
| `05_paired_example.png` | Illustrative seed 1, 70% CV paired trajectories |
| `06_affected.png` | Affected percentage and mean peak deficit |
| `07_recovery.png` | Observed recovery and censoring |
| `08_detector.png` | Mean run maximum detector deficit |
| `09_headway_efficiency.png` | Headway, throughput and total delay |
| `10_headway_recovery.png` | Headway and paired outcomes |
| `11_demand_efficiency.png` | Demand, throughput and total delay |
| `12_demand_queues.png` | Final upstream and ramp queues |
| `13_window_mile*.png` | Two observation-window plots |

Tables in `final_analysis/`: `baseline_runs.csv`, `baseline_summary.csv`, `paired_outcomes.csv`, `detector_runs.csv`, `headway_runs.csv`, `headway_summary.csv`, `headway_recovery.csv`, `demand_runs.csv`, `demand_summary.csv`, `recovery_windows.csv`, `platoon_summary.csv`. Headway and demand traffic tables include additional baseline penetration rates; filter to the intended rates for sensitivity comparisons.

### Interpretation and limitations

- Traffic plots use means and sample standard deviations across five seeds. Total delay (veh-h) differs from mean delay (s/request).
- Paired tracking uses stable arrival request IDs and common timestamps. Positive speed deficit means the braking run is slower. Affected means peak deficit >= 1 m/s; recovery means deficit <= 0.5 m/s sustained for five seconds after peak. Recovery time is the onset of the sustained interval relative to the event. Pooled affected percentages use tracked followers as denominator; recovery and censoring use affected followers. Mean recovery time includes observed recoveries only.
- Legacy pre-event-speed metrics use different definitions and are not directly comparable to paired outcomes. Window-specific peak and affected classifications are recomputed, so recovery percentages are not cumulative recovery probabilities. Censoring is not proof of failed recovery.
- Five-second detector aggregation does not fully resolve a three-second pulse and does not change the 30-second controller interval. Detector differences may include subsequent traffic interactions.
- Ramp rejection counters record the first failed condition per attempt, not unique vehicles. The instantaneous merge model does not represent an acceleration lane. ACC is represented by modified IDM parameters, not a calibrated CACC law.
- Demand experiments use constant demand and braking only; they do not isolate braking effects or demonstrate queue dissipation following a within-run demand reduction. Headway sensitivity is tested at 70% CV only.
- Numerical verification and conservation checks are not empirical validation or a comprehensive collision-safety proof.

Keep generated result folders and ZIP archives locally unless deliberately publishing selected outputs. Commit source files and documentation explicitly rather than using `git add .`.

## One-command reproduction

Run `bash reproduce_all.sh` from the repository root to reproduce all 170 simulation runs, 17 final figures, and 11 CSV tables. Use a fresh checkout or archive existing results before running.

### Demonstration video

Animated comparison of 0% CV vs 70% CV (same seed, same braking event at mile 1.0).
Vehicles are colored by speed lost relative to a matched no-braking run.

    python3 make_demo_video.py        # writes demo_video.mp4 (about 90 s of video, about 2 min to render)

Needs ffmpeg (writes a .gif if ffmpeg is missing). On first run the script creates its own
input folders (`demo_runs/`, `demo_ctrl/`) with `run_simulation.py --trajectories`.
Options: `--start`, `--end`, `--speedup`, `--seed`, `--out`.