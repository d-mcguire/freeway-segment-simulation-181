#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
# Refuse to mix existing and newly generated results.
for dir in platoon_results results_with_braking results_without_braking disturbance_comparison enhanced_{braking,no_braking,paired,detector_5s} mile1_{braking,no_braking,paired,detector_5s} paired_analysis_mile{1,2} headway_{1.20,1.50}_{braking,no_braking,paired,analysis,detector_5s} sensitivity_demand_{1800_400,1600_400,2000_200} recovery_window_analysis final_analysis; do
  if [[ -e "$dir" ]]; then
    echo "Existing output: $dir. Run in a fresh clone or archive existing outputs first." >&2
    exit 1
  fi
done
python3 -m pip install -r requirements.txt
export MPLBACKEND=Agg
python3 -m py_compile *.py
python3 verify_idm.py
python3 verify_integrated.py
python3 platoon_experiment.py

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

for mile in 2 1; do
  prefix=enhanced
  if [ "$mile" = 1 ]; then prefix=mile1; fi
  python3 run_simulation.py --penetrations 0 0.2 0.5 0.7 --seeds 1 2 3 4 5 --mainline-demand 2000 --ramp-demand 400 --cv-headway 1.05 --disturbance-mile "$mile" --paired-tracking --recovery-window 180 --fine-detectors --out "${prefix}_braking"
  python3 run_simulation.py --penetrations 0 0.2 0.5 0.7 --seeds 1 2 3 4 5 --mainline-demand 2000 --ramp-demand 400 --cv-headway 1.05 --disturbance-mile "$mile" --paired-tracking --recovery-window 180 --fine-detectors --no-disturbance --out "${prefix}_no_braking"
  python3 compare_vehicle_trajectories.py --with-braking "${prefix}_braking" --without-braking "${prefix}_no_braking" --out "${prefix}_paired"
  python3 analysis.py --results "${prefix}_braking"
  python3 analysis.py --results "${prefix}_no_braking"
  python3 analysis_paired.py --paired "${prefix}_paired" --out "paired_analysis_mile${mile}"
  python3 compare_disturbance.py --with-braking "${prefix}_braking" --without-braking "${prefix}_no_braking" --interval 5 --out "${prefix}_detector_5s"
done

for headway in 1.20 1.50; do
  python3 run_simulation.py --penetrations 0.7 --seeds 1 2 3 4 5 --mainline-demand 2000 --ramp-demand 400 --cv-headway "$headway" --disturbance-mile 1.0 --paired-tracking --recovery-window 180 --fine-detectors --out "headway_${headway}_braking"
  python3 run_simulation.py --penetrations 0.7 --seeds 1 2 3 4 5 --mainline-demand 2000 --ramp-demand 400 --cv-headway "$headway" --disturbance-mile 1.0 --paired-tracking --recovery-window 180 --fine-detectors --no-disturbance --out "headway_${headway}_no_braking"
  python3 analysis.py --results "headway_${headway}_braking"
  python3 analysis.py --results "headway_${headway}_no_braking"
  python3 compare_vehicle_trajectories.py --with-braking "headway_${headway}_braking" --without-braking "headway_${headway}_no_braking" --out "headway_${headway}_paired"
  python3 analysis_paired.py --paired "headway_${headway}_paired" --out "headway_${headway}_analysis"
  python3 compare_disturbance.py --with-braking "headway_${headway}_braking" --without-braking "headway_${headway}_no_braking" --interval 5 --out "headway_${headway}_detector_5s"
done

for pair in 1800_400 1600_400 2000_200; do
  python3 run_simulation.py --penetrations 0 0.7 --seeds 1 2 3 4 5 --mainline-demand "${pair%_*}" --ramp-demand "${pair#*_}" --cv-headway 1.05 --disturbance-mile 1.0 --paired-tracking --recovery-window 180 --fine-detectors --out "sensitivity_demand_${pair}"
  python3 analysis.py --results "sensitivity_demand_${pair}"
done

python3 analysis_recovery_windows.py
python3 analysis_final.py

python3 - <<'PY_CHECK'
from pathlib import Path
p = Path("final_analysis")
assert len(list(p.rglob("*.png"))) == 17, "Unexpected figure count"
assert len(list(p.rglob("*.csv"))) == 11, "Unexpected CSV count"
print("Reproduction complete: 17 figures and 11 CSV tables.")
PY_CHECK
