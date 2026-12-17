# RouteX: Model C (final, v1plus_fair)

Live Dijkstra routing and rerouting for the ambulance. This is the version behind the "Model C" column of Table 9 (4,679 s).
Full step-by-step instructions are in RouteX_Simulation_Guide.pdf.

## Setup

- Python 3.13 and SUMO 1.28.0: `pip install eclipse-sumo==1.28.0 traci==1.28.0 sumolib==1.28.0 networkx`
- Keep the folders exactly as they are.
- The baseline files (`run_scenarios.py`, `run_scenarios_pair2.py`, written by another team member and not modified) expect SUMO at `C:\Program Files (x86)\SUMO\bin\sumo.exe`. If SUMO is elsewhere, add `--sumo <path to sumo>` to the commands below.

## Run (seed 1, as in the paper)

```
cd dokki_sumo/experiments/scenario_0/src
python run_model_c_v1plus_fair.py --route 1 --seed 1
python run_model_c_v1plus_fair.py --route 2 --seed 1
```

Results: `scenario_0/outputs/model_c_v1plus_fair_route_1` (and `_route_2`), file `all_scenarios_summary.csv`, column `ambulance_travel_time_s`.

## Expected (SUMO 1.28.0, seed 1, travel time in s)

Route 1 S1-S6: 325, 411, 579, 446, 418, 450. Route 2 S1-S6: 288, 287, 284, 374, 398, 419. Total 4,679 (matches Table 9).
