# RouteX v5 and C + D

Two combined systems (Model C routing + Model D signal priority). They need the Model C and Model D code, so both are included here unchanged.

| System | File | Paper |
|---|---|---|
| C + D | `scenario_0/src/run_model_c_d.py` | Table 9, "C + D" column (3,941 s) |
| RouteX v5 | `routex_v5/cd_v5.py` (built on `cd_v3_b.py` and `run_model_c_d_sig.py`) | Section 4.10 (Table 12) |


## Setup

- Python 3.13 and SUMO 1.28.0: `pip install eclipse-sumo==1.28.0 traci==1.28.0 sumolib==1.28.0 networkx`
- Keep the folders exactly as they are.
- The baseline files (`run_scenarios.py`, `run_scenarios_pair2.py`, written by another team member and not modified) expect SUMO at `C:\Program Files (x86)\SUMO\bin\sumo.exe`. If SUMO is elsewhere, add `--sumo <path to sumo>` to the commands below.

## Run (seed 1)

```
cd dokki_sumo/experiments/scenario_0/src
python run_model_c_d.py --route 1 --seed 1
python run_model_c_d.py --route 2 --seed 1
python ../../../../routex_v5/nostall.py ../../../../routex_v5/cd_v5.py --route 1 --seed 1 --output-tag v5_r1
python ../../../../routex_v5/nostall.py ../../../../routex_v5/cd_v5.py --route 2 --seed 1 --output-tag v5_r2
```


## Expected (SUMO 1.28.0, seed 1, travel time in s)

- C + D: Route 1 303, 339, 513, 368, 343, 376; Route 2 237, 236, 237, 282, 349, 360. Total 3,943. The paper has 3,941: R1 S3 and R2 S3 came out 1 s slower here; the cause was not investigated.
- v5 on Dokki: Route 1 303, 339, 513, 365, 343, 377; Route 2 237, 236, 237, 282, 349, 360. Total 3,941 (not part of Table 9).
