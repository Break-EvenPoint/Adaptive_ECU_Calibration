# Adaptive ECU Calibration Lab

[한국어](README.ko.md) · [Standalone HTML](standalone.html) · [User guide](docs/user-guide.md) · [Research report](docs/research.md)

A browser-based EV longitudinal control simulator comparing fixed driving modes, time-dependent mode scheduling and bounded control offsets under the same driving task.

## Motivation

My wind-turbine thesis investigated how the timing and magnitude of torque, pitch and yaw offsets affect system trajectories and cumulative energy. This project extends that question to EV control by including baseline mode selection and additional calibration freedom.

## Dashboard

![Case comparison](results/case_comparison.png)

[Full dashboard](results/dashboard.png) · [Manual path editor](results/manual_editor.png)

## Quick start

Open [standalone.html](standalone.html) on GitHub, select **Download raw file**, and open the saved HTML in Chrome or Edge. No installation or local server is required. The default urban comparison runs automatically. For development, open `index.html` with `model.js` in the same folder or serve the repository using `python -m http.server 8000`.

## How to use

| Section | Operation |
|---|---|
| Scenario editor | Select urban, grade or highway. Set mass, SOC and nine speed/grade values at 10 s intervals. |
| Calibration editor | Set PI gains, torque slew limit, regeneration fraction and RPM-dependent torque cap. |
| Mode & offset editor | Choose eight modes and specify torque (±30 Nm), regen (±0.2) and gain (±15%) offsets. |
| Path optimization | Compare Case 1 / 2 / 3; Load Case 3; Run manual path. |
| Forecast / CSV | Run forecast study; Export paths CSV (6,561 Case 2 summaries). |

![Scenario and calibration editor](results/scenario_calibration.png)

Check feasibility before comparing J, energy, speed error and jerk. See the [illustrated guide](docs/user-guide.md) for input ranges, manual offsets and graph interpretation.

## System architecture

```mermaid
flowchart LR
 A["Reference speed / grade"] --> B["PI + resistance feedforward"]
 C["Mode schedule / offsets"] --> B
 B --> D["Torque / power / slew limits"]
 D --> E["EV longitudinal dynamics"]
 E --> F["Speed / SOC / energy"]
 F --> B
 F --> G["Objective / feasibility"]
```

## Experimental method

| Case | Search space |
|---|---|
| 1 | Three fixed modes: Eco, Normal and Sport |
| 2 | All 3^8 = 6,561 mode paths across eight 10-second intervals |
| 3 | Case 2 incumbent plus bounded offsets; local coordinate search (264 evaluations including sensitivity runs) |

Each simulation runs for 80 s with a 0.1 s integration step. Candidates are ranked by constraint violation first, then a weighted objective combining net energy, speed RMSE, RMS jerk and switching count.

## Results

Urban: 1,800 kg, SOC 65%.

| Case | J | Net kWh | RMSE (km/h) | RMS jerk (m/s³) |
|---|---:|---:|---:|---:|
| Case 1 | 0.29204 | 0.17769 | 0.83887 | 0.28952 |
| Case 2 | 0.29204 | 0.17769 | 0.83887 | 0.28952 |
| Case 3 | 0.24355 | 0.17658 | 0.36274 | 0.51805 |

All three selected paths meet the task constraints. Case 2 ties fixed Sport; Case 3 reduces J by 16.60%, speed RMSE by 56.76% and net energy by 0.62%, while RMS jerk increases by 78.93%.

![Objective comparison](results/comparison.svg)

![Vehicle response](results/vehicle_response.png)

![Pareto distribution and sensitivity](results/offset_sensitivity.png)

The grade-heavy scenario (2,200 kg, SOC 30%) also selects fixed Sport in Case 2; Case 3 reduces J from 0.4369 to 0.4023. A +30 Nm offset reduces J by 0.01456 at 0–10 s but increases J by 0.02500 at 10–20 s. The urban forecast-mismatch experiment returns the same evaluated result at all three grade multipliers. These tests do not isolate the individual mass/SOC effects or online forecast accuracy.

[Detailed model, constraints and H1–H5 results](docs/research.md) · [Raw experiments](results/experiments.json) · [Urban search CSV](results/urban_paths.csv)

## Repository structure

| Path | Contents |
|---|---|
| `index.html` | Dashboard source and browser entry point |
| `model.js` | Dynamics, ECU control and path search |
| `standalone.html` | Offline single-file application |
| `model.test.js` | Optional automated model checks |
| `docs/` | Bilingual research report and user guide |
| `results/` | Simulation data, figures and screenshots |

Run `node model.test.js` to check the model and offline-file consistency. The simulation uses synthetic calibration values and a simplified vehicle model; Case 3 is a local search, not a global optimum.

## Conclusion and lessons learned

This project extends the control-path exploration approach from my wind-turbine thesis to EV driving-mode selection and calibration. In the tested scenarios, improvements came from additional offsets rather than mode switching alone. Better tracking and energy consumption came at the cost of increased jerk. Connecting dynamics, feedback control, path search and visualization in one environment illustrates a system-level approach to evaluating control performance against multiple objectives and constraints.
