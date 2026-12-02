# User guide

[Project overview](../README.md) · [한국어](user-guide.ko.md) · [Research report](research.md)

## Launch

Download [standalone.html](../standalone.html) using GitHub's **Download raw file**, then open it in Chrome or Edge. The default urban comparison starts automatically. No installation or server is required. To work with the split source, open `index.html` beside `model.js` or serve the repository with `python -m http.server 8000` and visit `http://localhost:8000`.

## 1. Scenario editor

Select urban, grade or highway. Enter exactly nine comma-separated values at 0, 10, …, 80 seconds for both speed and grade. Intermediate values are linearly interpolated. Speed is a reference, not pedal position. The vehicle starts at rest. Positive grade is uphill.

| Input | Range |
|---|---|
| Mass | 1000–3000 kg |
| Initial SOC | 10–100% |
| Reference speed | 0–130 km/h |
| Road grade | −10 to +10% |

## 2. Calibration editor

![Scenario and calibration](../results/scenario_calibration.png)

| Mode | Kp | Ki | Rate (Nm/s) | Regen | Torque cap map |
|---|---:|---:|---:|---:|---|
| Eco | 55 | 9 | 180 | 0.95 | 0.78, 0.85, 0.90 |
| Normal | 85 | 15 | 320 | 0.80 | 0.95, 1, 1 |
| Sport | 120 | 25 | 650 | 0.65 | 1, 1, 1 |

Kp (Nm/(m/s)) responds to speed error, Ki (Nm/m) to accumulated error. Rate is the torque slew limit subject to the physical envelope; Regen is a fraction of the nominal regenerative cap. Map values multiply nominal 240 Nm at 0, 4000 and 8000 RPM. Allowed Kp 0–200, Ki 0–50, Rate 50–1000, Regen 0–1, map 0.3–1.

## 3. Compare cases

Click **Compare Case 1 / 2 / 3** after changing inputs. The app searches three fixed modes, 6,561 discrete paths, then bounded offsets via local search. The status displays candidate counts. Feasibility requires speed RMSE ≤ 4 km/h, absolute distance error ≤ 2% and terminal speed error ≤ 2 km/h. Lower J is preferred among feasible candidates.

![Case comparison](../results/case_comparison.png)

| Plot | Interpretation |
|---|---|
| Metrics / timeline | Objective, energy, RMSE, jerk, constraints and mode sequence |
| Speed | Gray reference; green Case 1; blue Case 2; gold Case 3; purple manual |
| Net energy | Cumulative battery draw minus regeneration |
| Torque | Positive drive, negative regenerative motor torque |
| SOC | Estimated charge percentage |
| Scatter / Pareto | Feasible Case 2 paths; gold points are non-dominated in energy and RMSE |
| Heat map | ΔJ from one torque offset: green favorable, red unfavorable, asterisk infeasible |

![Vehicle trajectories](../results/vehicle_response.png)

![Pareto and sensitivity](../results/offset_sensitivity.png)

## 4. Manual intervention

Select a mode for each 10-second interval. ΔNm is bounded to ±30 Nm; Δregen to ±0.2; Δgain to ±0.15 (+0.15 means +15%). Torque offsets are added before actuator limits; regen offsets are added to the regen fraction; gain offsets multiply both PI gains by 1 + Δgain.

**Load Case 3** copies the selected path. **Run manual path** evaluates your edited path alongside the comparison. To reproduce the timing experiment use fixed Sport, all offsets zero, and compare +30 Nm at 0–10 s versus 10–20 s, changing only that interval.

![Manual path editor](../results/manual_editor.png)

## 5. Forecast and export

**Run forecast study** plans using grade multipliers 1, 0.5 and 0, then evaluates under true grade. **Export paths CSV** exports the latest 6,561 Case 2 candidate summaries, not complete time series. Mode digits are 0 Eco, 1 Normal and 2 Sport.

The baseline urban experiment uses 1,800 kg and SOC 65%; the grade-heavy example uses the grade preset, 2,200 kg and SOC 30%. Optional developer verification: `node model.test.js` from the repository root.
