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

## Governing equations

The simulation couples longitudinal vehicle dynamics, a mode-dependent ECU and battery energy accounting. All equations below correspond to [model.js](model.js).

**Vehicle dynamics.** With signed motor torque $`T_m`$ and non-positive motor-equivalent friction-brake torque $`T_b`$,

```math
\begin{aligned}
m\dot{v}&=\frac{i_g\eta_d}{r_w}(T_m+T_b)-F_{\mathrm{res}},\\
F_{\mathrm{res}}&=mg\sin\theta+F_{\mathrm{roll}}+\frac{1}{2}\rho C_dAv^{2}.
\end{aligned}
```

Here $`i_g`$ is the reduction ratio, $`r_w`$ the wheel radius and $`\eta_d`$ the simplified driveline force factor. The resistance comprises road grade, rolling resistance and aerodynamic drag.

**ECU control.** For selected mode $`q`$, speed error $`e=v_{\mathrm{ref}}-v`$ and bounded integral state $`I`$,

```math
T_{\mathrm{req}}=\frac{r_wF_{\mathrm{res}}}{i_g\eta_d}+(1+\delta_K)(K_{p,q}e+K_{i,q}I)+\Delta T.
```

The torque request is subject to RPM-dependent torque caps, power limits and slew-rate limits. The regeneration cap is adjusted by the additional offset $`\delta_R`$.

**Battery energy.** Motor power is $`P_m=T_m\omega_m`$, where $`\omega_m=i_gv/r_w`$. Battery power accounts for load-dependent and speed-dependent efficiency, and net energy is its time integral (in kWh).

```math
E_{\mathrm{net}}=\frac{1}{3.6\times10^{6}}\int_0^{80}P_{\mathrm{bat}}(t)\,dt.
```

The simulation uses a 0.1 s time step. See the [complete mathematical model](docs/research.md#mathematical-model) for parameters, torque/braking constraints, efficiency maps, numerical integration and the exact performance metrics.

## Experimental method

| Case | Search space |
|---|---|
| 1 | Three fixed modes: Eco, Normal and Sport |
| 2 | All 3⁸ = 6,561 mode paths across eight 10-second intervals |
| 3 | Case 2 incumbent plus bounded offsets; local coordinate search (264 evaluations including sensitivity runs) |

Each simulation runs for 80 s with a 0.1 s integration step. Candidates are ranked by constraint violation first, then a weighted objective combining net energy, speed RMSE, RMS jerk and switching count.


![Illustrative control-path search spaces](results/control_path_spaces.svg)

The diagram illustrates the nested search spaces, not the experimental winning paths. Case 3 has 135 discrete choices per interval (3 modes × 5 torque offsets × 3 regeneration offsets × 3 gain offsets); exhaustive enumeration would require about 1.10 × 10¹⁷ combinations. The implemented search evaluates only a local subset.

### Optimization objective

A path is represented by eight interval decisions $`(q_k,\Delta T_k,\delta_{R,k},\delta_{K,k})`$, for $`k=0,\ldots,7`$. Rank by normalized constraint violation first, then minimize

```math
J=0.45\frac{E_{\mathrm{net}}}{0.5}+0.40\frac{\mathrm{RMSE}}{3}+0.14\frac{j_{\mathrm{RMS}}}{2}+0.01N_{\mathrm{switch}}.
```

The shared task constraints are speed RMSE ≤ 4 km/h, absolute distance error ≤ 2%, and terminal speed error ≤ 2 km/h. Energy is in kWh and RMS jerk in m/s³. The weights and normalizing scales define this experiment; they are not fitted OEM targets.


#### Weight selection and interpretation

| Component | Weight | Reference scale | Effective marginal cost |
|---|---:|---:|---:|
| Net energy | 0.45 | 0.5 kWh | 0.9 per kWh |
| Speed RMSE | 0.40 | 3 km/h | 0.13333 per km/h |
| RMS jerk | 0.14 | 2 m/s³ | 0.07 per m/s³ |
| Mode switching | 0.01 | 1 switch | 0.01 per switch |

The coefficients are design choices for the initial experiment, not estimates obtained from OEM data, a standard, or fitted preference measurements. Energy and tracking are prioritized at their chosen reference scales; jerk and switching penalize aggressive or unnecessarily complex trajectories. The denominators make the terms dimensionless and are reference scales, not hard limits. See [objective design and trade-offs](docs/research.md#objective-design-and-trade-offs).

## Results

Urban: 1,800 kg, SOC 65%.

| Case | J | Net kWh | RMSE (km/h) | RMS jerk (m/s³) |
|---|---:|---:|---:|---:|
| Case 1 | 0.29204 | 0.17769 | 0.83887 | 0.28952 |
| Case 2 | 0.29204 | 0.17769 | 0.83887 | 0.28952 |
| Case 3 | 0.24355 | 0.17658 | 0.36274 | 0.51805 |

All three selected paths meet the task constraints. Case 2 ties fixed Sport; Case 3 reduces J by 16.60%, speed RMSE by 56.76% and net energy by 0.62%, while RMS jerk increases by 78.93%.

![Objective comparison](results/comparison.svg)

![Objective component breakdown](results/objective_breakdown.svg)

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
