# Research report — Adaptive ECU Calibration Lab

[Project overview](../README.md) · [한국어](research.ko.md) · [User guide](user-guide.md)

## Research question

Can switching among calibrated controllers and applying bounded offsets improve performance on the same driving task? The experiment extends the torque, pitch and yaw intervention method from my wind-turbine thesis to EV control.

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

## Model and method

The longitudinal model includes rolling resistance, aerodynamic drag, road grade and motor/friction braking. The PI controller with resistance feedforward requests motor-equivalent torque, subject to RPM-dependent torque caps, power and slew-rate limits. Friction braking fills unmet negative torque demand. Battery energy is integrated from motor mechanical power and an illustrative load/speed efficiency curve. SOC is estimated using a nominal 60 kWh capacity. The 80-second simulation uses explicit Euler integration at 0.1 s, with eight 10-second control intervals.

- Case 1: compare three fixed modes.
- Case 2: enumerate all 6,561 mode paths, including fixed paths.
- Case 3: retain the Case 2 incumbent, evaluate single torque perturbations, then perform two coordinate-descent passes over torque offsets (−30, −15, 0, 15, 30 Nm), regen-fraction offsets (−0.2, 0, 0.2), common PI-gain fractional offsets (−0.15, 0, 0.15) and mode choices. Total: 264 evaluations including 40 sensitivity runs; repeated candidates included.

```mermaid
flowchart TD
 A["Same driving task"] --> B["Case 1: fixed modes"]
 A --> C["Case 2: exhaustive paths"]
 C --> D["Case 2 incumbent"]
 D --> E["Case 3: sensitivity + coordinate search"]
 B --> F["Compare metrics and feasibility"]
 D --> F
 E --> F
```

Feasibility: speed RMSE ≤ 4 km/h, absolute distance error ≤ 2%, terminal speed error ≤ 2 km/h. Candidates are ranked by normalized constraint excess first, then

$$J=0.45E/0.5+0.40\mathrm{RMSE}/3+0.14j_{RMS}/2+0.01N_{switch}.$$

E is net kWh, RMSE is km/h and jerk RMS is m/s³. The weights are illustrative. Case 2 contains Case 1; Case 3 retains its incumbent, so the ranking cannot worsen under the same objective and constraints. The Pareto front uses energy and RMSE only.

## Results

### Urban: 1,800 kg, SOC 65%

| Case | J | Net kWh | RMSE (km/h) | RMS jerk (m/s³) |
|---|---:|---:|---:|---:|
| Case 1 | 0.29204 | 0.17769 | 0.83887 | 0.28952 |
| Case 2 | 0.29204 | 0.17769 | 0.83887 | 0.28952 |
| Case 3 | 0.24355 | 0.17658 | 0.36274 | 0.51805 |

All 6,561 paths are feasible. The selected mode sequence for all three cases is 22222222 (0 Eco, 1 Normal, 2 Sport). Case 3 lowers J by 16.60%, RMSE by 56.76% and net energy by 0.62%, but raises jerk by 78.93%.

![Objective comparison](../results/comparison.svg)

![Vehicle response](../results/vehicle_response.png)

### Grade-heavy: 2,200 kg, SOC 30%

| Case | J | Net kWh | RMSE (km/h) | RMS jerk (m/s³) |
|---|---:|---:|---:|---:|
| Case 1 | 0.43690 | 0.35333 | 0.79132 | 0.19139 |
| Case 2 | 0.43690 | 0.35333 | 0.79132 | 0.19139 |
| Case 3 | 0.40235 | 0.35238 | 0.50881 | 0.24809 |

Route, mass and SOC are changed jointly; individual effects cannot be isolated.

### Offset sensitivity

A single torque perturbation is applied to one 10 s interval of the Case 2 incumbent, and the whole driving task is re-simulated. Negative ΔJ is favorable. These are finite perturbations rather than derivatives, and combined offsets must be re-evaluated.

![Sensitivity](../results/sensitivity.svg)

### Forecast mismatch

Plan using 100%, 50% or 0% of the grade profile, then evaluate the selected path on true grade. The evaluation controller retains instantaneous true-grade resistance feedforward; this is an offline planning-mismatch experiment, not online MPC.

| Grade multiplier | True J | True net kWh | True RMSE |
|---:|---:|---:|---:|
| 1 | 0.243552 | 0.176581 | 0.362743 |
| 0.5 | 0.243552 | 0.176581 | 0.362743 |
| 0 | 0.243552 | 0.176581 | 0.362743 |

## Hypotheses

| Hypothesis | Result |
|---|---|
| H1 Mode switching improves performance | No strict improvement in the two tested scenarios. |
| H2 Additional offsets improve the path | Supported within the tested grid and model. |
| H3 Intervention effect depends on conditions | Scenario differences observed; individual factors not isolated. |
| H4 Intervention timing changes the outcome | +30 Nm at 0–10 s lowers J by 0.01456; at 10–20 s it raises J by 0.02500. |
| H5 Forecast accuracy affects performance | No observed difference in this experiment. |

## Reproduction and scope

`node model.test.js` checks the model and the embedded offline model. [Raw results](../results/experiments.json) and [urban candidate CSV](../results/urban_paths.csv) contain the calculated results. The model uses synthetic mode parameters, time-indexed grade and simplified battery/efficiency dynamics; it has no measured vehicle validation or actual CAN/UDS/XCP integration. Case 3 is local search only.

## Conclusion

The wind-turbine study examined the effect of intervention timing and magnitude on state trajectories and cumulative energy. Extending this idea to baseline controller selection demonstrates that additional degrees of freedom need not improve every metric. Here offsets improved the weighted objective while raising jerk, illustrating the importance of evaluating a complete control trajectory under shared constraints rather than optimizing a single input or metric in isolation.
