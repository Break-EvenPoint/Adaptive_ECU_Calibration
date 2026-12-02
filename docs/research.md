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

## Mathematical model

The equations follow the implementation in [model.js](../model.js), with integration step $`h=0.1`$ s, $`N=800`$ steps, sample index $`i`$ and control interval $`k=\lfloor i/100\rfloor`$. Speed is in m/s internally; grade $`G`$ is a percentage. Both reference speed and grade are linearly interpolated from nine time knots. Initial speed, distance, motor torque, integral state and net energy are zero.

### 1. Longitudinal dynamics

```math
\begin{aligned}
\theta_i&=\arctan(G_i/100),\\
F_{\mathrm{roll},i}&=mgC_{rr}\cos\theta_i\;\mathbf{1}_{\{v_i>0.001\;\mathrm{or}\;v_{\mathrm{ref},i}>0\}},\\
F_{\mathrm{res},i}&=mg\sin\theta_i+F_{\mathrm{roll},i}+\frac{1}{2}\rho C_d A v_i^{2},\\
m a_i^{*}&=\frac{i_g\eta_d}{r_w}(T_i+T_{b,i})-F_{\mathrm{res},i}.
\end{aligned}
```

Here $`\mathrm{clip}(x,l,u)=\min(u,\max(l,x))`$. $`T_i`$ is signed motor torque after constraints; $`T_{b,i}`$ is non-positive motor-equivalent friction-brake torque. Rolling resistance is suppressed when speed is at most 0.001 m/s and the reference is zero. The grade term is signed, so downhill grade can assist motion.

| Symbol | Model parameter | Value |
|---|---|---:|
| $`m`$ | Vehicle mass (default) | 1,800 kg |
| $`g`$ | Gravity | 9.81 m/s² |
| $`r_w`$ | Wheel radius | 0.32 m |
| $`i_g`$ | Reduction ratio | 9 |
| $`\eta_d`$ | Driveline force factor | 0.94 |
| $`C_{rr}`$ | Rolling resistance coefficient | 0.011 |
| $`\rho`$ | Air density | 1.225 kg/m³ |
| $`C_d`$ | Drag coefficient | 0.28 |
| $`A`$ | Frontal area | 2.3 m² |
| $`C_b`$ | Nominal battery capacity | 60 kWh |

### 2. Mode-dependent ECU and offsets

```math
\begin{aligned}
e_i&=v_{\mathrm{ref},i}-v_i,\\
T_{\mathrm{ff},i}&=r_wF_{\mathrm{res},i}/(i_g\eta_d),\\
T_{\mathrm{req},i}&=T_{\mathrm{ff},i}+(1+\delta_{K,k})(K_{p,q_k}e_i+K_{i,q_k}I_i)+\Delta T_k.
\end{aligned}
```

The selected mode $`q_k`$ determines the following calibration parameters. The common fractional offset $`\delta_{K,k}`$ scales both PI gains; $`\Delta T_k`$ adds to the torque request. Regeneration offset $`\delta_{R,k}`$ acts on the braking cap, not directly on requested torque.

| Mode | $`K_p`$ (Nm/(m/s)) | $`K_i`$ (Nm/m) | Slew $`S_q`$ (Nm/s) | Regen $`R_q`$ | Torque map at 0/4000/8000 RPM |
|---|---:|---:|---:|---:|---|
| Eco | 55 | 9 | 180 | 0.95 | 0.78 / 0.85 / 0.90 |
| Normal | 85 | 15 | 320 | 0.80 | 0.95 / 1 / 1 |
| Sport | 120 | 25 | 650 | 0.65 | 1 / 1 / 1 |

The integral state is updated as $`I_{i+1}=\mathrm{clip}(I_i+h e_i,-30,30)`$ only if the request is within the torque envelope or the error drives an out-of-range request back toward it. Otherwise $`I_{i+1}=I_i`$. The request uses $`I_i`$ before this update. The integral bound is in metres.

### 3. Torque, power and braking constraints

```math
\begin{aligned}
\omega_i&=i_gv_i/r_w,\qquad n_i=60\omega_i/(2\pi),\\
D_i&=\min\left(240M_{q_k}(n_i),\frac{85000}{\max(\omega_i,1)},240\mathbf{1}_{\{SOC_i>10\}}\right),\\
R_i&=\min\left(130\mathrm{clip}(R_{q_k}+\delta_{R,k},0,1),\frac{45000}{\max(\omega_i,1)},130\mathbf{1}_{\{SOC_i<99.5\}}\right).
\end{aligned}
```

```math
\begin{aligned}
T_{\mathrm{des},i}&=\mathrm{clip}(T_{\mathrm{req},i},-R_i,D_i),\\
T_i&=\mathrm{clip}\left(T_{i-1}+\mathrm{clip}(T_{\mathrm{des},i}-T_{i-1},-S_{q_k}h,S_{q_k}h),-R_i,D_i\right),\\
T_{b,i}&=\mathrm{clip}\left(\min(0,T_{\mathrm{req},i})-\min(0,T_i),-350-\min(0,T_i),0\right).
\end{aligned}
```

$`M_q(n)`$ is linear interpolation of the three map values, clamped to the 0–8000 RPM domain. $`D_i`$ and $`R_i`$ are positive drive and regeneration bounds in Nm. The outer clamp takes precedence over the slew limit when the physical envelope changes. Friction braking fills the unmet negative request, with the modeled total negative torque components limited to 350 Nm. The simple SOC thresholds disable drive or regeneration rather than modeling battery current or thermal limits.

### 4. Motor efficiency and battery energy

```math
\begin{aligned}
L_i&=\mathrm{clip}(|T_i|/240,0,1),\\
s_i&=\mathrm{clip}(n_i/8000,0,1),\\
\eta_i&=\mathrm{clip}(0.94-0.09(L_i-0.55)^{2}-0.045(s_i-0.5)^{2},0.75,0.94),\\
P_{m,i}&=T_i\omega_i.
\end{aligned}
```

```math
P_{\mathrm{bat},i}=
\begin{cases}
P_{m,i}/\eta_i,&P_{m,i}\ge 0,\\
0.82\eta_iP_{m,i},&P_{m,i}<0.
\end{cases}
```

```math
\begin{aligned}
E_{i+1}&=E_i+\frac{P_{\mathrm{bat},i}h}{3.6\times 10^{6}},\\
SOC_{i+1}&=SOC_0-100 E_{i+1}/60.
\end{aligned}
```

The efficiency surface is synthetic. Positive battery power is draw; negative battery power is recovery. Net energy equals cumulative draw minus cumulative recovered energy, in kWh. Friction braking does not recover battery energy. Motor speed is evaluated at the start of the integration step; the updated motor torque is used for power.

### 5. Numerical simulation

```math
\begin{aligned}
a_i&=\max(-v_i/h,a_i^{*}),\\
v_{i+1}&=v_i+h a_i,\\
d_{i+1}&=d_i+\frac{1}{2} h(v_i+v_{i+1}),\\
d_{\mathrm{ref},i+1}&=d_{\mathrm{ref},i}+h v_{\mathrm{ref},i}.
\end{aligned}
```

Explicit Euler integrates speed, with a nonnegative-speed constraint. Distance uses trapezoidal integration of actual speed; reference distance uses the left-endpoint sum. Battery energy also uses the left-endpoint speed and the current applied torque. The grade is time-indexed rather than a function of traveled distance. The simplified driveline force factor is used in both directions.

### 6. Metrics and feasibility

```math
\begin{aligned}
\mathrm{RMSE}&=\sqrt{\frac{1}{N}\sum_{i=0}^{N-1}(3.6e_i)^{2}},\\
j_{\mathrm{RMS}}&=\sqrt{\frac{1}{N}\sum_{i=0}^{N-1}\left(\frac{a_i-a_{i-1}}h\right)^{2}},\\
\epsilon_d&=100\frac{d_N-d_{\mathrm{ref},N}}{\max(d_{\mathrm{ref},N},1)},\\
\epsilon_f&=|3.6v_N-v_{\mathrm{ref},f}^{(\mathrm{km/h})}|.
\end{aligned}
```

```math
V=\frac{\max(0,\mathrm{RMSE}-4)}4+\frac{\max(0,|\epsilon_d|-2)}2+\frac{\max(0,\epsilon_f-2)}2.
```

The initial previous acceleration is zero ($`a_{-1}=0`$). RMSE and terminal error are in km/h, distance error in percent, and jerk in m/s³. The implementation ranks candidates lexicographically by $`(V,J)`$ and marks them feasible when $`V<10^{-9}`$. The weighted objective is defined in the search method below.

## Control-path search

A decision path is $`\mathcal{U}=\{(q_k,\Delta T_k,\delta_{R,k},\delta_{K,k})\}_{k=0}^{7}`$. Case 1 keeps the mode constant and all offsets at zero; Case 2 varies the mode with all offsets zero; Case 3 permits all four coordinates to vary within the discrete candidate sets.

- Case 1: compare three fixed modes.
- Case 2: enumerate all 6,561 mode paths, including fixed paths.
- Case 3: retain the Case 2 incumbent, evaluate single torque perturbations, then perform two coordinate-descent passes over torque offsets (−30, −15, 0, 15, 30 Nm), regen-fraction offsets (−0.2, 0, 0.2), common PI-gain fractional offsets (−0.15, 0, 0.15) and mode choices. Total: 264 evaluations including 40 sensitivity runs; repeated candidates included.


![Illustrative control-path search spaces](../results/control_path_spaces.svg)

The diagram illustrates the nested search spaces, not the experimental winning paths. Case 3 has 135 discrete choices per interval (3 modes × 5 torque offsets × 3 regeneration offsets × 3 gain offsets); exhaustive enumeration would require about 1.10 × 10¹⁷ combinations. The implemented search evaluates only a local subset.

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

```math
J=0.45E/0.5+0.40\mathrm{RMSE}/3+0.14j_{RMS}/2+0.01N_{switch}.
```

E is net kWh, RMSE is km/h and jerk RMS is m/s³. The weights are illustrative. Case 2 contains Case 1; Case 3 retains its incumbent, so the ranking cannot worsen under the same objective and constraints. The Pareto front uses energy and RMSE only.


### Objective design and trade-offs

| Component | Weight | Reference scale | Effective marginal cost |
|---|---:|---:|---:|
| Net energy | 0.45 | 0.5 kWh | 0.9 per kWh |
| Speed RMSE | 0.40 | 3 km/h | 0.13333 per km/h |
| RMS jerk | 0.14 | 2 m/s³ | 0.07 per m/s³ |
| Mode switching | 0.01 | 1 switch | 0.01 per switch |

The coefficients are design choices for the initial experiment, not estimates obtained from OEM data, a standard, or fitted preference measurements. Energy and tracking are prioritized at their chosen reference scales; jerk and switching penalize aggressive or unnecessarily complex trajectories. The denominators make the terms dimensionless and are reference scales, not hard limits.

The weights sum to one, but they are not the observed percentage contributions to J. The actual contribution of each term depends on its normalized metric. At fixed values of the other metrics, an additional 0.1 kWh adds 0.09 to J, an additional 1 km/h RMSE adds 0.13333, an additional 1 m/s³ RMS jerk adds 0.07, and one mode switch adds 0.01. One switch therefore requires an improvement equivalent to approximately 0.01111 kWh (11.1 Wh), 0.075 km/h RMSE, or 0.14286 m/s³ jerk to offset its cost, assuming only one other term changes. These are objective equivalences, not physical equivalences.

The constraint-violation metric V is compared before J: the solver ranks (V, J) lexicographically. No improvement in J can compensate for a strictly larger V in this ranking. A zero-violation path is preferred over a positive-violation path; the displayed feasibility flag uses a numerical tolerance.

For the recorded urban Case 2 and Case 3 paths, the objective terms are:

| Component | Case 2 | Case 3 | Change (3 − 2) |
|---|---:|---:|---:|
| Energy | 0.15992 | 0.15892 | -0.00100 |
| Tracking | 0.11185 | 0.04837 | -0.06348 |
| Jerk | 0.02027 | 0.03626 | +0.01600 |
| Switching | 0 | 0 | 0 |
| Total | 0.29204 | 0.24355 | -0.04848 |

![Actual objective component breakdown](../results/objective_breakdown.svg)

The improvement is driven mainly by tracking, rather than energy savings alone. Higher jerk partly cancels that benefit. Changing the weights or reference scales can alter the ranking and potentially the selected paths. A separate weight-sensitivity experiment would require rerunning the search for each alternative objective; comparing these two fixed paths under different weights is not a new optimization. No such weight sweep is claimed here.

## Results

### Urban: 1,800 kg, SOC 65%

| Case | J | Net kWh | RMSE (km/h) | RMS jerk (m/s³) |
|---|---:|---:|---:|---:|
| Case 1 | 0.29204 | 0.17769 | 0.83887 | 0.28952 |
| Case 2 | 0.29204 | 0.17769 | 0.83887 | 0.28952 |
| Case 3 | 0.24355 | 0.17658 | 0.36274 | 0.51805 |

All 6,561 paths are feasible. The selected mode sequence for all three cases is 22222222 (0 Eco, 1 Normal, 2 Sport). Case 3 lowers J by 16.60%, RMSE by 56.76% and net energy by 0.62%, but raises jerk by 78.93%.


#### Selected urban Case 3 path

The mode stays Sport in all eight intervals. The selected offsets from the recorded experiment are:

| Interval (s) | 0–10 | 10–20 | 20–30 | 30–40 | 40–50 | 50–60 | 60–70 | 70–80 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Torque (Nm) | 30 | -15 | 30 | 0 | -30 | 15 | 0 | -15 |
| Regen fraction | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| PI gain (%) | 15 | 15 | 15 | 15 | 15 | 15 | 15 | 0 |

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

```math
\Delta J_{k}(\tau)=J(q^{*},\Delta T_k=\tau)-J(q^{*},\Delta T=0).
```

All other interval offsets are held at zero.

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
