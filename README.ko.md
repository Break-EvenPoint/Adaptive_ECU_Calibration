# Adaptive ECU Calibration Lab

[English](README.md) · [독립 실행 HTML](standalone.html) · [사용설명서](docs/user-guide.ko.md) · [상세 연구 보고서](docs/research.ko.md)

동일 주행 과업에서 고정 주행 모드, 시간별 모드 선택, 추가 제어 오프셋의 성능을 비교하는 전기차 종방향 제어 시뮬레이터.

## 연구 목적

학사논문에서는 풍력터빈 기본 제어기의 토크·피치·요 오프셋을 변경하여 개입 시점과 크기에 따른 상태 궤적 및 누적 에너지를 분석했다. 이번 프로젝트에서는 그 연구 방법을 전기차에 적용하고 기본 제어기의 선택과 추가 캘리브레이션 자유도를 탐색 대상으로 확장한다.

## 실행 화면

![실험군 비교](results/case_comparison.png)

[전체 대시보드](results/dashboard.png) · [수동 경로 편집기](results/manual_editor.png)

## 실행 방법

GitHub에서 [standalone.html](standalone.html)을 열고 **Download raw file**을 선택한 뒤 Chrome 또는 Edge에서 실행한다. 별도 설치와 서버는 필요하지 않으며 기본 도심 비교가 자동 실행된다. 개발용으로는 `model.js`와 같은 폴더에 있는 `index.html`을 열거나 저장소 루트에서 `python -m http.server 8000`으로 실행한다.

## 사용설명서 요약

| 화면 | 조작 방법 |
|---|---|
| Scenario editor | 도심·경사로·고속도로 선택, 질량·SOC·10초 간격 목표 속도와 경사 9개 설정 |
| Calibration editor | PI 이득, 토크 변화율, 회생제동 비율, RPM별 토크 제한 설정 |
| Mode & offset editor | 8개 구간의 모드와 토크(±30 Nm), 회생제동 비율(±0.2), 이득(±15%) 오프셋 설정 |
| Path optimization | Compare Case 1 / 2 / 3로 비교, Load Case 3으로 불러오기, Run manual path로 수동 시험 |
| 예측 및 저장 | Run forecast study로 예측 불일치 시험, Export paths CSV로 Case 2 경로 6,561개 요약 저장 |

![주행 및 캘리브레이션 설정](results/scenario_calibration.png)

제약 충족 여부를 먼저 확인한 뒤 J, 에너지, 속도 오차와 저크를 비교한다. 입력 범위, 수동 개입 및 그래프 해석은 [상세 사용설명서](docs/user-guide.ko.md)를 참고한다.

## 시스템 구성

```mermaid
flowchart LR
 A["목표 속도 / 경사"] --> B["PI + 저항 보상"]
 C["모드 경로 / 오프셋"] --> B
 B --> D["토크 / 출력 / 변화율 제한"]
 D --> E["전기차 종방향 동역학"]
 E --> F["속도 / SOC / 에너지"]
 F --> B
 F --> G["목적함수 / 제약 평가"]
```

## 지배방정식 및 제어 모델

차량 종방향 동역학, 모드별 ECU 제어 및 배터리 에너지 계산을 연결한다. 아래 수식은 [model.js](model.js)의 구현을 기준으로 한다.

**차량 운동방정식.** 모터 토크 $`T_m`$과 음수로 정의한 모터 등가 마찰제동 토크 $`T_b`$를 사용한다.

```math
\begin{aligned}
m\dot{v}&=\frac{i_g\eta_d}{r_w}(T_m+T_b)-F_{\mathrm{res}},\\
F_{\mathrm{res}}&=mg\sin\theta+F_{\mathrm{roll}}+\frac{1}{2}\rho C_dAv^{2}.
\end{aligned}
```

여기서 $`i_g`$는 감속비, $`r_w`$는 바퀴 반지름, $`\eta_d`$는 구동계 힘 전달계수이며, 주행저항은 경사·구름저항·공기저항으로 구성된다.

**ECU 제어식.** 선택한 주행 모드를 $`q`$, 속도 오차를 $`e=v_{\mathrm{ref}}-v`$, 제한된 적분 상태를 $`I`$로 정의한다.

```math
T_{\mathrm{req}}=\frac{r_wF_{\mathrm{res}}}{i_g\eta_d}+(1+\delta_K)(K_{p,q}e+K_{i,q}I)+\Delta T.
```

토크 요청에는 RPM별 토크 상한, 출력 및 변화율 제한을 적용한다. 추가 오프셋 $`\delta_R`$은 회생제동 한계를 조절한다.

**배터리 에너지.** 모터 출력은 $`P_m=T_m\omega_m`$이며, $`\omega_m=i_gv/r_w`$이다. 부하·회전속도별 효율을 적용한 배터리 출력을 시간 적분해 순소비 에너지(kWh)를 계산한다.

```math
E_{\mathrm{net}}=\frac{1}{3.6\times10^{6}}\int_0^{80}P_{\mathrm{bat}}(t)\,dt.
```

수치 적분 간격은 0.1초다. 물리 파라미터, 구동·제동 제약, 효율 맵 및 수치 적분의 세부 수식은 [상세 수학적 모델](docs/research.ko.md#수학적-모델)을 참고한다.

## 실험 방법

| 실험군 | 탐색 공간 |
|---|---|
| Case 1 | Eco·Normal·Sport 고정 모드 3개 |
| Case 2 | 10초 단위 8구간의 3⁸ = 6,561개 경로 전수 탐색 |
| Case 3 | Case 2 최선 경로에서 추가 오프셋 및 모드 국소 탐색 (민감도 포함 264회 평가) |

80초 동안 0.1초 간격으로 계산한다. 제약 초과량을 우선 비교하고 순에너지, 속도 RMSE, RMS 저크 및 모드 전환 횟수의 가중합을 최소화한다.

### 최적화 목적함수

10초 단위 8개 구간의 결정 변수는 $`(q_k,\Delta T_k,\delta_{R,k},\delta_{K,k})`$이며 $`k=0,\ldots,7`$이다. 정규화된 제약 초과량을 우선 비교하고 다음 목적함수를 최소화한다.

```math
J=0.45\frac{E_{\mathrm{net}}}{0.5}+0.40\frac{\mathrm{RMSE}}{3}+0.14\frac{j_{\mathrm{RMS}}}{2}+0.01N_{\mathrm{switch}}.
```

공통 제약은 속도 RMSE 4 km/h 이하, 거리 오차 절댓값 2% 이하, 최종 속도 오차 2 km/h 이하이다. 에너지는 kWh, RMS 저크는 m/s³ 단위이며 가중치와 정규화 기준은 비교 실험을 위해 설정했다.

## 실험 결과

도심 주행, 차량 질량 1,800 kg, SOC 65%.

| 실험군 | J | 순에너지(kWh) | RMSE(km/h) | RMS 저크(m/s³) |
|---|---:|---:|---:|---:|
| Case 1 | 0.29204 | 0.17769 | 0.83887 | 0.28952 |
| Case 2 | 0.29204 | 0.17769 | 0.83887 | 0.28952 |
| Case 3 | 0.24355 | 0.17658 | 0.36274 | 0.51805 |

세 경로 모두 주행 제약을 충족했다. Case 2는 고정 Sport와 동일했으며 Case 3은 목적함수 16.60%, 속도 RMSE 56.76%, 순에너지 0.62% 감소를 보였지만 RMS 저크는 78.93% 증가했다.

![목적함수 비교](results/comparison.svg)

![차량 응답과 에너지](results/vehicle_response.png)

![Pareto 및 민감도](results/offset_sensitivity.png)

경사로 조건(2,200 kg, SOC 30%)에서도 Case 2는 고정 Sport였고 Case 3의 J는 0.4369에서 0.4023으로 감소했다. 동일한 +30 Nm의 개입도 0–10초에는 J가 0.01456 감소하고 10–20초에는 0.02500 증가했다. 도심 경사 예측 불일치 실험에서는 세 예측 조건의 평가 결과가 같았다. 질량·SOC의 개별 효과와 온라인 예측 정확도의 효과는 분리해 검증하지 않았다.

[모델·제약·H1–H5 상세 분석](docs/research.ko.md) · [실험 원본](results/experiments.json) · [도심 전체 탐색 경로](results/urban_paths.csv)

## 저장소 구성

| 경로 | 내용 |
|---|---|
| `index.html` | 웹앱 인터페이스 및 진입점 |
| `model.js` | 동역학·ECU 제어·경로 탐색 |
| `standalone.html` | 독립 실행 웹앱 |
| `model.test.js` | 선택적 자동 검증 코드 |
| `docs/` | 한영 연구 보고서 및 사용설명서 |
| `results/` | 실험 데이터·그래프·실행 사진 |

`node model.test.js`로 모델 및 독립 실행 파일의 일치 여부를 검사할 수 있다. 비교 실험용 캘리브레이션과 단순화된 차량 모델을 사용하며 Case 3은 국소 탐색 결과다.

## 결론 및 연구를 통해 얻은 경험

학사논문에서 출발한 제어 경로 탐색 방법을 전기차의 주행 모드 선택과 캘리브레이션 문제로 확장했다. 이번 실험에서는 모드 전환 자체가 아니라 추가 오프셋에서 성능 개선이 나타났다. 속도 추종과 에너지 소비가 개선되더라도 승차감 지표는 악화될 수 있음을 확인했다. 차량 동역학, 제어기, 경로 탐색과 결과 시각화를 하나의 환경으로 연결하면서 개별 파라미터가 아닌 시스템 전체의 응답과 제약을 통해 제어 성능을 평가하는 방법을 구체화할 수 있었다.
