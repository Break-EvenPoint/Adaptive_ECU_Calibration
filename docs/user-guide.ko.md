# 사용설명서

[메인 README](../README.ko.md) · [English](user-guide.md) · [연구 보고서](research.ko.md)

## 실행

GitHub에서 [standalone.html](../standalone.html)을 열고 **Download raw file**로 저장한 뒤 Chrome 또는 Edge로 연다. 설치나 서버는 필요하지 않으며 기본 도심 실험이 자동 실행된다. 개발용은 `model.js`와 같은 폴더의 `index.html`을 열거나 `python -m http.server 8000` 실행 후 `http://localhost:8000`에 접속한다.

## 1. 주행 조건 (Scenario editor)

urban, grade, highway를 선택하거나 0, 10, …, 80초에 해당하는 목표 속도와 경사 값 9개를 쉼표로 구분해 입력한다. 중간값은 선형 보간한다. 목표 속도는 페달 입력이 아니며 차량은 정지 상태에서 출발한다. 양의 경사는 오르막이다.

| 입력 | 범위 |
|---|---|
| 질량 | 1000–3000 kg |
| 초기 SOC | 10–100% |
| 목표 속도 | 0–130 km/h |
| 경사 | −10%에서 +10% |

## 2. 캘리브레이션 (Calibration editor)

![주행 조건과 캘리브레이션](../results/scenario_calibration.png)

| 모드 | Kp | Ki | Rate (Nm/s) | Regen | 토크 제한 맵 |
|---|---:|---:|---:|---:|---|
| Eco | 55 | 9 | 180 | 0.95 | 0.78, 0.85, 0.90 |
| Normal | 85 | 15 | 320 | 0.80 | 0.95, 1, 1 |
| Sport | 120 | 25 | 650 | 0.65 | 1, 1, 1 |

Kp(Nm/(m/s))는 현재 속도 오차, Ki(Nm/m)는 누적 오차에 대한 반응을 조정한다. Rate는 물리적 한계를 전제로 한 토크 변화율 제한, Regen은 회생제동 한계 비율이다. 맵은 0/4000/8000 RPM에서 기준 240 Nm에 곱하는 비율이다. Kp 0–200, Ki 0–50, Rate 50–1000, Regen 0–1, 맵 0.3–1 범위에서 설정한다.

## 3. 자동 비교 및 결과 해석

입력 변경 후 **Compare Case 1 / 2 / 3**를 누른다. 고정 모드 3개, 이산 경로 6,561개 및 추가 오프셋 국소 탐색을 수행한다. 속도 RMSE 4 km/h 이하, 거리 오차 절댓값 2% 이하, 종료 속도 오차 2 km/h 이하인 경로를 우선한다. 제약 충족 후보에서는 J가 낮을수록 우수하다.

![실험군 비교](../results/case_comparison.png)

| 화면 | 의미 |
|---|---|
| Metrics / Timeline | 목적함수·에너지·RMSE·저크·제약조건·모드 경로 |
| Speed | 목표 속도(회색), Case 1(녹색), Case 2(파란색), Case 3(금색), Manual(보라색) |
| Net energy | 소비 에너지에서 회생 에너지를 뺀 누적값 |
| Torque | 양수는 구동, 음수는 모터 회생 토크 |
| SOC | 배터리 충전량 추정 |
| Scatter / Pareto | Case 2의 제약 충족 후보, 금색은 에너지·RMSE 비지배 해 |
| Heat map | 단일 토크 개입의 ΔJ, 녹색 개선, 적색 악화, 별표 제약 미충족 |

![차량 응답](../results/vehicle_response.png)

![Pareto 및 민감도](../results/offset_sensitivity.png)

## 4. 수동 제어 경로

10초 구간별로 모드와 오프셋을 지정한다. ΔNm은 ±30 Nm, Δregen은 ±0.2, Δgain은 ±0.15 범위다. 토크 오프셋은 제한 적용 전에 더하며 회생 비율에는 Δregen을 더한다. 두 PI 이득에는 1 + Δgain을 곱한다(0.15는 +15%).

**Load Case 3**으로 탐색된 경로를 불러오고 **Run manual path**로 직접 수정한 경로를 평가한다. 개입 시점의 효과를 재현하려면 고정 Sport, 전체 오프셋 0을 기준으로 0–10초와 10–20초에 각각 +30 Nm를 적용한 결과를 비교한다.

![수동 경로](../results/manual_editor.png)

## 5. 예측 실험 및 저장

**Run forecast study**는 경사를 100%, 50%, 0%로 가정해 경로를 탐색하고 실제 경사에서 재평가한다. **Export paths CSV**는 최근 Case 2의 6,561개 경로 요약을 저장한다(전체 시계열은 포함하지 않음). 모드 코드 0 Eco, 1 Normal, 2 Sport.

기준 도심 실험은 질량 1,800 kg, SOC 65%, 경사로 실험은 grade, 2,200 kg, SOC 30%이다. 개발 시 `node model.test.js`로 검증할 수 있다.
