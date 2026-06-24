# [202221717-유주연] ICC 제어기 설계 보고서

**과목**: 자동제어 — 2026 봄
**제출일**: 2026-06-24
**팀**: 개인

---

## 1. 설계 개요 (1 페이지)

본 과제의 목표는 통합 차체 제어(Integrated Chassis Control)를 이용하여 차량의 횡방향 안정성, 종방향 제동 성능 및 승차감을 개선하는 것이다. 이를 위해 lateral, longitudinal, vertical controller와 actuator coordinator를 설계하고 다양한 주행 시나리오에서 성능을 검증하였다.

횡방향 제어기에는 PID 기반 yaw-rate tracking 제어기를 적용하였으며, slip angle이 임계값을 초과할 경우 ESC 방식의 yaw moment 제어를 추가하였다. 종방향 제어기에는 PI 기반 속도 추종 제어기와 제동 명령 생성 로직을 적용하였다. 수직 방향 제어기에는 Skyhook 기반 반능동 댐핑 제어를 적용하여 차체 진동을 감소시키고자 하였다.

ctrl_lateral : PID 기반 yaw-rate 추종 + ESC 기반 β-limiter
ctrl_longitudinal : PI 기반 속도 제어 및 제동력 생성
ctrl_vertical : Skyhook damping control
ctrl_coordinator : yaw moment 기반 차동 제동 토크 분배

---

## 2. 수학적 모델링 (1-2 페이지)

제어기 설계를 위해 2-DOF Bicycle Model을 사용하였다.

상태변수:

x = [vy, r]^T

입력:

u = δ

출력:

y = [vy, r]^T

본 모델은 횡방향 속도와 yaw rate를 상태로 가지며 차량의 기본적인 횡동역학 특성을 표현할 수 있다.

가정:

선형 타이어 모델 사용
제어기 설계 시 일정 종속도 가정
좌우 차량 특성 대칭 가정
---

## 3. 제어기 설계 (3-4 페이지)

3.1 Lateral Controller

Yaw-rate error를 이용한 PID 제어기를 설계하였다.

제어입력:

δ_add = Kp e + Ki ∫e dt + Kd de/dt

Slip angle이 임계값 이상일 경우 ESC yaw moment를 생성하였다.

β_threshold = 0.9 × MAX_SLIP_ANGLE

3.2 Longitudinal Controller

속도 오차 기반 PI 제어기를 적용하였다.

Fx = Kp e + Ki ∫e dt

제동 상황에서는 목표 속도와 현재 속도 차이를 이용하여 brake demand를 생성하였다.

3.3 Vertical Controller

Skyhook damping 제어를 적용하였다.

zs_dot × (zs_dot − zu_dot) > 0 인 경우 cMax를 적용하고, 그렇지 않은 경우 cMin을 적용하였다.

3.4 Coordinator

총 제동력을 전후륜 60:40 비율로 분배하였다.

또한 ESC yaw moment를 이용하여 좌우 제동 토크 차동 분배를 수행하였다.
---

## 4. 시뮬레이션 결과 (2-3 페이지)

자동 채점 결과:

Quantitative Score: 39.81 / 70

주요 결과:

A1 sideSlipMax 개선
A4 understeer gradient 목표 달성
A7 Brake-In-Turn 시나리오에서 큰 안정성 향상
D1 통합 시나리오에서 side slip 감소

특히 A7 시나리오에서 ESC yaw moment가 차량 스핀을 억제하는 효과를 보였다.

---

## 5. 분석 + 한계 (1-2 페이지)

가장 성공적인 시나리오는 A7 Brake-In-Turn 시나리오였다. ESC 기반 yaw moment 제어가 차량의 횡방향 안정성을 크게 향상시켰다.

반면 B1 제동 시나리오에서는 stopping distance 개선이 크지 않았다. 향후 실제 ABS slip ratio feedback을 이용한 제어 로직을 추가하면 성능 향상이 가능할 것으로 판단된다.
---

## 6. 참고문헌

[1] ISO 3888-1:2018
[2] ISO 4138:2021
[3] Rajamani, Vehicle Dynamics and Control, Springer, 2012
[4] Wong, Theory of Ground Vehicles, Wiley, 2008

---

## 부록 A — 사용한 AI 도구

info.ai_usage = 'ChatGPT used for controller tuning suggestions and MATLAB debugging';

---

## 부록 B — 본인 sim_params.m 변경사항

```matlab
% 변경 전:
%   CTRL.LAT.Kp = 1.0
%   CTRL.LAT.Ki = 0.1
% 변경 후:
CTRL.LAT.Kp = 2.5
CTRL.LAT.Ki = 0.4
CTRL.LAT.Kd = 0.08
% ...
```
