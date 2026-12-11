# 원문·공개 코드와 TVC 연구 구현의 대응

2026-11-07. 오프라인 연구 전용. 실제 비행 코드·설정·배포는 변경하지 않는다. 이 문서는 문헌의 구현 근거와 적용 한계를 소유한다. 실행 결과와 최종 선택은 이 폴더의 연구 보고서가 소유한다. 이전 구현의 문제는 [기존 감사](../METHOD_AUDIT.md)에 남긴다.

**이번 비교에서 정당한 이름은 ‘원 논문의 특정 식을 우리 TVC에 적용한 연구 구현’이다. 원래 항공기·센서·학습 데이터·비행 성능의 재현은 아니다.** PID는 그대로 비교군으로 유지한다. 즉시 구현할 근거가 충분한 세 갈래는 (1) 액추에이터 상태를 모델로 추정하는 INDI, (2) ESO 외란 보상, (3) Neural-Fly의 DAIML 표현 학습과 복합 적응 법칙이다. 기존의 작은 특징 학습기를 Neural-Fly나 ALPaCA라고 부르지 않는다.

## 1. 확인 범위와 출처 기록

12개 주 출처를 검토했다. 원문·검토 범위·공개 코드 존재 여부·파일별 commit과 SHA-256은 [sources.json](sources.json)에 기록한다. 공개 코드는 `out/attitude_learning/flight_domain/literature_sources/`에 읽기용으로만 받았다. 그 코드를 실행하거나 비행 패키지에 복사하지 않았다. commit은 검토 시점의 버전이며 논문 실험에 사용한 commit이라는 뜻은 아니다.

Neural-Fly의 확인한 commit 전체 tree에는 `LICENSE`/`COPYING` 파일이 없었다. 따라서 permissive license라고 가정하거나 원 코드를 복제하지 않는다. 이 연구의 NumPy 학습기는 출판된 알고리즘을 독립적으로 구현하고 원문·공개 구현에 출처를 붙인다.

| 출처 | 검토한 핵심 | 우리 적용에서 지켜야 할 구분 |
|---|---|---|
| [Smeur·Chu·de Croon, JGCD 2016](https://doi.org/10.2514/1.G001490) | 지연·제어 효과도·회전 관성을 다루는 adaptive INDI | 저자 저장소의 초록과 관련 구현을 확인했다. 원문 PDF는 접근 실패하여 이 논문의 세부식을 직접 확인했다고 주장하지 않는다. |
| [Cyclone, JGCD 2019 / arXiv v2](https://arxiv.org/html/1802.00714v2) | §2.2의 incremental inversion, 명령 기반 액추에이터 모델, 필터 정합 | 액추에이터 센서가 없으면 무조건 불가능하다는 주장은 틀리다. 대신 모델 상태의 정확도가 조건이다. |
| [Neural-Fly, Science Robotics 2022 / arXiv v2](https://arxiv.org/html/2205.06908v2) | 식 7–9 복합 적응, DAIML, 공식 학습 코드 | 원래는 위치/힘 외란 학습과 별도 자세 루프다. 여기서는 각가속도 잔차와 TVC로 바꾼다. |
| [LINDI / NA-INDI, 2026 revision](https://arxiv.org/html/2503.09441v2) | 센서 기반 INDI 교사 신호를 학습해 배포 시 RPM 의존을 줄이는 구조 | 원 논문 학습에는 RPM이 있다. 우리 명령 모델 잔차는 같은 정답 신호가 아니다. 공식 실행 코드 미발견. |
| [L1Quad, arXiv 2302.07208](https://arxiv.org/html/2302.07208) | 상태 예측기, piecewise-constant 적응, matched 성분 LPF | 단순 잔차 LPF나 ESO를 L1이라고 부르면 안 된다. 원 보장은 우리 느린 서보에 자동 적용되지 않는다. |
| [GP-MPC, RA-L 2021](https://arxiv.org/abs/2102.05773) | 공력 잔차 GP를 유한시간 최적제어 모델에 삽입 | GP 예측을 PID에 더한 것과 MPC는 다르다. 최적화와 제약을 실제로 풀어야 한다. |
| [Real-time Neural MPC](https://arxiv.org/html/2203.07747v2) | 신경망 잔차와 그 미분을 최적제어 계산에 연결 | 작은 신경망 head만으로 Neural MPC 재현이라고 할 수 없다. |
| [Herbst, Control Theory and Technology 2021](https://arxiv.org/html/2011.01044v3) | 연속/이산 ESO, 정확한 이산 이득, 입력 제한과 windup | 첫 번째 각속도 상태에 대한 2상태 ESO를 가져온다. 전체 ADRC 제어기 재현은 아니다. |
| [Shim 외, DOB tutorial 2016](https://arxiv.org/html/1601.02075v2) | Q-filter와 nominal inverse, 안정성 조건과 제한 | 지연·누락된 액추에이터 동특성·잡음이 큰 상황에서 관측 대역폭을 무조건 높이지 않는다. |
| [ALPaCA, WAFR 2018](https://arxiv.org/html/1807.08912) | 학습한 특징·사전분포, Bayesian head, 예측 분산과 NLL | ridge query MSE만 있는 기존 특징 학습기는 전체 ALPaCA가 아니다. |
| [Linsen 외, ICRA 2022](https://doi.org/10.1109/ICRA46639.2022.9811938) | 전기 TVC의 NMPC, 입력 변화율 제약, 외란·액추에이터 offset EKF | 가장 직접적인 TVC 선행 사례다. 연결된 비행 repo는 현재 404; 공식 PolyMPC 문서의 모델/OCP 코드를 확인했다. |
| [E-Rocket, 2025](https://arxiv.org/html/2512.06535v1) | 동축 반전 로터·2축 짐벌·Pi/PX4, PID 실제 비행 | ‘이 플랫폼에서 학습 제어가 필요하다’는 전제를 두지 않는다. PID도 실증된 중요한 비교군이다. |

## 2. 바로 구현할 세 방법의 식과 범위

아래에서 `omega`는 몸체 각속도, `alpha`는 각가속도, `delta`는 두 짐벌 각, `H`는 같은 이산 저역통과 필터다. `e_rate = omega_ref - omega`로 부호를 고정한다. 실제 링 각·RPM·손 토크는 측정되지 않으므로 추정치에 항상 hat을 붙여 해석한다.

### 2.1 Cyclone 계열 액추에이터 공간 INDI

국소 선형화에서 `alpha ≈ alpha_f + G(delta_c - delta_hat_f)`이므로

```text
delta_c = delta_hat_f + G(T_hat_f, delta_hat_f)^† (nu - alpha_f)
nu = K_rate (omega_ref - omega)   [현재 연구의 가상입력 선택]
```

`G`는 몸체 각가속도에 대한 링 각의 미분이다. 여기서는 실제 `vehicle.yaml` 관성·추력축·레버암으로 계산한다. command → 지연/속도 제한/서보 동특성 → `delta_hat`를 적분하고, 각가속도와 동일한 `H`로 필터링해야 한다. 현재 Paparazzi 구현은 필터된 액추에이터의 예측 가속도를 측정 가속도에서 빼고 다시 배분하는 형태이며, 상수 `G`에서는 위 식과 동등하다. 그러므로 ‘잔차 형태면 INDI가 아니다’라는 단순 기준도 옳지 않다. [Cyclone §2.2](https://arxiv.org/html/1802.00714v2), [Paparazzi 필터·잔차·배분 코드](https://github.com/paparazzi/paparazzi/blob/95be6651dfbbf067004cdb13c1804188979529cb/sw/airborne/firmwares/rotorcraft/stabilization/stabilization_indi.c#L595).

PID 대비 가능한 이점은 현재 가속도에 이미 나타난 미지 토크를 증분식으로 상쇄하는 것이다. 반면 링 반작용은 동적 효과다. 정적 `G`만으로 반작용·30 ms 지연·공진을 완전히 역산하지 않는다. 명령 각을 실제 각으로 쓰거나 필터가 다른 신호를 빼면 이점이 사라질 수 있다. 여기서는 모델 기반 각, 물리 제한, 실측 주기, 명령 이력으로 시험하되 **온라인 효과도 식별·원 논문의 모든 allocation 기능·안정성 보장까지 구현했다고 주장하지 않는다**.

### 2.2 Herbst 식의 각속도 ESO

각속도 식을 `omega_dot = alpha_nominal + d`로 쓰고, 일정한 `d`를 확장 상태로 놓는다. 매 표본에서 예측 후 현재 측정으로 보정한다.

```text
z = exp(-omega_observer * dt)
L1 = 1 - z²;             L2 = (1-z)² / dt
omega_pred = omega_hat + dt (alpha_nominal + d_hat)
innovation = omega_measured - omega_pred
omega_hat <- omega_pred + L1 innovation
d_hat     <- d_hat + L2 innovation
```

이는 Herbst Table VI의 1차 plant current observer를 각속도에 적용한 것이다. `alpha_nominal`에는 이전에 실제로 보낸 명령을 거친 액추에이터 모델이 들어가야 한다. 요청 모멘트를 곧바로 전달된 모멘트로 간주하지 않는다. 이 관측기는 자이로를 수치 미분하지 않는 장점이 있다. `d_hat`만 빼면서 기존 I를 동시에 자유롭게 적분시키지 않고, 모델 내 CG/자이로 항과 별도 잔차의 담당을 정한다. [Herbst §V-A](https://arxiv.org/html/2011.01044v3), [독립 구현 pyadrc의 이산식](https://github.com/onguntoglu/pyadrc/blob/f870b43315e22bc0a7a6581cbb75ba67040a412a/pyadrc/pyadrc.py#L163).

이것은 **ESO를 쓴 모델 보상 비교군**이며 L1Quad도 전체 ADRC도 아니다. 신호가 크다고 관측 대역폭을 올리는 방식은 피한다. 느린 서보를 누락하면 제어기 자신의 전달 지연을 외란으로 보고 다시 공격적으로 보상할 수 있다. [DOB의 unmodelled-dynamics/noise 제한](https://arxiv.org/html/1601.02075v2#S8)을 근거로 대역폭은 훈련/개발 시나리오에서 정하고 평가에는 고정한다.

### 2.3 Neural-Fly의 복합 적응과 DAIML

원 논문 식 7–9를 `d_hat = Phi a`, `s = omega - omega_ref = -e_rate` 표기로 옮기면 다음과 같다.

```text
u = model_feedforward - K s - Phi a
a_dot = -lambda a - P Phiᵀ R^-1(Phi a - y) + P Phiᵀ s
P_dot = -2 lambda P + Q - P Phiᵀ R^-1 Phi P
```

`Q`는 시간이 지나도 적응 여지를 남긴다. weight leak만 넣고 covariance가 계속 줄어드는 기존 RLS와 다르다. 우리 잔차 라벨이 `H(alpha_measured-alpha_nominal)`이면 **예측 항은 `H(Phi(x))`와 그 라벨**, 출력·tracking 항은 현재 `Phi(x)`를 쓴다. 일반적으로 `H(Phi(x)) != Phi(H(x))`다. 이 정합은 우리 센서/라벨에 맞춘 수정이고 원문 그대로의 force 실험은 아니다. [원문 식 7–9](https://arxiv.org/html/2205.06908v2).

공식 DAIML 학습은 조건별 support에서 선형 head를 구하고, query에서 예측 MSE와 조건 분류기의 CE를 함께 쓴다. 특징은 `MSE - alpha CE`를 최소화하고 분류기는 CE를 최소화한다. LS head를 거친 미분도 필요하다. 원 코드 설정은 **support 32, query 256**, adversary 가중치 `.01`, head norm cap `10`, 층 spectral norm cap `2`, encoder `50/60/50 → 5 + constant`, classifier `20 → domains`, 학습률 `5e-4`다. 분류기 갱신 확률은 `1/frequency_h`다. [공식 notebook](https://github.com/aerorobotics/neural-fly/blob/0ed50246b1f1db194e8f0726749351636d3501bf/training-and-validation.ipynb), [공식 모델](https://github.com/aerorobotics/neural-fly/blob/0ed50246b1f1db194e8f0726749351636d3501bf/mlmodel.py).

현재 연구의 chronological support/query, 정합 필터, 작은 ridge, 줄인 학습 횟수, 토크/각가속도 출력, 포화 때 head 동결은 **명시적인 TVC 연구 수정**이다. 원 저자 데이터와 훈련 수렴을 재현한 것으로 표시하지 않는다. 특히 `PID + 신경망`이라는 모양만으로 DAIML이라고 부를 수 없다. 공식 repo는 학습 자료의 근거이며 원 비행 제어기 전체를 검토했다는 뜻도 아니다.

정합 필터를 고쳐도 시간 정렬이 완벽해지는 것은 아니다. 현재 특징은 해당 구간 시작의 causal 상태이고 차분 각가속도는 그 구간 평균이다. 약 반 표본의 대표시점 차이가 남는다. 이것은 이전의 ‘필터된 라벨 대 필터하지 않은 basis’ 문제와 다른 잔여 근사다. 원 공식 분류기처럼 domain adversary는 현재 raw basis를 보고, residual prediction은 정합 필터된 basis를 보는 점도 학습 문서에 남긴다.

## 3. 다른 방법을 제대로 구현했다고 말할 조건

| 방법 | PID보다 나아질 수 있는 구조적 이유 | 필수 신호/구현 | 이번 범위의 결론 |
|---|---|---|---|
| LINDI/NA-INDI | INDI의 보상 교사 신호를 상태 기반 함수로 근사 | 원 교사 신호 구성, 입력/출력 단위, 데이터 분할, geometric controller와 보상 연결 | RPM 교사를 우리 명령 모델 라벨로 대체하면 별도의 방법이다. 논문과 동일한 학습이라고 부르지 않는다. |
| L1Quad | 빠른 파라미터 추정과 느린 제어 LPF를 분리 | 상태 예측기, Hurwitz `A_s`, matrix exponential 적응식, matched/unmatched 분해, LPF | 추후 별도 비교 후보. ESO와 바꾸어 부르지 않는다. |
| GP-MPC | residual 모델과 미래 입력 제한을 함께 고려 | GP 학습/불확실성, 동역학, 유한시간 비용·제약·solver, 실행시간 | 본 세 제어법 구현에 포함하지 않는다. 포화/서보 제한에 대응하는 후속 후보다. |
| Neural MPC | 비선형 잔차와 도함수의 효율적 최적화 삽입 | 학습 모델·Jacobian, solver 단계와 데이터 연결 | 현재 neural head 보상은 Neural MPC가 아니다. |
| ALPaCA | 적은 support 데이터로 학습된 사전분포와 posterior uncertainty 활용 | encoder와 `K0, Lambda0` 학습, predictive covariance, NLL | MSE+ridge만으로는 불충분. 현재 DAIML과 섞어 명명하지 않는다. |
| TVC NMPC + offset EKF | 링 각/변화율 제약 아래 자세와 위치를 함께 최적화 | actuator offset/wrench 관측, 정확한 제약·기하·OCP | 직접적인 선행 사례지만 우리 공진/지연을 추가해야 한다. |

L1Quad의 핵심은 `z_hat_dot = f + B(u_base+u_ad) + h + A_s(z_hat-z)`, `h = -Phi^-1 exp(A_s dt)(z_hat-z)`, `Phi=A_s^-1(exp(A_s dt)-I)`, 이후 matched 성분에 `u_ad=-C(s) sigma_hat`를 적용하는 것이다. 원 논문 상태 측정 가정과 우리 지연/잡음은 다르다. 공식 소형 C 구현에는 LPF의 `0.0025 s`가 고정된 부분도 있어 100 Hz 이식에 그대로 쓰면 안 된다. [Algorithm 1](https://arxiv.org/html/2302.07208), [공식 C](https://github.com/sigma-pi/mini-quadlib/blob/1a553e758159e14115f04136e260bc2b71830c64/src/l1_adaptive_control.c#L97).

ALPaCA의 공식 구현은 `Lambda = PhiᵀPhi + Lambda0`, `K=Lambda^-1(PhiᵀY+Lambda0 K0)`와 예측 분산 `(1+phiᵀLambda^-1phi)Sigma`를 만들고 logdet와 Mahalanobis 오차의 합을 학습한다. 학습된 사전 precision/mean 없이 fixed-ridge MSE만 쓰면 방법의 핵심 일부가 빠진다. [공식 학습·posterior 코드](https://github.com/StanfordASL/ALPaCA/blob/d06391a1bf11beda573078a6a1d62418aac367c4/main/alpaca.py#L131).

## 4. 공개 구현 파일을 실제로 확인한 곳

파일 hash와 전체 pin은 `sources.json`에 있으며 다음 링크도 움직이는 branch 대신 commit으로 고정했다.

| 구현 | 확인 위치 | 확인 내용·주의 |
|---|---|---|
| Paparazzi INDI | [stabilization_indi.c](https://github.com/paparazzi/paparazzi/blob/95be6651dfbbf067004cdb13c1804188979529cb/sw/airborne/firmwares/rotorcraft/stabilization/stabilization_indi.c#L932) | RPM feedback 선택 또는 명령 기반 actuator dynamics, rate 제한. 필터·residual·WLS는 같은 파일 595–797행. |
| Neural-Fly | [mlmodel.py](https://github.com/aerorobotics/neural-fly/blob/0ed50246b1f1db194e8f0726749351636d3501bf/mlmodel.py), [training notebook](https://github.com/aerorobotics/neural-fly/blob/0ed50246b1f1db194e8f0726749351636d3501bf/training-and-validation.ipynb) | architecture, LS head, meta loss, adversary, spectral projection. |
| L1Quad | [mode_adaptive.cpp](https://github.com/sigma-pi/L1Quad/blob/18664bffabf95a770a40c13833228d66c1ada00d/L1AC_customization/ArduCopter/mode_adaptive.cpp#L563), [l1_adaptive_control.c](https://github.com/sigma-pi/mini-quadlib/blob/1a553e758159e14115f04136e260bc2b71830c64/src/l1_adaptive_control.c) | 예측기·적응·LPF의 실제 연결. mini library와 원 ArduPilot flight experiment는 구분한다. |
| GP-MPC | [quad_3d_optimizer.py](https://github.com/uzh-rpg/data_driven_mpc/blob/a6be5d301e66d91a823ef68a29c79ccc5829f1b9/ros_gp_mpc/src/quad_mpc/quad_3d_optimizer.py), [gp_fitting.py](https://github.com/uzh-rpg/data_driven_mpc/blob/a6be5d301e66d91a823ef68a29c79ccc5829f1b9/ros_gp_mpc/src/model_fitting/gp_fitting.py) | 학습과 OCP가 따로 있다. 여기의 quadrotor 입력 네 개를 TVC 두 링에 그대로 대응시키지 않는다. |
| Neural MPC | [quad_3d_optimizer.py](https://github.com/TUM-AAS/neural-mpc/blob/5f15661c2d1a3b6072911d8993214c50a68e11eb/ros_dd_mpc/src/quad_mpc/quad_3d_optimizer.py#L213), [mlp_quad_res_fitting.py](https://github.com/TUM-AAS/neural-mpc/blob/5f15661c2d1a3b6072911d8993214c50a68e11eb/ros_dd_mpc/src/model_fitting/mlp_quad_res_fitting.py) | 입력 bounds, learned-model integration, solver 호출과 fitting을 확인. |
| pyadrc | [pyadrc.py](https://github.com/onguntoglu/pyadrc/blob/f870b43315e22bc0a7a6581cbb75ba67040a412a/pyadrc/pyadrc.py#L245) | current observer의 `Ad-LCdAd`, `Bd-LCdBd`. **논문 저자의 공식 코드가 아닌 독립 구현**이다. 원 식과 교차 확인에만 사용. |
| ALPaCA | [alpaca.py](https://github.com/StanfordASL/ALPaCA/blob/d06391a1bf11beda573078a6a1d62418aac367c4/main/alpaca.py#L38) | 학습 가능한 prior, posterior mean/covariance, NLL. |
| EPFL TVC | [PolyMPC applications.rst](https://github.com/PREDICT-EPFL/polympc/blob/1f712f12a96b98e45f2807d79b21683712f811e4/docs/source/applications.rst#L178) | 13상태 모델, 2초 horizon, 링 ±15°, 입력 도함수 제약, OCP inline code. 연결된 tvc_drone repo는 접근 불가여서 전체 firmware 확인은 못 했다. |
| E-Rocket | [attitude_pid.hpp](https://github.com/The-E-Rocket-Project/E-Rocket-flight-software/blob/1cdc5a884dd38b536ab3b4d55e0e5f2f79077325/workspace_erocket/src/erocket/include/erocket/controller/impls/attitude_pid.hpp#L72), [allocator.hpp](https://github.com/The-E-Rocket-Project/E-Rocket-flight-software/blob/1cdc5a884dd38b536ab3b4d55e0e5f2f79077325/workspace_erocket/src/erocket/include/erocket/controller/allocator.hpp#L68) | 자세 PID → thrust-vector allocation → servo/motor mapping·제한. 우리 방식의 최초성을 주장할 수 없는 직접 비교 대상. |

## 5. 우리 기체와 실측 데이터를 무엇에 사용하는가

| 정보 | 사용할 수 있는 것 | 합리적인 사용 | 알 수 없는 것 / 잘못된 주장 |
|---|---|---|---|
| 질량·관성·레버암·짐벌 기하 | `vehicle.yaml` 실측/설정 | `G`, nominal acceleration, 모멘트 변환, allocation | 현재의 CG나 inertia가 flight 동안 정확하다는 보장 |
| 정적 servo mapping | 펄스↔각 실측과 양쪽 제한 | 명령과 물리 단위 변환, 비대칭 saturation | 현재 실제 각. 서보 오차·backlash·하중 변화는 남는다. |
| 서보 동특성 | 이전 빌드 bench fit, 약 30 ms·10–12 Hz ring 모델 | 관측기의 명령 이력 전파와 별도 plant sensitivity | 현재 센서 측정값이 아니다. 정확한 inverse로 취급하면 안 된다. |
| 추력/토크 표면과 배터리 전압 | 벤치 map, 로그 전압 | 연구 nominal thrust 모델과 작동영역, 전압 민감도 | RPM·실제 추력은 없다. 추력의 전압 보정을 토크에도 임의 적용하지 않는다. |
| U135/U139 이전 명령·자세·각속도·시간 | Pi/ULog 정렬 데이터 | causal observer warmup, 실제 초기조건, 명령 history | 손의 정확한 토크·접촉 종료 시점·외란의 정답 |
| 첫 밀침 전후 training 구간 | `data.py`에 고정한 별도 시간창 | 실제 운용 thrust/voltage 범위, residual proxy, representation training | 나머지 구간의 초기조건·응답을 학습에 넣고 test라고 부를 수 없다. |
| 이후 밀침 holdout | 평가 때에만 읽는 상태/로그 | 동결 모델·선택된 hyperparameter의 평가 | 이미 앞선 연구에서 본 데이터이므로 새 blind flight trial은 아니다. |
| 사람이 잡았던 데이터 | 접촉 여부의 일부 증언과 영상 | 강건성 시험과 contact sensitivity | 일상 CG/공력 잔차와 접촉 토크를 식별해서 분리했다는 주장 |

이 정보로 **모델의 예측 오차**를 학습할 수는 있다. 서보 모델 오차·CG·접촉을 각각 식별했다고 말할 수는 없다. 충분한 excitation이 없으면 서로 같은 몸체 응답을 만들 수 있기 때문이다. 따라서 학습 목표는 일단 잔차 예측과 제한된 제어 성능 개선이며 ‘실제 외란 토크 복원’이 아니다.

## 6. 공정한 비교와 연구 가능성 판단

1. **PID를 숨기지 않는다.** 원 PID, nominal-dynamics만 추가한 비교군, constant/physical/linear/learned basis를 같이 둔다. learned가 constant보다 못하면 그 사실을 그대로 남긴다.
2. **같은 물리 한계를 준다.** motor/servo limits, transport delay, ring dynamics, battery model, sensor noise, timestep, 초기 actuator history를 맞춘다. 각 방법 내부 필터는 구조의 일부이므로 임의로 강제 동일화하지 말고 차이를 기록한다.
3. **데이터 역할을 분리한다.** 운용 범위와 정규화는 training만으로 결정한다. hyperparameter 선택용 synthetic-development seeds와 최종 synthetic-evaluation seeds를 분리한다. 실측 holdout으로 gain·epoch·checkpoint를 고르지 않는다.
4. **필터와 시간 정렬을 확인한다.** `H(Phi)`와 `H(label)`의 cutoff, 초기 filter state, dt, 한 표본 앞 명령을 일치시킨다. 초기 과도 때문에 유리한 방법이 생기지 않도록 동일한 causal warmup을 둔다.
5. **학습 알고리즘을 수치 검증한다.** encoder → filter → support solve → head norm cap → query/adversary gradient를 finite difference로 교차 확인한다. loss만 감소했다고 올바른 DAIML이 된 것은 아니다.
6. **켜짐과 I의 소유자를 명시한다.** 첫 명령을 PID와 맞추는 transfer memory와 지속적인 integral adaptation은 다르다. nominal CG 보상과 learned residual의 합이 기존 I가 맡던 편향을 잃거나 이중으로 적분하지 않는지 확인한다.
7. **실측 이후의 미래는 simulation이다.** 같은 실측 초기상태를 넣었어도 이후 hand torque·actual actuator state를 모른다. 실제 곡선 overlay는 모델 타당성 평가이지 각 후보 제어기의 실제 비행 결과가 아니다.

연구 가치가 생기는 지점은 이름을 바꾸는 데 있지 않다. **측정되지 않는 느린 액추에이터의 불확실성 아래에서, 동일한 데이터·권한·PID 기준으로 특정 학습/관측 구조가 반복적으로 개선되는 조건과 실패 조건**을 보여야 한다. 현재 자료만으로 최초성·안정성·실기 성능 우위를 선언하지 않는다. DAIML을 제대로 구현한 뒤에도 개선이 작거나 재현되지 않으면 현재 PID를 baseline으로 유지하는 것이 유효한 연구 결론이다.
