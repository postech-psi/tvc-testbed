# 제어법 구현과 기체 정보 활용 감사

후속: 실제 운용 범위·필터 정렬·원문 구현을 보완한 [flight-domain 연구](flight_domain/REPORT.md)와 [전체 플롯](../../out/attitude_learning/flight_domain/index.html)을 추가했다. 아래 내용은 해당 단계의 결과로 보존한다.

2026-11-07. 범위는 오프라인 `studies/attitude_learning` 연구 코드다. 비행용 소스·설정·배포는 이 감사의 변경 대상이 아니다. 이전 비교는 [REPORT.md](REPORT.md), 이번 수정 결과는 [COMPENSATION_REVIEW.md](COMPENSATION_REVIEW.md)가 소유한다. 이 문서는 원문과 구현의 대응, 실제로 사용한 정보, 아직 남은 제한을 기록한다.

**판정: 기체 모델과 실측 초기조건은 사용했지만, 원 논문 제어기들을 충실히 재현하거나 가용 정보를 충분히 활용한 비교는 아니었다.** 이전 결과는 해당 연구 구현의 결과다. 그 결과만으로 INDI·Neural-Fly·학습 제어 자체가 이 기체에 불리하다고 결론 내릴 수 없다. 이번 변경은 I 중복과 켜짐 불연속을 분리해 고치는 구조 비교이며, 모든 미해결 항목을 함께 고친 완성형 제어법 비교는 아니다.

## 1. 확인된 구조 문제와 이번 수정의 의미

횡축의 각속도 오차를 `e = K_angle e_attitude - omega_xy`, 기존 I 출력을 `b_I`, 기존 notch/5 Hz 명령 필터를 `H`, `D=diag(Ix,Iy)`라 하자. 아래 식은 코드의 횡축 경로를 요약한다. 축방향 damping은 별도다.

기존 PID:

`M_PID = D H(K_rate e + b_I)`

이전 연구 추가 보상:

`M_v1 = M_PID - [I_full (d_hat_x, d_hat_y, 0)]_xy`

`b_I`가 계속 적분되는 상태에서 별도 관측/적응 보상을 더했다. 보상은 기존 명령 필터 뒤에 들어갔다. 실측 prefix로 보상을 미리 학습해도 PID와 필터 기억은 과거 비행 그대로이므로, 전환 첫 명령이 달라질 수 있었다. 이는 `controllers.py:ResearchController.update()`에서 직접 확인했다. 학습 블록을 넣었다는 사실만으로 위 조합의 안정성이 보장되지는 않는다.

먼저 실행한 v2 **I 동결 비교군**의 구조는 다음과 같다.

- PID 비교군의 계산과 상태는 그대로 둔다.
- 보상 방법에서는 기존 횡축 I의 독립적인 누적을 멈추고, 그 기여를 하나의 총 편향 상태로 인계한다.
- 전환 시 총 편향을 기존 PID의 같은 순간 기여와 같게 맞춘다. 그 뒤 관측/적응 추정치의 **변화분**으로 조정한다.
- 총 편향을 기존 notch/명령 필터 앞에 넣어 그 필터 기억을 유지한다. 배분 한계와 편향 제한도 총 요청에 적용한다.

개념적으로는 `b = b0 - D^-1 [I_full(d_hat - d_hat0, 0)]_xy`이다. 실제 구현의 첫 샘플·제한 처리는 [compensation.py](compensation.py)와 그 단위시험이 소유한다. `b0`는 식별된 물리 CG 토크가 아니라, 전환 순간 PID가 가지고 있던 보상 기억이다. 외란 중에 인계하면 과도응답 성분도 포함한다.

### 단순히 I를 0으로 만들면 안 되는 이유

관측 잔차는 `y = F(d(omega)/dt - alpha_nominal)`이다. `alpha_nominal`에는 현재 설정의 CG 항, 링 반작용, 자이로 결합이 들어간다. 반면 비행 allocator는 `compensate_cg_offset: false`이고, 기존 PI 요청은 해당 항을 전부 역산해 취소하는 완전한 모델 역제어가 아니다. 따라서 **관측 잔차는 모델 오차이며, PID I가 보상하던 총 편향과 같지 않다.** I를 없애고 이 잔차를 절대값으로 빼면, 기존 I가 맡던 모델 내 편향 보상을 잃을 수 있다.

v2 변화분 방식은 그 문제를 피해 전환 전 총 보상을 보존한다. 대신 초기 편향 추정이 틀렸는데 이후 잔차 추정이 변하지 않으면 오차가 남는다. 이 구조는 국소적인 잔차 변화 보상이며, 절대 외란의 정확한 식별이나 0 정상상태 오차를 증명하지 않는다. 관측기 기반 방법과 tracking 기반 방법은 이 한계도 다르다. 실제 평가에서 연속성만 해결하고 복귀가 나빠졌다면 I를 동결한 결과까지 함께 해석해야 한다.

### v3: 기존 PI 기능을 한 개의 편향 상태로 보존

v2 결과를 본 뒤 추가한 v3는 별도 사후 구조 비교다. observer 기반 방법의 총 편향 상태 하나를 다음처럼 갱신한다.

`b[k] = clip(b[k-1] + Ki e[k] dt - C(r_hat[k]-r_hat[k-1]), -3, +3)`

여기서 `C = D^-1 I_full[:2,:2]`이고, 각 축을 제한한다. 기존 PID 객체의 I 상태는 별도로 더하지 않는다. 첫 실행은 baseline과 동일하게 인계하고, 이후 PI 오차 누적과 observer의 **변화량**을 같은 상태·같은 제한·같은 command filter에 넣는다. 포화에서는 합쳐진 증분의 방향을 기준으로 anti-windup을 적용한다.

제한이 없다면 위 식은 `b = b0 + sum(Ki e dt) - C(r_hat-r_hat0)`이다. 따라서 정확한 주장은 **처음 절대 보상을 두 번 넣는 문제와 별개 편향 상태/상한을 없앴다**는 것이다. PI와 잔차 관측의 모든 기능적 중첩을 없앴다는 뜻은 아니다. 이것은 조정된 PID+관측 보강이며, Neural-Fly처럼 I 전체를 학습항으로 대체한 구조가 아니다.

`r_hat`이 일정하면 baseline PI와 전체 응답이 같아져야 한다. 이 불변조건은 필요한 시험이며, 첫 샘플만 같은 것보다 강하다. 이 구조에 tracking-adaptive head까지 그대로 더하면 같은 rate error를 두 번 적분할 수 있으므로 해당 방법은 v3 비교에서 제외한다. v3 결과를 본 뒤 게인·encoder를 재튜닝하여 같은 사건을 독립 검증이라고 부르지 않는다. 구현·결과·후속 검사는 [COMPENSATION_REVIEW.md](COMPENSATION_REVIEW.md)가 소유한다.

## 2. 각 방법은 무엇을 구현했는가

| 연구 코드 이름 | 실제 구현 | 원 논문과의 관계 / 이번 비교의 정당한 이름 |
|---|---|---|
| `baseline` | 현 quaternion angle P / rate PI, 기존 command filter·allocator | 실제 baseline 유지. PID 자체를 새 방식에 맞추어 약하게 만들지 않는다. |
| `adaptive_tracking` | 물리 특징의 가중치를 rate tracking error로 갱신하는 정규화 적응항 | 오차 구동 적응 적분 비교군. PIDNet의 RBF·bounded nonlinear PD·actuator-space 법칙을 구현한 것은 아니다. |
| `adaptive_physical` | 고정 물리 특징 + projected RLS | 모델 잔차 회귀 비교군. 기체 물리항의 정식 파라미터 식별이나 검증된 Lyapunov 적응 제어로 부르지 않는다. |
| `adaptive_linear` | synthetic support로 정규화한 선형 특징 + 같은 RLS | 비선형 표현의 통제 비교군. 실제 데이터에 맞춘 정규화가 아니다. |
| `sensorless_indi` | filtered gyro 차분에서 command-driven nominal acceleration을 뺀 보상 | **명령 모델 기반 각가속도 잔차 보상**. Cyclone/Smeur의 actuator-increment INDI를 완전히 재현하지 않았다. |
| `learned_residual` | 작은 task-level nonlinear representation + 온라인 RLS head | 메타 표현을 이용한 잔차 적응의 연구 구현. Neural-Fly DAIML/복합 적응, LINDI teacher network 재현은 아니다. |
| `learned_indi` | 위 예측에 2 Hz filtered prediction innovation을 더함 | 학습 예측 + 관측 innovation 혼합 보상. LINDI/NA-INDI의 공식 재현은 아니다. |
| `linear_indi` | 동일 정규화 선형 head + 같은 innovation | nonlinear 학습의 추가 가치를 분리하는 구조 비교군. |

이름은 기존 산출물 추적을 위해 유지한다. 논문이나 발표에서는 오른쪽의 실제 구조를 함께 쓴다. 원문과 다른 구현은 결함일 수도 있고 의도적인 축소 실험일 수도 있지만, 축소 실험의 음성 결과를 원 방법의 음성 결과로 바꾸어 해석하면 안 된다.

### 원문으로 재확인한 핵심

Cyclone §2.2는 gyro 각가속도와 명령 기반 actuator 상태 모델을 이용하며 필터 정렬을 강조한다. 실제 encoder는 보편적인 필수 조건이 아니다. 그러나 제어 효과도에 따른 입력 증분 계산이 중요하다. 우리 구현에는 명시적인 `u_f + G^+(nu-alpha_f)` actuator-increment 계산, online effectiveness 식별이 없다. [Cyclone 원문](https://arxiv.org/html/1802.00714v2#S2.SS2).

반대로 **명시적인 actuator 증분식이 없다는 이유만으로 모든 residual feedforward를 INDI와 무관하다고 하는 것도 부정확하다.** LINDI §4.1–4.2는 측정/추정 잔차 모멘트를 nominal geometric controller에 빼는 형태를 설명한다. 우리 구현과 계열상 관련은 있지만, 원 논문의 teacher는 RPM 기반이고 우리 것은 명령·모델 기반이다. 이 차이로 label의 신뢰도와 의미가 바뀐다. [LINDI 원문](https://arxiv.org/html/2503.09441v2#S4).

Neural-Fly는 baseline의 I를 학습 힘 추정으로 **대체**하며, prediction error와 tracking error를 함께 쓰는 composite adaptation 및 covariance 갱신을 사용한다. 우리 v1은 I를 남겨두었고 tracking-only/RLS-only를 별도 방법으로 구현했다. 작은 support/query feature learner에는 DAIML의 domain adversary도 없다. 따라서 앞선 결과는 Neural-Fly의 이 기체 성능 검증이 아니다. [Neural-Fly Eq.7–11, Nonlinear Control Law/Composite Adaptation](https://arxiv.org/html/2205.06908v2).

PIDNet은 actuator displacement와 그 변화에 기반한 두 선형 구동기 시험대에서, bounded nonlinear PD와 RBF 적응항을 결합한다. 우리 짐벌 actual angle을 측정하지 않는 자유비행 body attitude 제어와 동일하지 않다. tracking adaptive가 동기의 일부를 공유해도 PIDNet 실험 재현이라고 할 수 없다. [PIDNet §3, §5](https://arxiv.org/html/2607.27793v1#S3).

Smeur 2016의 공식 초록은 delay alignment·effectiveness adaptation·propeller momentum을 핵심으로 명시한다. 이번에도 기관 PDF는 403으로 열리지 않았다. 이 논문의 세부 본문을 읽었다는 주장은 하지 않으며, 구체적인 actuator 모델 구현 근거는 접근 가능한 Cyclone 본문을 썼다. [TU Delft 공식 기록](https://research.tudelft.nl/en/publications/adaptive-incremental-nonlinear-dynamic-inversion-for-attitude-con-2/), [DOI](https://doi.org/10.2514/1.G001490).

## 3. 우리 기체·비행 데이터의 정보는 어디에 쓰였는가

| 정보 / 근거 | 사용 여부와 사용 위치 | 남는 제한 |
|---|---|---|
| 실제 U135/U139 quaternion·body rate·시간 | 실측 초기 13상태, 과거 observer 준비, 실제 PID memory 재생 | 시작 이후의 feedback은 모델 예측. 실제 새 제어기의 비행 측정이 아니다. |
| 당시 자세 목표·요청 추력·배터리 전압 | `forecast()`에서 기록된 외부 입력으로 공통 처방 | 새로운 자세 제어가 높이·위치 루프·조종자에 주는 영향은 닫지 않는다. |
| 과거 ring/motor **명령** | plant actuator history 재생 및 observer의 자체 추정 | 실제 짐벌각·추력·RPM으로 취급하지 않는다. 명령이 같아도 하중·전압·백래시에 따라 실제 상태가 다를 수 있다. |
| 짐벌 PWM-각도 매핑, 비대칭 제한 | allocator, nominal plant/observer에 공통 사용 | 보정 계수와 동특성은 이전 build 측정·극성 재확인에 근거한다. 이번 비행 actual angle 측정은 없다. |
| 두 모터 coupled thrust/torque surface | 명령 역산과 observer nominal forward model에서 사용 | 교체 모터가 같은 제품이어도 현 장착 상태의 새 측정과 같지는 않다. |
| 질량·full inertia·CG·97 mm lever | 13상태 plant, full-tensor observer, 보상 모멘트 변환 | `vehicle.yaml`이 명시한 historical model references. 재조립 뒤 확정된 진실로 쓰지 않는다. |
| servo delay·2차 응답·rate limit·ring reaction | plant/observer의 `ActuatorChain`, nominal moment | 이전 props-off fit. 모터 동작 중의 짐벌 하중·실제위치 피드백이 아니다. |
| 기존 I·필터·allocator memory | `prepare_run()`과 snapshot을 통해 유지 | v1의 새 보상과 중복/전환 불연속이 있었다. 이번 인계 구조로 분리해 검증한다. |
| 실제 비행 prefix | 각 시작점 전 3초로 observer와 online head 준비 | 표현 encoder 자체는 실제 비행 자료로 학습하지 않았다. prefix에 손 접촉·과도가 섞일 수 있다. |
| 실제 비행 반복 외란 | 고정 9 origin × 3 model 평가, 실제 궤적과 모델 오차 비교 | 같은 사건의 여러 origin은 독립 비행이 아니다. 손의 지속 토크/힘을 알지 못한다. |
| 배터리에 따른 bench 추력 변화 | assay plant의 offline voltage 영향에 사용; 관측기의 학습 입력에 전압 포함 | observer nominal force는 전압 보정하지 않는다. 같은 물리 지식을 모든 방법이 완전히 활용한 비교는 아니다. 실제 제어 전압 보상은 사용자 지시로 미적용이다. |
| PX4 고속 gyro/각가속도 ULog | 이전 분석 근거로 존재하나 현재 연구 observer 입력은 Pi 경로 수준의 rate/시각 | offline derivative/noise·delay 검증에 더 활용할 수 있다. 원시 고속 신호를 현재 Pi에서 쓸 수 있다고 가정하지 않는다. |
| GPS·높이·영상 | 사건 구분과 원래 비행 해석 | 이 연구의 목표는 자세 회복이다. 위치·지면 충돌 회피 성능은 평가하지 않는다. |
| 실제 손 힘/토크·실제 짐벌각·RPM | 제공하지 않음 | 숨겨진 simulation truth를 학습/제어에 넘기지 않는다. 센서가 없다고 제어 불가능한 것은 아니지만 분리 식별에는 한계가 있다. |

기체 자료를 넣지 않은 일반 장난감 시뮬레이션은 아니다. 동시에 **실측으로 알 수 있는 정보를 모두 활용한 최선의 INDI/학습 제어**도 아니다. 특히 고속 로그 기반 noise/delay 검증, estimator와 control nominal model의 일치, 실제 flight-domain 표현 검증이 남아 있다.

## 4. 실제 prefix와 synthetic 학습 범위의 차이

고정된 9개 origin의 직전 3초를 v1 causal observer에 다시 통과시켰다. encoder/normalizer는 그대로 두고 결과만 확인했다. [수치 기록](../../out/attitude_learning/information_audit.json), [재현 스크립트](../../out/attitude_learning/information_audit_reproduce.py).

| 측정 항목 | 9 prefix의 범위 | 해석 |
|---|---:|---|
| 한 개 이상 feature가 정규화 `±8` clipping에 걸린 샘플 | 4.36–21.48% | 실제 prefix의 일부가 학습 support 분포와 다르다. 주로 추정 inner ring rate, body y/z rate, 강한 밀침의 기울기 특징이다. |
| 포화 등으로 head adaptation이 frozen인 샘플 | 3.36–36.58% | prefix 3초 전체를 자유롭게 학습한 것이 아니다. |
| 두 축 causal residual의 RMS norm | 2.25–3.32 rad/s² | 모델 오차·잡음·손 접촉이 섞인 값. 실제 외란 토크 정답이 아니다. |

이 비율은 서로 겹치는 시간 창의 기술 통계이며 독립 표본의 신뢰구간이 아니다. clipping이 성능 저하의 원인이라는 인과 증명도 아니다.

별도 실제 prefix/query 진단에서는 더 중요한 운용점 차이가 확인됐다. 학습 support의 요청 추력은 `0.96–1.04 mg`인데 실제 평가 자료는 U135 `1.109–1.250 mg`, U139 `1.100–1.250 mg`였다. 학습 전압은 약 `10.438–11.495 V`, 실제 자료는 U135 `9.969–10.214 V`, U139 `10.247–10.408 V`였다. 요청 추력, 추정 추력, 전압 특징은 조사한 prefix/query에서 모두 학습 support의 min/max 밖이었다. 정규화 표준편차 하한 때문에 이 값들이 반드시 `±8`에 걸리지는 않는다. 따라서 clipping만 보면 도메인 차이를 과소평가한다. **실제 hover에서 사용한 높은 요청 추력·낮은 전압 영역을 synthetic 표현 학습이 포함하지 않았다.** 그 차이가 결과를 얼마나 유발했는지는 따로 검증해야 한다. [범위별 수치](../../out/attitude_learning/compensation_review/data_use/coverage.csv).

이를 확인하려고 실제 시작점 전 3초에서 첫 0.5초 observer 정착을 빼고 head만 ridge fitting한 뒤, 같은 실제 로그의 이후 구간을 예측했다. encoder·정규화·ridge는 고정했고 이후 query로 head를 바꾸지 않았다. 아래는 두 축 residual proxy MSE, 단위 `(rad/s²)²`다. 이는 simulation control score가 아니며, 실제 손 토크 정답도 아니다. 이 진단의 head는 bounded runtime head와 달리 unprojected ridge라는 차이도 있다.

| 실제 query 그룹 | prefix 평균 유지 | 0 예측 | 같은 정규화 선형 | 초기 random feature | 학습 feature |
|---|---:|---:|---:|---:|---:|
| 보수적 후기 시작점 | **1.629** | 2.721 | 2.451 | 2.747 | 2.748 |
| 이른 시작점 | **1.392** | 2.333 | 36.219 | 31.953 | 30.059 |
| 강한 밀침 | **1.216** | 3.213 | 189.653 | 196.223 | 167.487 |

학습 표현은 강한 과도에서 선형보다 일부 나았지만, **과거 잔차 평균 하나를 유지하는 단순 기준이 모든 그룹에서 훨씬 나았다.** 0 예측조차 이른/강한 구간에서 세 복잡한 head보다 좋았다. 따라서 선형 대비 일부 개선을 유용한 예측이라고 읽으면 안 된다. 이 실제 prefix의 자극과 synthetic 특징만으로 head가 일반화할 수 있다는 가정은 지지되지 않았다. 특히 강한 밀침의 큰 MSE는 unknown contact·과도·모델오차·분포 차이가 섞인 지표다. 이 표만으로 원인을 특정하지 않는다. 결과를 본 뒤 encoder나 controller를 재선정하지 않았다. [진단 구성](../../out/attitude_learning/compensation_review/data_use/protocol.json), [집계](../../out/attitude_learning/compensation_review/data_use/group_prediction.csv), [단순 기준을 포함한 원수치](../../out/attitude_learning/compensation_review/data_use/prediction.csv), [그림](../../out/attitude_learning/compensation_review/data_use/real_data_use.png).

## 5. 이번 인계 수정 후에도 남는 구현상의 제한

1. **Label과 regressor의 시간 관계.** 관측기는 measured/model acceleration에 동일한 5 Hz 필터를 사용한다. 그러나 RLS는 그 filtered residual을 한 샘플 전의 unfiltered feature와 짝짓는다. causal이기는 하지만 위상이 맞는 회귀식이라는 뜻은 아니다. 일정 계수의 잔차 `d=Phi a`라면 `F(d)=F(Phi) a`가 되어야 한다. `Phi(t-dt) a`나 `Phi(F(x)) a`와 일반적으로 같지 않다. 기존 결과를 보존하기 위해 이번 I/전환 비교에서 estimator를 함께 바꾸지 않았다. 후속 비교는 basis 자체를 동일 필터에 통과시키고 training-only 자료로 새 표현을 학습하는 별도 항목이어야 한다.
2. **RLS covariance가 계속 감소한다.** `OnlineHead`는 weight leak을 쓰지만 covariance에는 과정잡음 `Q` 주입이나 forgetting이 없다. 충분히 지난 뒤 새 조건으로 바뀌면 adaptation이 느려질 수 있다. 이는 Neural-Fly covariance law와 다르다. leak만으로 그 차이를 해결했다고 할 수 없다.
3. **효과도는 온라인 식별하지 않는다.** nominal geometric map·thrust map은 사용하지만 `G`의 시간 변화나 지연을 body response로 식별하는 adaptive INDI까지 구현한 것은 아니다. 임의의 lever scale과 실제 CG/서보 오차를 한꺼번에 맞추면 서로 혼동될 수 있다.
4. **학습량·목적함수의 한계.** 18개 짧은 synthetic task, hidden 6개, 60회 SPSA는 작은 feasibility 시험이다. query MSE 최적화가 closed-loop transient·command smoothness·포화 여유를 직접 최적화하지 않는다. 데이터 도메인 차이가 있는 상태에서 알고리즘 전체의 가능성을 판정할 근거는 약하다.
5. **모든 방법에 대한 적응 상한이 경험적이다.** 보상/계수 projection, leak, freeze는 연구 가정이다. 기체의 제약을 포함한 안정성 증명이나 실측 튜닝으로 얻은 값이 아니다. clipping은 bounded output을 보장할 수 있어도 좋은 회복을 보장하지 않는다.
6. **실측 초기조건 평가의 이후 관측은 모델 상태다.** 실제 prefix의 gyro에는 실제 noise가 있지만, `forecast()` 이후는 예측 body rate를 그대로 feedback한다. synthetic 시험의 별도 noise 사례가 이를 보완하지만, 실측 초기조건 결과만으로 실제 미분 관측기의 noise 내성을 검증했다고 할 수 없다.
7. **모델 불확실성은 작은 가설 집합이다.** 세 모델은 confidence interval이 아니다. 특히 실패한 heldout model hypothesis를 포함하므로, 모델 간 일치/불일치를 함께 공개해야 한다. 실측 이후 궤적은 scoring에만 쓰며 alternate controller 학습 정답으로 다시 주입하지 않는다.
8. **이번 비교는 총 편향 권한도 달라진다.** v1은 I 축별 한계 3에 residual norm 한계 6을 추가했고, 수정 구조는 하나의 총 편향을 축별 3으로 제한한다. 중복 보상을 없애는 동시에 그 권한도 일원화한 변화다. 결과 개선을 오직 bumplessness 한 가지의 효과라고 분해할 수 없다. tracking 방법의 고정 `gamma=1`·feature 정규화는 baseline `ki=4.8`과 같은 적응 대역폭이 아니므로, 불리한 결과가 나와도 적응 적분 일반의 한계로 해석하지 않는다.
9. **실측 prefix에서 모델 미래로 넘어가는 경계도 영향을 줄 수 있다.** 같은 초기 자세·각속도와 command history를 사용해도, 실제 외부 손 힘/토크와 모델의 고정 wrench가 같다는 보장은 없다. 과거 실제 gyro로 관측기를 준비한 뒤 noise 없는 모델 응답으로 전환하면 관측 잔차가 바뀔 수 있다. 제어기는 그 경계를 실제 외란 변화로 받아들이므로, 관측 보상 방법에 특히 영향을 줄 수 있다. 그 영향이 주원인이라는 검증은 아직 없지만, 초기조건 일치만으로 실제 외란 이후 반응을 완전히 재현했다고 할 수 없다.

## 6. 이 자료로 가능한 다음 단계와 현재 판정

이번에는 estimator·encoder·baseline을 고정하고 I 인계와 명령 연속성만 고쳐, 앞선 음성 결과 중 구현 통합 문제가 얼마나 차지했는지 본다. 이후에는 아래를 **각각 분리한** 실험이 적절하다.

- 실제 비행 prefix/query의 linear·random·learned 표현 예측 비교로 feature 유용성부터 확인한다. encoder를 바꿀 때는 run/event 단위 학습/검증 분리를 먼저 고정한다.
- 과거 ULog의 gyro/미분과 실제 command timestamp로 noise·시간 정렬을 확인한다. 이미 보유한 자료의 활용이며 새 actuator 센서가 전제는 아니다.
- filtered basis와 filtered residual의 일치, 변화하는 환경에 대한 covariance forgetting/process noise를 training 구간에서 따로 선정한다.
- 측정된 command map을 사용하는 actuator-increment INDI와 nominal-drift 일치 잔차 보상을 별도 구현으로 비교한다. body response만으로 식별 가능한 효과도 범위를 먼저 확인하고 actuator state 정답을 만들지 않는다.

현재 주장 가능한 것은 **“기체에 맞춘 제약·매핑·초기조건을 사용한 연구 파이프라인이 있고, 그 안에서 보상 통합의 결함을 찾아 고쳐 비교했다”**이다. “다른 제어법을 제대로 모두 적용했는데 PID보다 못했다”, “새 센서가 없으면 학습/INDI는 불가능하다”, “실제 추락을 막았을 것이다”는 아직 근거가 없다.
