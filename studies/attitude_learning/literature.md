# Attitude learning: primary-source check and implementation boundary

검토일: 2026-11-07. 이 문서는 문헌 검증과 오프라인 연구 설계 근거다. 실제 제어기·설정·PX4 펌웨어를 변경하거나 비행 성능을 검증한 기록이 아니다. 원문 목록과 확인 범위는 [sources.json](sources.json)에 있다. 실험 자료의 자세 평가 범위는 [기존 외란 보고서](../../docs/vehicle/disturbance_attitude_improvement_20261107.md)가 소유한다.

## 확인된 주장과 수정할 주장

| 주장 | 원문에서 확인한 내용 | 이 기체에 대한 결론 |
|---|---|---|
| INDI에는 실제 짐벌각 또는 RPM 센서가 반드시 필요하다 | Cyclone 논문은 명령으로 서보·모터 상태를 추정한다. | 보편적 필수 조건이 아니다. 추정 구동계 동역학과 시간 정렬은 필요하다. |
| LINDI는 RPM 없이 학습·운용한다 | 운용 시 RPM을 없앴지만 저자들의 성공적인 학습 데이터에는 RPM이 필요했다. | 현재 로그만으로 원 논문을 그대로 재현했다고 할 수 없다. |
| INDI의 18 cm 대 7 cm 결과는 INDI 자체의 한계다 | 특정 PWM 기반 추력 추정 실험의 위치 경로 오차다. | 자세 회복 오차나 모든 INDI 구현의 성능으로 일반화할 수 없다. |
| Neural-Fly의 12분이면 이 기체도 학습된다 | 서로 다른 6개 풍속에서 수집한 비행 자료였다. | 총 시간뿐 아니라 환경 다양성·입력 자극·관측 품질이 중요하다. |
| PIDNet은 센서 없이 TVC 자유비행을 입증했다 | encoder가 있는 두 선형 구동기의 2-DOF 시험대 실험이다. | 우리 기체의 자유비행 자세제어 입증이 아니다. |
| PX4에 각가속도 메시지가 있으므로 현재 Pi가 받고 있다 | 메시지는 존재하지만 v1.17.0 기본 DDS 목록에서 해당 publication은 주석 처리돼 있다. | 현재 연결 소프트웨어의 수신 여부와 별개다. |

아래 각 절의 원문이 표의 근거다. 논문 속 안정성 정리는 해당 모델·신호·제약 가정을 포함한다. 이 기체의 포화, 지연, 손 접촉, 기압 높이 오차까지 포함한 보증으로 옮기지 않는다.

## Smeur 2016: 원형 INDI의 정확한 범위

Smeur, Chu, de Croon의 **Adaptive Incremental Nonlinear Dynamic Inversion for Attitude Control of Micro Air Vehicles**는 *Journal of Guidance, Control, and Dynamics* 39(3), 450–461의 2016년 논문이다. DOI는 `10.2514/1.G001490`이다. 같은 해 AIAA 회의본 `10.2514/6.2016-1390`과 구분한다. 저자 기관의 서지·초록은 각가속도 추정으로 전체 운동 모델을 대신하고, 제어 효과도·측정 및 구동계 지연·효과도 적응을 다룬다고 명시한다. 이 검토에서는 공식 PDF 본문 접근이 실패했으므로 해당 논문의 세부 구현을 읽었다고 주장하지 않는다. 센서 없이 구동계 상태를 추정하는 구체적 근거는 다음 Cyclone 원문이다. [TU Delft 서지·초록](https://research.tudelft.nl/en/publications/adaptive-incremental-nonlinear-dynamic-inversion-for-attitude-con-2/), [논문 DOI](https://doi.org/10.2514/1.G001490).

## Cyclone: actuator sensor 없이 구현한 직접 근거

Smeur, Bronz, de Croon의 **Incremental Control and Guidance of Hybrid Aircraft Applied to a Tailsitter UAV**, arXiv v2(2019-09-25), §2.2는 명령에 대한 1차 동역학으로 실제 서보·모터 상태를 **모델링**한다. 서보에는 속도 제한도 둔다. 각가속도는 gyro에서 구하고, 기준 actuator 상태와 측정값에 같은 저역통과 필터를 적용한다. 즉 실제 actuator 상태가 필요하다는 말은 반드시 별도 encoder가 있어야 한다는 뜻은 아니다. 이 논문은 비행 자료로 제어 효과도와 구동계 동역학을 식별하며, 모두를 모르는 무모델 제어는 아니다. [원문 §2.2, §7](https://arxiv.org/html/1802.00714v2).

이 구조를 우리 변수로 요약하면 다음과 같다. 아래는 구현 검토용 재표현이며, 현 제어기 교체 코드가 아니다.

\[
\widehat u_{a,k+1}=A(\widehat u_{a,k},u_{c,k},\Delta t),\qquad
\widehat\alpha_k=D_{\rm causal}[\omega]_{k},
\]
\[
\alpha\simeq\alpha_f+G(\widehat u_a-\widehat u_{a,f}),\qquad
u_c\simeq\widehat u_{a,f}+G^+(\nu-\alpha_f).
\]

`a`는 추정 실제 구동계 상태, `c`는 명령, `f`는 시간 지연을 맞춘 필터 결과다. 실제 구현에는 구동계 역모델/지연 처리와 제한 안의 배분이 필요하다. 작은 특이값을 그대로 역산하지 않고, 제한을 포함한 가중 최소제곱이나 감쇠 역행렬을 검토한다. 우리 경우 `u`를 두 짐벌각과 프로펠러 반작용 토크로 잡을 수 있고, `G ≈ I⁻¹ ∂τ/∂u`는 추력·짐벌 위치에 따라 달라진다. 이는 이 기체에 대한 설계 추론이지 Cyclone의 실증 결과가 아니다.

## LINDI v2: 센서 없는 추론과 센서 없는 학습은 다르다

**Learned Incremental Nonlinear Dynamic Inversion for Quadrotors with and without Slung Payloads**, arXiv `2503.09441v2`는 2026-04-14 개정본이다. §4.3의 학습 표적은 IMU·RPM·상태 추정으로 계산한 잔차 힘/모멘트이며 오프라인 spline으로 평활한다. §5.4.1과 결론은 학습 자료 수집에는 RPM이 필요했음을 명시한다. 네트워크 운용 입력에는 실제 RPM이 없다. [원문 §4.3, §5.4.1, §6](https://arxiv.org/html/2503.09441v2).

Table 1의 무부하 원 궤적 위치 평균 오차는 INDI-PWM **18.27 cm**, Lee **7.52 cm**다. 이는 PWM을 실제 추력으로 대체한 특정 구현 비교다. 자세 오차도 아니고, actuator model을 사용하는 모든 INDI가 실패한다는 증명도 아니다. 원문의 RPM 기반 teacher 없이 우리 gyro·명령으로 잔차를 학습하는 실험은 가능하지만 **LINDI 그대로의 재현**으로 부르지 않는다. 오프라인 label 평활과 온라인 feature 처리도 구분해야 한다. [원문 Table 1](https://arxiv.org/html/2503.09441v2#S5.SS4.SSS1).

## Neural-Fly: DAIML이 실제로 학습한 것

**Neural-Fly Enables Rapid Learning for Agile Flight in Strong Winds**는 *Science Robotics* 7(66), eabm6597(2022), DOI `10.1126/scirobotics.abm6597`이며 열람본은 arXiv v2(2024-04-11)다. 12분은 **6개 정적 풍속 × 2분**, 50 Hz의 36,000 자료점이다. DAIML은 **Domain Adversarially Invariant Meta-Learning**이다. 공통 비선형 표현 `φ`를 오프라인 학습하고, 운용 중 낮은 차원의 선형 계수를 적응시킨다. 네트워크 전체를 매 순간 다시 학습하는 구조가 아니다. [원문 Results, Materials and Methods](https://arxiv.org/html/2205.06908v2).

실험 제어기는 50 Hz 위치 루프에서 힘 명령을 만들고 PX4의 기존 자세제어기를 사용했다. 입력에는 속도·자세·이전 PWM이 포함된다. 따라서 이 논문은 우리 TVC의 직접 actuator 자세 루프를 검증한 자료가 아니다. `잔차 ≈ φ(상태, 과거 명령) × 환경별 계수`라는 분리는 참고할 수 있지만, 두 번의 비행에서 동작했다는 것만으로 DAIML 재현이나 인과 구조 식별을 주장할 수 없다. [원문 UAV Design, Neural Network Architectures](https://arxiv.org/html/2205.06908v2#S4.SS9).

## PIDNet: 존재하지만 실험 대상과 출판 상태를 구분

**Robust PIDNet Control of a Dual-Actuator Thrust Vectoring Platform**, arXiv `2607.27793v1`(2026-07-30)은 실제로 존재한다. 확인한 arXiv 서지에는 저널 게재 정보/저널 DOI가 없다. 본문의 저널 서식 이름만으로 심사·게재 완료를 확정하지 않는다. [arXiv 서지](https://arxiv.org/abs/2607.27793).

§5.1은 quadrature encoder가 있는 **두 선형 actuator**, 500 Hz 제어, 2-DOF gimbal rig를 설명한다. RBF 적응이 actuator 변위 오차와 미분값을 사용한다. 보고된 10% 개선은 이 시험대의 ITNE이며 자유비행 자세 회복률이 아니다. 우리 gyro 기반 기체 자세 문제로 옮길 때는 출력 변수와 가용 센서부터 달라진다. [원문 §5.1–5.5](https://arxiv.org/html/2607.27793v1#S5).

관련 저널 논문 **Data-Driven Disturbance-Observer-Based Actuator-Space Control of a Dual-Axis Thrust-Vectoring Platform**, *Applied Sciences* 16(16), 8330, DOI `10.3390/app16168330`도 확인했다. 제목·방법이 다르므로 PIDNet의 저널 출판 증거로 대체하지 않는다. 이 역시 encoder/control 자료를 이용한 actuator 공간 제어다. [출판사 서지·초록](https://www.mdpi.com/2076-3417/16/16/8330).

## PX4 v1.17.0와 현재 수신 경로

PX4 `VehicleAngularVelocity.msg`에는 FRD 기준 `xyz`(rad/s)와 `xyz_derivative`(rad/s²), sample timestamp가 있다. v1.17.0 구현은 필터된 gyro 차분 뒤 `IMU_DGYRO_CUTOFF` 저역통과 필터를 적용한다. 따라서 별도 각가속도 센서 없이 만들어진 추정량이다. [메시지 정의](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/msg/versioned/VehicleAngularVelocity.msg), [각가속도 생성 코드](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/sensors/vehicle_angular_velocity/VehicleAngularVelocity.cpp#L705).

그러나 기본 [DDS publication 목록](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/uxrce_dds_client/dds_topics.yaml#L52)에서 `/fmu/out/vehicle_angular_velocity`는 주석 처리돼 있다. 이 저장소의 [bridge](../../src/tvc_control/tvc_control/ros/px4_bridge.py)는 `VehicleOdometry.angular_velocity`를 받고 [frame 변환](../../src/tvc_control/tvc_control/ros/px4_convert.py)을 적용한다. 이 검토에서 실제 장치의 새 토픽 수신을 확인하지 않았다. 현재 로그의 gyro로 causal derivative를 시험할 수 있으며, PX4 derivative 직접 전송은 별도의 firmware/DDS 변경·지연 검증 작업이다.

## 우리 기체의 물리식에서 혼동하면 안 되는 것

현재 [rigidbody 모델](../../src/tvc_control/tvc_control/physics/rigidbody.py)의 구조를 쓰면,

\[
I\dot\omega+\omega\times I\omega
=r\times[T n(\delta)]+Q n(\delta)+\tau_{\rm ring}+\tau_{\rm residual},
\quad r=(d_x,d_y,-L).
\]

이는 모델의 구조이지 각 항이 비행에서 정확히 측정됐다는 뜻이 아니다. 링 가속 반작용과 프로펠러 반작용 축도 포함하므로 단일 `T L δ` 식으로 모든 모멘트를 설명하지 않는다.

균일 중력장에서 **전체 기체의 질량중심에 대한 순중력 모멘트는 0**이다. 측방 질량을 달면 전체 질량중심·관성·추력 작용점의 상대 위치가 바뀐다. 임의로 별도 `mg r` 항을 더하면 중복 계산할 수 있다. `mg r`는 지지점 주위의 중력 모멘트이거나, `T≈mg`인 특정 자세에서 **추력 레버암 모멘트**를 근사한 경우에만 방향·투영과 함께 써야 한다. 짐벌 하위 부품의 중력 부하는 전체 기체 CG에 대한 식과 별개다. 이는 위 Newton–Euler 식에서의 좌표·시스템 경계 확인이다.

Quadrotor의 합추력/세 모멘트는 가상 입력으로 배분할 수 있지만 같은 모터와 포화 한계를 공유한다. 평행 이동도 자세와 결합한다. TVC는 링각이 모멘트와 측방 추력을 함께 바꾸므로 결합이 특히 직접적이다. 따라서 'quadrotor는 힘과 토크가 완전히 독립이지만 TVC만 결합된다'는 설명은 부정확하다. [quadrotor 배분·운동식의 원문 예](https://arxiv.org/html/2503.09441v2#S3.SS1).

## 추가 센서 없이 검증할 최소 구조

다음은 문헌의 성능 주장이 아니라 **이 저장소의 오프라인 비교를 위한 설계 제안**이다. 실제 전압 보상 배포는 보류된 기존 결정을 유지한다.

1. **관측 기반 기준선:** 기존 자세제어기와 고정 PID sweep, 같은 gyro 처리·명령 제한·prefix memory를 사용한다. 후보의 이점이 게인 차이 때문인지 먼저 분리한다.
2. **단순 잔차 관측기:** 추정 actuator 상태 `â`와 causal gyro 미분으로 `τ̂_d=LPF[I α̂+ω×Iω−τ_nom(â)]`를 계산한다. 비교할 항들의 지연을 맞춘다. 값과 변화율을 제한하고 적분기와 보상의 중복을 기록한다. 이 잔차를 CG 오차나 진짜 짐벌각이라고 이름 붙이지 않는다.
3. **최소 학습 후보:** 동일 관측기의 부족분을 작은 고정 feature/RBF 또는 작은 network로 예측한다. 입력은 현재까지의 gyro·자세·과거 명령·전압·모델 추정 actuator 상태뿐이다. 학습 label은 짧은 구간의 각운동량 변화에서 nominal torque 적분을 뺀 값으로 둘 수 있다. 미래 구간이 label에 쓰이는 것과 online feature에 들어가는 것은 다르다.
4. **표현과 적응 분리:** `τ̂_d=Φ(h_≤t) a_t`로 두고 `Φ`는 train 환경에서 고정하며, `a_t`만 과거 관측으로 제한된 갱신을 한다. 단순 ridge/RLS라면 'DAIML inspired'라고 표기한다. domain-adversarial 학습과 composite adaptation을 실제로 구현하지 않았으면 DAIML 재현이라고 부르지 않는다.

제안하는 구간 label의 정확한 의미는

\[
\bar\tau_{d,k}=\frac{1}{\Delta}
\left\{I[\omega(t_k+\Delta)-\omega(t_k)]
+\int_{t_k}^{t_k+\Delta}\omega\times I\omega\,dt
-\int_{t_k}^{t_k+\Delta}\tau_{\rm nominal}(\widehat a)\,dt\right\}.
\]

이는 **그 구간의 평균 모델 잔차**다. 손 접촉, 관성 오차, 실제 actuator 추정 오차가 함께 들어갈 수 있다. 미래 label을 만들었다는 이유로 미래 자료를 feature 정규화·filter warmup·입력 추정에 사용하면 안 된다. 인과적(causal) 계산은 '미래를 보지 않는다'는 뜻이며, 관측 자료만으로 질량중심·마찰·손힘의 인과 효과를 분리해 식별했다는 뜻은 아니다.

| 필요한 정보 | 현재 시작 가능한 경로 | 남는 제한 |
|---|---|---|
| 자세·각속도·sample 시간 | PX4 추정/기존 Pi·PX4 로그 | frame, 지연, jitter를 맞춰야 한다. |
| 각가속도 | gyro의 causal derivative | 잡음·필터 지연과 대역폭의 절충이다. |
| 실제 링각·RPM 대신 actuator 상태 | 매핑과 지연/속도 제한 모델 | 실제 위치 관측이 아니며 하중 의존성을 놓칠 수 있다. |
| 잔차 moment | 각운동량 변화와 nominal model | 독립적인 힘/토크 정답 센서가 아니다. |
| 여러 환경 | 비행/run 단위 분리 | 현재 소수 실험으로 광범위한 일반화는 판단할 수 없다. |

encoder/RPM을 추가하면 식별 불확실성을 줄일 수 있으나, 위 비교를 시작하기 위한 절대 전제는 아니다. 반대로 추가 센서가 없다는 이유로 모델의 hidden actuator 값을 학습 입력에 제공하면 센서 없는 실험이 아니다.

## 결과를 판단할 때 고정할 경계

Train run/event만으로 scaler·filter·모델·게인을 선택한 뒤 holdout 전체 사건을 평가한다. 같은 push의 여러 시작점을 독립 실험 수로 세지 않는다. 손 접촉 불확실성과 timestamp 오차는 별도 민감도로 남긴다. 피드백이 모델 오차를 가릴 수 있으므로 명령 입력 재생의 angular response와 closed-loop response를 함께 보고, pointing error뿐 아니라 측방/축방향 각속도·모멘트/PWM 포화·45° 종료도 포함한다. U135의 목표는 자세·각속도이며 위치 성능은 이 판단에서 제외한다.

합성 기체의 hidden load/actuator truth는 label 또는 채점에만 쓸 수 있고, 실제 센서처럼 controller에 주면 안 된다. 잡음 0.5/1.5 deg/s 같은 숫자는 사전 가정이지 측정값이 아니다. 합성 train/test 성공은 동일 모델군 안의 결과이며 실제 비행 검증을 대신하지 않는다. 이미 본 U135/U139를 나눠 평가하는 경우에도 blind test가 아니라 retrospective holdout이라고 쓴다. 불리한 실패 구간을 자르거나 사후 tuning해서 개선으로 발표하지 않는다.

INDI, residual compensation, 제한된 adaptive weight, actuator-state estimation은 기존 방법이다. 이들의 조합만으로 새 연구 기여를 주장하지 않는다. 센서 제약이 있는 이 TVC에서 지연·포화·학습 전이까지 다루는 실증이 가능한 연구 질문이며, 새로움과 실기체 효과는 아직 미확정이다.
