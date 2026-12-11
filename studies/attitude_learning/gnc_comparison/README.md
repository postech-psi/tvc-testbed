# 그림 1D의 TVC 제어기 비교

그림 1D의 점은 각 플랫폼의 질량과 추력이다. 이 비교는 그 그림이 인용한 여섯 논문의 제어 구조를 POSTECH UGRP 기체 모델에 연결해 폐루프 오차를 계산한다. 여기에 이 기체의 fast_plus PI와 속도·가속도 선행 보상을 추가한 PI를 대조군으로 넣었다. [2026-11-18 수정 결과](../../../out/gnc_comparison_20261118_flight_pi/REPORT.md)

## 원문과 이식 범위

| 그림 표기 | 구현과 기체에 맞춘 변경 |
|---|---|
| This work | 11월 15일 설정의 FlightController.step에 fast_plus, GPS HOLD, ALT HOLD를 선택한 공중 초기 상태와 원하는 위치·높이를 입력한다. PI + FF는 같은 루프의 속도·가속도 합산점에 기준값을 추가하고 기존 한계와 적분 제한을 적용한다. |
| Linsen | 유도 식 (9)의 자유 종단시간·에너지 최적화, 식 (10–12)의 직접 액추에이터 NMPC와 CGL 2초 지평, 식 (16–17)의 외력·외부 모멘트·추력 및 토크 스케일 EKF를 연결했다. 50 Hz에서 노드별 예정 위치·속도를 추종한다. NMPC 내부 모델에는 명령 각도·각속도와 실측 추력·토크 맵을 포함한다. 구동기 자체의 동특성과 지연은 공통 플랜트에서 적용한다. [ICRA 원문](https://infoscience.epfl.ch/server/api/core/bitstreams/ad287a78-7931-46c9-8028-1e541a1e3a40/content) |
| Spannagl | 식 (1)의 자유 종단시간·추력률 유도, 식 (2–8)의 추력 상태와 아홉 오프셋을 갖는 25 Hz NMPC, fast_plus 자세/각속도 루프를 연결한다. 매 업데이트에서 유도의 현재 위치·속도를 지평 전체에 유지한다. 원문에 생략된 자세 목표 추출은 지난 개발 비교에서 정한 0.48초 예측 노드다. 측정은 공통 융합 상태, 오프셋 추정은 기존 포트의 증강 EKF다. [IROS 원문](https://arxiv.org/abs/2103.04709) |
| QuadRocket | 식 (14–19)의 제어점 변환, 식 (20–63)의 축 방향 기반 적응 백스테핑과 세 외란 추정기를 구현했다. 미분항은 상태와 기준 궤적 미분을 사용해 자동미분으로 계산한다. 제어점 이동량은 평균 횡관성/(질량 × 레버암)이며 점수는 다른 방법과 동일한 무게중심 목표에 대해 계산한다. 쿼드로터의 각속도 루프와 모캡 기반 구동기 자세 추정은 구동 방향의 1차 필터와 기존 짐벌 위치 루프로 이식했다. 플랜트는 비대칭 관성, 두 서보, 지연과 짐벌 반작용을 갖는다. [TAES 원문](https://arxiv.org/html/2607.02474v1) |
| Santos | E-Rocket 식 (9–18)의 위치 PID와 가속도 선행 보상, Euler 자세 PID를 구현했다. 원문의 좌표계·할당은 우리 쪽의 z-up 및 모터/짐벌 할당으로 변환했다. 수평 요구 기울기를 8°로 제한하고 기체 모델에 맞춘 게인을 사용한다. [IFAC 원문](https://arxiv.org/html/2512.06535v2) |
| Chen | IEEE TRO의 *Design, Modeling, and Control of a Coaxial Drone* 식 (20–36). 위치 PD와 축 회전 PD, 힘-짐벌 비선형 역변환과 동축 토크 할당, 횡각속도 감쇠를 연결했다. 짐벌 축 순서를 기체에 맞추고, 원문의 초기 호버 게인을 유지한 이식판과 자세 복원·고도 적분을 추가한 이식판을 각각 계산한다. [저자 소속기관 원문](https://faculty.sustech.edu.cn/wp-content/uploads/2024/05/2024050116133964.pdf) |
| Denton | *Design, development, and flight testing of a tube-launched coaxial-rotor based micro air vehicle* Fig. 16의 각도 P → 횡각속도 PID, 축 각속도 PI를 재현했다. 5:1 실행 비율을 우리 상태 공급 주기인 20/100 Hz로 환산했다. 게인은 fast_plus를 출발점으로 삼고 논문의 횡축 D 항을 연구 설정으로 추가했다. 조종사 목표 대신 비교군과 같은 GPS/고도 루프를 붙이고, 호버 추력에서 각속도 보정값을 링 명령으로 환산했다. [원문](https://journals.sagepub.com/doi/full/10.1177/17568293221117189) |

Linsen과 Spannagl의 수치 해법은 기존 포트의 CasADi/IPOPT를 그대로 사용한다. 두 솔버와 미공개 파라미터의 범위는 [Linsen 원문 대응](../paper_reproduction/LINSEN_FIDELITY.md)과 [Spannagl 원문 대응](../paper_reproduction/SPANNAGL_FIDELITY.md)에 있다. 네 나머지 방법에는 같은 기준 궤적을 공급한다. 경로 최적화를 따로 정의하는 두 논문에는 동일 임무의 자체 유도를 풀어 각 논문 추종기와 두 PI 대조군에 모두 공급했다.

## Chen 원식의 기울기와 이식판

우리 기체에서 양의 inner 각도 δ는 양의 x 방향 힘과 음의 y축 토크를 동시에 만든다. 호버에서 관성계 목표 수평력이 0이고 기체가 y축으로 θ만큼 기울면, Chen의 몸체 좌표 힘 역산은 δ ≈ −θ + k_d θ̇를 명령한다. 힘 작용점이 무게중심보다 L 아래에 있으므로 I_y θ̈ ≈ LT θ − LT k_d θ̇가 된다. 선형화에서도 양의 실근이 하나 남는다. **Chen stabilized**의 자세 오차 항은 δ에서 이 기울기 항의 방향을 뒤집는다. 기준 기체 각도는 같은 힘 방향에서 모델의 정상상태 짐벌 트림을 빼서 구한다. 이식판의 수평 PD와 축 감쇠도 재설정했고, 추력 6% 감소에서 고도 정오차를 줄이는 수직 적분을 추가했다. 이식판의 점수는 이 변경들을 합친 것이다.

## 시뮬레이션과 지표

- 동일 플랜트는 현재 vehicle.yaml의 1.1733 kg, 관성 전체, 레버암 97 mm, 측면 CG 추정치, 비대칭 짐벌과 2모터 3차 추력·토크 맵을 사용한다. 연구가 사용한 안쪽 짐벌 범위는 −15.13°~+6.46°, 바깥쪽은 −6.86°~+6.77°다. 모터 최대 2,000 µs, 추력 상한 14.39 N, 축 토크 상한 0.04 N·m를 사용했다.
- 100 Hz 상태 입력, 2 ms 플랜트 적분 간격, 8 ms 상태 지연, 13 ms 전송 지연 설정, 30 ms 짐벌 지연, 약 100 ms 모터 시정수 및 링 반작용을 적용했다. 전송 지연은 적분 격자에서 14 ms에 적용된다. 모든 제어기는 같은 초기 상태와 이미 보낸 액추에이터 명령에서 출발한다.
- **공통 경로**는 0.85 m 호버에서 힘 펄스를 받고 복구, 2 m 이동, 1.15→0.40 m 이동 하강이다. 움직이는 기준은 네 번 미분 가능한 동일한 궤적이다. 정상 조건과 동일 잡음 시드를 공유하는 복합 조건을 사용했다. 복합 조건의 추력 스케일 0.94, 레버암 스케일 0.8, 추가 짐벌 지연 20 ms와 상태 오차는 민감도 가정이다. 각 분기는 같은 수직 자세와 공중 정지에서 시작하며 이전 GPS 트림 적분 상태는 0으로 시작한다. 측면 CG는 재조립 전 값을 변환한 추정치다.
- **논문 유도**에서 Linsen은 구간별 CGL 다항식, Spannagl은 30개 노드의 선형 보간으로 추종기에 p/v를 공급한다. 2 m 이동에서 Spannagl 식 (1)의 속도 슬랙 가중치 10000으로 미수렴한 첫 계산은 [실행 기록](../../../out/gnc_comparison_20261118/manifest.json)에 남겼다. 최종 이동 계산에서는 기존 재현 코드 기본값 100을 사용해 수렴했다. 접근에는 10000을 사용했다. 이 선택은 유도 수렴을 기준으로 했으며, 이동 계획에서 0.5 m/s는 소프트 경계다.
- 45° 초과가 세 연속 상태에 나타나거나 발 형상이 바닥을 관통하면 분기를 끝낸다. 조기 종료 후의 계획 시간에는 XY 3 m, 높이 1 m, 기울기 45°를 점수에 채운다. 도달은 계획 창을 끝내고 종점 XY ≤0.25 m, 높이 ≤0.15 m, 속도 ≤0.25 m/s를 모두 만족한 경우다. CSV는 도달 여부, 각 오차, 최대 기울기, 포화 시간 비율, 추력 적분, 풀이 시간과 실패 횟수를 제공한다.
- 검증 범위는 합성 공중 비행과 0.40 m 접근점까지다. GNSS 오차와 구동기 변화는 모델 가정이며, 독립 시드의 통계나 지면 접촉 이후의 운동은 별도 시험이 필요하다. 계산 소요시간은 로컬에서 쟀다. 추종 시뮬레이션은 NLP 풀이가 해당 틱에 적용된다는 가정을 사용한다.

## 2026-11-18 PI 대조군 재검산

첫 비교의 래퍼는 ALT HOLD의 추력 변화율 제한이 걸리면 GPS의 수평 적분도 동결했다. 실제 FlightController는 가용 추력, 할당기의 포화와 자세 추종 오차를 본다. fast_plus PI, PI + FF와 Denton을 같은 비행 콜백에 연결해 다시 계산했다. 정상 fast_plus의 종점은 재현됐고, 복합 조건의 종점 수평 오차는 줄었다. 두 조건 모두 fast_plus의 여섯 분기는 종점 기준보다 수평 오차가 컸다. [초기 비교](../../../out/gnc_comparison_20261118_final/metrics.csv) · [수정 비교](../../../out/gnc_comparison_20261118_flight_pi/metrics.csv) · [초기 트림과 정착 시간 분기](../../../out/pid_diagnosis_20261118.csv)

정상 호버에서 외란을 주기 직전(1.49초)부터 수평 오차가 0.69 m였다. 무트림 직립 초기화에서 모멘트를 만드는 요인은 모델의 약 3.7 mm 측면 CG 오프셋이다. 이 가정을 0으로 바꾸면 2 m 이동과 하강은 정상·복합 조건 모두 종점 기준을 통과하고, 8초 외란 호버는 두 조건 모두 기준에 못 미쳤다. 종료 대기만 24초 늘린 경우 정상 조건 세 과제가 모두 통과했고, 복합 조건은 이동과 접근이 통과했다.

## 기존 제어기와의 추가 비교

candidate_comparison.py는 현행 PI+ESO, LQR+ESO, INDI와 기존 연구용 선형 MPC+ESO를 같은 FlightController의 GPS·고도 루프에 연결한다. 선행 보상 대조군은 PI와 LQR+ESO에 같은 계획 속도·가속도를 입력한다. 공통 경로를 즉시 시작하거나 30초 먼저 고정점을 유지한다. 후자의 평가 시계는 과제를 시작할 때 0이 되고, 호버 중의 추정기·적분기와 실제 모델 상태는 그대로 이어진다. 호버 중에는 Linsen의 예측 지평도 고정점을 받는다. [추가 비교 결과](../../../out/gnc_candidate_comparison_20261118/REPORT.md)

## 재실행

Windows 터미널에서 실행한다. Python 패키지는 NumPy, SciPy, pandas, PyYAML, matplotlib, CasADi/IPOPT다. 출력 폴더는 실행마다 새 이름을 사용한다.

~~~powershell
$env:OPENBLAS_NUM_THREADS='1'
$env:OMP_NUM_THREADS='1'
python -m studies.attitude_learning.gnc_comparison.benchmark --workers 4 --output gnc_repeat
python -m studies.attitude_learning.gnc_comparison.audit gnc_repeat --latency
python -m studies.attitude_learning.gnc_comparison.publish gnc_repeat
python -m studies.attitude_learning.gnc_comparison.candidate_comparison --workers 6 --output gnc_candidates_repeat
python -m pytest studies/attitude_learning/gnc_comparison studies/attitude_learning/paper_reproduction/test_linsen.py studies/attitude_learning/paper_reproduction/test_spannagl.py -q
~~~

benchmark.py가 out 아래에 분기별 상태·기준·명령과 결과를 저장하고 입력 파일 해시를 재확인한다. audit.py는 저장한 궤적에서 지표를 다시 계산하고 명령 경계, 시간과 소스 해시를 검사한다. --latency를 주면 별도 열두 분기에서 Linsen 20 ms와 Spannagl 40 ms의 고정 명령 지연을 시험한다. publish.py가 그 파일에서 비교표와 플롯을 재생성한다. 개별 시나리오만 재실행하려면 --method, --task, --condition, --common-only를 사용할 수 있다.
