# 회수 원본을 합친 실비행 재분석과 컨트롤러 개선 계획

2026-12-09. 주 분석 범위는 11/18 랩미팅 이후의 실비행·유추력 비행 시도다. 이전 기록도 전체 목록·ARM 구간·기록 품질을 점검했으며, 지지·매달기·모터 비활성 시험을 실비행 성능에 섞지 않았다. PPT는 만들지 않았다.

**소프트웨어 후속:** 이 문서의 실제 비행과 소스 진단은 ESO 수정 전 기록이다. 이후 요청으로 [힘 기준 ESO 수정](../CONTROL_DEVELOPMENT.md#2026-12-09-local-force-consistent-eso-correction)을 로컬 코드에 구현하고 오프라인 검증했다. 아래 실비행 figure는 수정 후 성능을 뜻하지 않는다.

[24개 그림 미리보기](../../out/flight_reanalysis_20261209/contact_sheet.png) · [컨트롤러별 32기록 CSV](../../out/flight_reanalysis_20261209/controller_flights.csv) · [72개 시험 사건 CSV](../../out/flight_reanalysis_20261209/figures/test_episodes.csv)

**새 결론은 세 가지다.** ① 센서 상태가 계속 들어오는 동안 제어 명령이 0.62/0.38초 끊긴 실측 구간이 있다. ② 다섯 LQR 짧은 시도는 PX4 Hold 전환과 제어권 상실을 동반했다. ③ 마지막 추락은 GNSS 속도·출력 PWM·기울기·DISARM 순서를 확인할 수 있게 됐다. 이것들은 기존의 수평 ESO 모델/보상 불일치와 함께 다뤄야 하는 서로 다른 문제다.

## 1. 무엇을 다 받았고, 무엇이 원래 기록되지 않았나

| 범위 | 확인 결과 |
|---|---|
| Pi 전체 런 목록 | 107개를 내용으로 분류. 날짜를 수집 필터로 사용하지 않음 |
| 비행/ARM·미분류 원본 수집 | 66개 런, 560파일, 3,615,896,758 bytes. 새로 371파일/3,162,495,882 bytes, 기존 189파일 재사용. 모두 최초 SHA-256 대조 완료 |
| 반복 수집 | 검증된 크기·수정 시각·로컬 파일 상태를 재사용. 변경 없는 560파일의 로컬 재확인 0.07초, 누락 0. 새/변경 파일만 해시 검증·수집 |
| 이전 기록까지 CSV 점검 | 선별 런의 CSV에서 84개 ARM 구간을 검출. 지지 시험과 구버전 설정이 포함되므로 84회 실비행을 의미하지 않음 |
| 11/18 이후 지상 기록 | 32건 전부 대조. 모터 비활성 벤치 3건을 뺀 29 ARM 기록 모두 native ULog와 연결, 28건은 CSV ARM도 연결 |
| 실제 성능 비교 모집단 | 추가로 무추력 ARM 1건 제외: PI 14, PI+ESO 7, LQR+ESO 7개의 유추력 시험/비행 시도. 독립적인 동일 조건 반복 실험 28회가 아님 |
| native ULog | 활성 사본 3 + 이번 USB 회수 17 + 백업에서 복원 10 = 30파일. 이 중 29개 ARM 기록과 분류용 무장해제 기록 1개. 파싱 손상·logger dropout 0 |
| rosbag | 66파일 전체 구조/CRC 읽기. 정상 footer 49, 불완전/빈 파일 17. 최근 15런과 CSV 없는 미분류 런의 ROS 메시지는 내장 스키마로 해독. 해당 해독 오류 0 |
| 시험 사건 | 고도 목표 변경 41, 경로 시험 13, LAND 18 = 72개. 같은 ARM 안의 여러 사건을 독립 비행 반복으로 세지 않음 |

**받은 파일이 완전한 사본이어도 그 원본의 기록 범위가 짧을 수 있다.** 다음 결손은 재다운로드로 채워지지 않았다.

| 기록 | 남은 원본 범위의 한계 |
|---|---|
| 11/29 16:22:15 | bag debug가 마지막 지상 ARM 표본보다 약 15.9초 먼저 끝남. CSV·ULog는 있음 |
| 11/29 16:35:52 | CSV 약 12.1초, bag debug 약 28.2초 일찍 끝남. ULog로 상태·출력을 보완 |
| 12/3 18:43:13 지상 녹화 | CSV 약 24.3초, bag debug 약 26.5초 일찍 끝남. native 외부 DISARM 기록은 있음 |
| 12/4 17:34:18 | Pi CSV/bag가 이 ARM 시작 전에 끝남. native U008과 지상 기록으로 분석; 이 비행의 ESO·GPS 적분 내부값은 미기록 |
| 12/5 01:19:29 | bag debug 끝 약 1.4초 결손. CSV·ULog는 있음 |

CSV 연결은 공유된 Pi source stamp로 했으며 최대 ARM 시작 차이는 63 ms다. ULog 날짜는 파일명 대신 내부 GNSS UTC로 확인했고 지상 ARM 시각과 최대 약 0.68초 차이다. 상세값: [소스별 커버리지](../../out/flight_reanalysis_20261209/source_coverage_by_ground_record.json), [107런 목록과 84 ARM](../../out/flight_reanalysis_20261209/record_census.json), [수집 완료](../../out/flight_reanalysis_20261209/pi_completeness.json).

## 2. 컨트롤러별로 무엇을 말할 수 있나

- **PI:** 11/28, 11/29, 12/4, 12/5에 사용. `fast_plus`와 `sim_tuned`, 모터 cap 0.9/1.0, 고도 상승 제한, inner −15.13/−10°가 섞인다. PI라는 이름만으로 모두 동일 설정 반복으로 묶을 수 없다.
- **PI+ESO:** 11/29 `sim_tuned`, 12/3·12/4 `fast_plus`. 12/4 최종 추락은 앞선 동일 런에서의 모드 선택을 근거로 PI+ESO로 분류하되 마지막 내부 추정값은 없다.
- **LQR+ESO:** 11/29 7시도. 다섯 개는 Offboard를 잃는 짧은 시도로 별도 집계한다. 경로/고도 비교에 쓸 수 있는 기록은 적다.
- **Adaptive:** 이번 실제 비행 모집단에서 확인된 비행 0. 기존 옵션은 물리 질량·CG·관성을 갱신하는 제어기가 아니라 잔차 bias/scale 계수를 갱신한다.

### 동일 4 m 사각형: 제어 활동과 추종 오차의 교환

| 추정/명령 기반 지표 | PI+ESO | LQR+ESO |
|---|---:|---:|
| XY RMS | 0.429 m | 0.457 m |
| XY P95 | 0.670 m | 0.740 m |
| 두 링 명령 변화율 RSS RMS | 6.629 °/s | 4.783 °/s |
| 수평 body-rate RSS RMS | 4.606 °/s | 4.202 °/s |

LQR 구성의 링 명령 활동은 약 **28% 작았지만**, 이 한 시험의 XY RMS는 더 작지 않았다. 설정별 n=1이며 필터·제어법·초기 상태 효과를 분리한 실험이 아니다. 링 변화율은 실제 서보 이동이 아니다. 방향별 네 변의 XY RMS도 PI+ESO `0.422/0.360/0.412/0.509 m`, LQR `0.632/0.474/0.370/0.277 m`로 순위가 바뀐다. 변 네 개는 한 비행의 연속 구간이다. [Fig. 01](../../out/flight_reanalysis_20261209/figures/fig01_square4m_controllers.png)와 Fig. 14.

같은 4 m 사각형을 수행한 plain PI 기록은 없어 PI→ESO의 수평 성능 개선은 이 비교로 평가할 수 없다.
후속 점검에서 PI+ESO 사각형 안에 0.125초 명령 공백 1회가 확인됐다. LQR 사각형 안에는 50 ms 초과 공백이 없었고, 그 비행의 0.168초 공백은 경로 시작 전이다. 위 수치는 런타임을 포함한 구성 전체의 실측 결과이며 순수 제어법 차이로 해석하지 않는다.

### 같은 고도 명령, 첫 3초

| 입력 | PI | PI+ESO | LQR+ESO |
|---|---:|---:|---:|
| 0.6→1.0 m 고도오차 RMS | 0.186 m | 0.204 m | 0.273 m |
| 1.0→1.5 m 고도오차 RMS | 0.264 m | **0.290 m** | 0.261 m |

0.6→1.0 m의 초기 실제 추정 높이는 `0.608/0.586/0.556 m`로 다르다. 1.0→1.5 m PI+ESO는 원래 CSV 0.619초 공백 때문에 미채점했으나, 계속 기록된 상태 입력으로 복원했다. 동일 프레임·기준 오프셋과 겹치는 CSV z값의 일치를 확인했고, 50 ms보다 긴 상태 보간을 하지 않았다. **복원값은 명령 갱신 공백까지 포함한 시스템 응답이며, 제어법 자체만 비교한 값이 아니다.** 전반적인 ESO/LQR 우월성이나 동등성을 입증하지 않는다.

## 3. 새로 확인한 런타임 문제: 상태는 오는데 명령이 멈춘다

| Pi 런 | CSV source 간격 | `/tvc/command` 수신 간격 | 내부 검증창의 상태 표본 | 다음에 기록된 dt |
|---|---:|---:|---:|---:|
| 11/29 16:48 PI+ESO | 0.619 s | 0.618 s | 54 | 0.050 s |
| 12/4 17:28 PI+ESO | 0.379 s | 0.385 s | 31 | 0.050 s |

두 경우 모두 `/tvc/state`는 계속 들어오며, command와 debug가 함께 끊긴다. 상태 fingerprint로 연결한 native 구간에서도 motor 2개·gimbal 2개의 PWM이 각각 5개/2개 관측 표본 동안 그대로이고 Offboard(14)가 유지된다. 관측은 마지막 입력을 유지한 출력과 일치한다. 전체 rosbag 기록이 멈춘 상황이나 센서 입력 전체의 소실로 설명되지 않는다. 전후 `compute_s`는 약 1.7–6.0 ms이므로 평균 계산시간만 보고 100 Hz 실행을 보장했다고 말할 수 없다.

현재 노드의 dt는 nominal 10 ms의 5배로 제한된다. `compute_s` 계측은 command publish까지이며 그 뒤의 debug publish·CSV I/O 및 다른 콜백 대기를 모두 설명하지 않는다. **어느 연산이 막혔는지는 이 로그만으로 분리하지 못했다.** DDS publish backpressure, 파일 flush, executor/다른 콜백과 스케줄링을 구간별로 계측해야 한다. 같은 두 구간이 마지막 추락의 직접 원인이었다고 확대하지 않는다.

[최근 런 전체의 명령 공백 목록](../../out/flight_reanalysis_20261209/all_recent_command_gaps.json), [Fig. 24](../../out/flight_reanalysis_20261209/figures/fig24_command_gaps_and_recovered_step.png), [실측 간격·복원 검증](../../out/flight_reanalysis_20261209/command_gap_audit.json). 상태·명령·debug의 **header 시각과 실제 bag 수신 시각 모두** 확인했다.

### 발생 빈도와 연구에서의 취급

명령 topic을 확인할 수 있는 유추력 27시도의 ARM 관측 구간은 **2,226.2초(37.1분), 222,283개 명령 간격**이다. 50 ms 초과 공백은 **8회, 6시도**이며 모두 100 ms를 넘었다. 200 ms 초과는 2회, 500 ms 초과는 1회다. 공백 8개의 총 지속시간은 1.783초, 관측 시간의 **0.080%**다. 이는 공백 시간 비율이며 안전성 확률이나 전체 비행 모집단의 발생률이 아니다. 비행 중과 지상/착지 구간을 포함한 ARM 구간이며, 미기록 tail과 최종 추락 비행은 분모에도 넣지 않았다.

| 지상 시각 근사, KST | Controller | 명령 간격 | 당시 선택 상태 |
|---|---|---:|---|
| 11/28 19:39:13.6 | PI | 120 ms | ALT |
| 11/29 16:12:16.8 | PI | 123 ms | LAND |
| 11/29 16:12:21.8 | PI | 126 ms | LAND |
| 11/29 16:15:37.1 | PI+ESO | 125 ms | ALT + 4 m 사각형 |
| 11/29 16:40:09.3 | LQR+ESO | 168 ms | ALT, 사각형 시작 전 |
| 11/29 16:48:56.1 | PI+ESO | **618 ms** | 1.5 m ALT |
| 12/4 17:28:53.2 | PI+ESO | **385 ms** | 0.8 m ALT |
| 12/4 17:31:09.7 | PI+ESO | 117 ms | LAND |

시각은 Pi의 잘못된 날짜 대신 지상 wall/source offset으로 연결한 근사값이다. 모든 8개에서 명령 header와 bag 수신 간격이 일치하고 상태 표본은 계속된다. 가장 큰 두 공백은 native PWM 유지까지 대조했고 나머지 6개의 actuator 출력은 여기서 독립 확인하지 않았다. 12/5 네 PI 시도의 관측 ARM 합계 약 3.85분에서는 50 ms 초과 공백 0회다. 이것만으로 최신 배포가 원인을 해결했다고 판단하지 않는다.

**연구의 주원인으로 확대하지 않는다.** 드문 실행 이상으로 별도 집계하고 해당 시험 창을 표시하거나 분석 목적에 맞게 제외한다. 0.618초가 포함된 고도 입력을 깨끗한 제어법 비교로 사용하지 않는다. 정상 구간과 ESO 구조 연구는 진행할 수 있다. 코드에는 실제 명령 간격과 전체 콜백 계측을 먼저 추가하고, 원인이 확인되면 해당 blocking 경로를 고친다. 현재 자료는 I/O가 정확한 원인이라는 단정이나 전체 runtime의 재작성을 뒷받침하지 않는다. [분모·전 사건·ARM별 결과](../../out/flight_reanalysis_20261209/timing_gap_frequency.json).

## 4. 사고·시험 중단을 원인별로 분리

### 11/29 LQR 짧은 다섯 시도

다섯 ULog 모두 `battery_low_remaining_time`과 Offboard(14)→Hold(4) 전환이 있다. Hold 진입 전 최대 기울기는 약 **1.97–2.63°**였고 이후 약 5초 동안 후보 컨트롤러의 비행 권한을 잃는다. 제어기 자체의 불안정 다섯 회로 세면 안 된다. 운용 신뢰성 실패로는 남기고, 정상 제어권이 유지되는 추종 시험과 분리한다. [Fig. 22](../../out/flight_reanalysis_20261209/figures/fig22_lqr_five_interrupted_attempts.png), [수치](../../out/flight_reanalysis_20261209/lqr_interruptions.json). 상태 번호는 [PX4 v1.17 정의](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/msg/versioned/VehicleStatus.msg), 잔여시간 동작은 [failsafe 구현](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/commander/failsafe/failsafe.cpp)을 대조했다.

### 12/3 외부 DISARM

기존 native 기록은 비행 중 일반 DISARM 발신 `255/190`과 잘못된 landed 판단을 식별했다. 발신 애플리케이션 자체는 여전히 미식별이다. 이것은 수평 ESO 드리프트와 다른 고장 경로다. 새로 받은 Pi 사본도 기존 cutoff를 넘는 끝부분을 복구하지 못했다. [사고 원기록](../bringup_log.md#2026-12-03-external-disarm-during-land-request).

### 12/4 17:34 마지막 추락

native U008은 다음을 추가로 확정한다.

- 큰 수평 이동 동안 XY·Z·속도·heading reset counter가 바뀌지 않는다. GNSS 수평 속도도 ARM 구간에서 약 **9.0 m/s**에 도달한다. 단순한 한 번의 위치 reset로 설명되지 않는다. GNSS와 EKF는 완전히 독립된 ground truth는 아니다.
- inner 출력은 **2000 µs**에 반복/지속 도달한다. 이는 기록된 소프트웨어 출력 한계이며 실제 링각 또는 기계적 끝점을 측정한 값이 아니다.
- motor PWM은 이륙 전후 **2000 µs**까지 올라간다. Pixhawk가 낸 명령에 급상승이 보인다. 실제 추력·RPM·ESC 내부 동작까지 측정한 것은 아니다.
- 도주가 진행된 뒤 모터가 먼저 idle 수준(관측 표본 약 ARM+12.851 s, 1080 µs)로 내려간다. 지상 기록의 스로틀 하강과 일치한다. 이미 발생한 도주와 마지막 추력 감소를 분리해야 한다.
- native 자세가 처음 45°를 넘은 표본은 ARM+12.895 s, Pi 강제 DISARM 명령은 +12.940 s다. 표본 간격으로 약 **45 ms**다. RC kill 채널은 이 native 기록 안에서 1494로 유지된다. 지상 기록의 나중 kill을 추락 시작 원인으로 볼 수 없다.
- PWM은 약 10 Hz로 기록되어 정확한 모터/서보 물리 지연을 이 표본만으로 식별할 수 없다. command, 출력, 실제 운동은 구분한다.

**남은 불확실성:** 마지막 비행의 ESO 추정·GPS 적분 내부 기록은 없다. 앞선 런의 FF 상쇄와 기계 손상 보고는 관련 가설이지만, 정확히 어느 항이 얼마를 유발했는지 또는 실제 링이 명령을 따라갔는지는 확정할 수 없다. [Fig. 21](../../out/flight_reanalysis_20261209/figures/fig21_dec04_crash_native.png).

## 5. 드리프트와 12/5 baseline의 반복성

12/4 LAND는 진입 상태가 다르다. 예를 들어 세 번째 PI+ESO LAND는 **이미 XY 오차 3.85 m**에서 시작한다. 첫 3초 이동 4.20 m를 LAND가 처음부터 만들어 낸 거리로 해석하지 않는다. 그 시점의 한 축에서 GPS 보정 약 +7.25°와 ESO 약 −6.04°가 상쇄되어 순 보정은 약 +1.21°다. 포지션 적분은 어떤 구간에서는 5° 부근이고 다른 구간에서는 거의 0이므로 모든 사례를 적분 포화 하나로 설명할 수 없다. Fig. 06·15·18을 함께 본다.

12/5 네 비행은 새 manifest로 모두 **PI fast_plus**, 12/4 23:16 배포임을 확인했다. archived 설정상 inner 음수 한계가 −15.13→−10°로 줄었고, PWM 보정의 기존 끝점은 명시적인 extension 형식으로 분리됐다. 원래 2000 µs 보정 끝점을 −10°로 재스케일한 변화가 아니다. 다른 환경·기계 상태·운용 입력도 달라 단독 요인 실험은 아니다.

네 ARM의 최대 기울기는 약 **17.2/9.9/5.8/17.9°**로 달랐다. 전체 ARM 최대값에는 이륙·조작·착지와 모드 변화가 섞이므로 이 숫자를 정상 호버의 재현성 지표로 쓰지 않는다. 동일 PI의 0.8 m ALT ON 사건 7개를 별도로 추출했고, 짧게 중단된 사건도 목록에 남겼다. 채점 가능한 사건들의 시작 높이가 크게 달라 단순 분산을 제어기의 고유 반복 오차로 볼 수 없다. 한 Dec 5 사건은 첫 3초 고도 RMS 약 **0.032 m**이면서 body-rate RSS RMS 약 **27.5°/s**다. 고도 추종 한 지표가 작다고 자세 진동까지 작지는 않다. [Fig. 17](../../out/flight_reanalysis_20261209/figures/fig17_dec05_pi_four_flights.png), [Fig. 23](../../out/flight_reanalysis_20261209/figures/fig23_pi_same_08m_command.png).

높이는 독립적인 지면 이격 거리가 아니다. ARM/모드에 따라 기준과 유효 상태가 달라지는 부분을 연속 물리 궤적으로 잇지 않는다. Fig. 17은 ALT/LAND의 높이만 표시하고, disarm·수동 구간을 연결하지 않았다. 이후 LAND에서 음수 높이가 보이더라도 지면 아래로 실제 내려갔다고 주장하지 않는다.

## 6. ESO의 목적과 현재 구현에서 틀리거나 부족한 가정

**팀이 생각한 모델 불확실도 보상은 ESO의 타당한 목적이다.** 질량·관성·CG·실제 추력 방향과 nominal 모델의 차이를 합쳐 동역학 잔차로 추정할 수 있다. 다만 그 잔차를 어떤 입력으로 상쇄할지가 일관돼야 한다.

```text
actual acceleration = R(q) F_nominal(gimbal, thrust) / m0 - g e_z + d_v
F_desired_world = m0 (a_reference + g e_z - d_v_estimate)
```

- 기존에도 **gimbal/thrust를 포함한 물리 예측식은 있었다.** 부족한 것은 추정한 힘/가속도 잔차와 보상 입력의 공통 정의다. 현재 수평 ESO는 gimbal force 모델을 포함해 잔차를 추정하지만 보상은 body tilt에 `−d/g`로 더한다. body tilt만을 nominal 입력으로 보는 outer loop와 nominal이 맞지 않는다.
- 비영(非零) ESO 추정값은 그 자체로 버그나 순수 바람의 증거가 아니다. 실제 모델 오차도 포함해야 한다. 앞 채팅의 ‘가짜 외란/실제 힘 아님’이라는 표현은 원인 식별의 범위를 과하게 단순화했다. 총외란을 물리 원인별로 나누지 못하는 점과 보상 map의 불일치를 구별한다.
- 수평 힘도 T/m, 몸체 자세, 실제 gimbal 방향에 의존한다. 수평 ESO를 유지하되 같은 물리 힘 기준에서 보상하는 방향이 팀의 목적과 맞는다. CG·관성도 자세 동역학을 통해 수평 응답에 영향을 준다.
- GPS는 물리 모델의 파라미터가 아니다. 수평 ESO가 사용하는 현재 관측은 GNSS-aided fused velocity이며, GPS outer loop는 위치/경로 기준을 만든다. 센서 오차·heading 정렬·시간 불일치가 잔차에 섞일 수 있어 관측과 명령을 구분해야 한다.
- GPS 쪽 8° 제한 뒤에 ESO tilt를 더하는 현재 코드의 로컬 한 스텝 검사에서는 **16.1768° 최종 요청**이 가능했다. 실제 비행에서 그 값이 나왔다는 뜻은 아니다. 최종 합산 목표와 anti-windup 경계가 공유되지 않는 소프트웨어 문제다.
- TVC는 4입력으로 6자유도를 독립적으로 즉시 정할 수 없다. 같은 gimbal이 수평 힘과 회전 모멘트를 함께 만든다. 단순 hover 모델의 우반평면 영점 약 0.9 Hz는 **비행 식별값이 아니며**, 빠른 정적 역변환의 유효성을 보장하지 않는다.
- 실제 링각이 없다. 고장·backlash·부하 지연 또는 권한 부족을 관측기만으로 복구할 수 없다. 작은 clamp나 낮은 ESO gain 하나를 전체 해결책으로 취급하지 않는다.

느린 bias를 모델로 옮겨 ESO 출력만 작게 만드는 학습은 정상상태 보상 책임을 GPS 적분기로 넘길 수 있다. 모델 불확실도 보상이라는 목적을 유지하려면 학습된 부분과 남은 잔차를 **같은 map에서 합쳐 한 번만 보상**해야 한다. 현재 `lqr_eso_adaptive`는 bounded 잔차 계수 12개(bias 6, scale 6)를 갱신하며 질량·CG·관성행렬을 갱신하지 않는다. 일정 호버에서 비슷한 결과가 나와도 일반적인 동등성을 뜻하지 않는다. 질량과 추력 scale 같은 물리값도 독립 교정 없이 모두 따로 식별할 수 있는 것은 아니다.

상세 유도·소스·네 가지 정적 평형 대수 검사는 [설계 검토](../CONTROL_DEVELOPMENT.md#current-design-direction-retain-horizontal-eso-with-consistent-force-control), [비교 프로토콜](../CONTROLLER_EXPERIMENT.md#horizontal-eso-drift-fix-checks-2026-12-08)에 있다. 이 검사는 비행 개선 실적이 아니다. 기존 토론은 [참조 채팅](thread://01a244a1-5d9b-7392-bea4-9db19d8d3112?hostId=local)을 다시 읽어 대조했다.

적응과 ESO의 성능이 본질적으로 같아야 하는 것은 아니다. 일정 호버에서는 PI 적분·외란 보상이 비슷한 정상상태 오차를 만들 수 있지만, 예측·과도응답·노이즈·제약에서의 차이는 남는다. 현재 adaptive의 잔차 계수 갱신을 물리 모델 갱신이나 LQR gain 재설계와 동일시하지 않는다. ESO가 잔차를 보상해도 선형 모델·비용 가중치·지연·제약의 가정 아래 설계한 LQR의 실제 기체 최적성까지 자동 보장되는 것은 아니다.

## 7. 개선 순서와 검증 결과물

| 순서 | 개선 작업 | 완료 판단에 필요한 증거 |
|---|---|---|
| 1 | 명령 공백 원인 계측·제거 | 전체 콜백, debug/command publish, CSV flush, operator callback을 별도 계측. 최대 명령 갱신 간격과 stale-output 지속시간을 실제 기록 부하에서 확인. 평균 compute만으로 완료 처리하지 않음 |
| 2 | 공통 force/acceleration ESO 보상과 최종 제약 | 같은 nominal/좌표/단위로 잔차와 역변환 정의. angular·vertical·horizontal 결합과 actuator 한계를 반영. 최종 목표 제한·anti-windup·bias/authority 전환의 연속성 검사 |
| 3 | 현재 조립체 actuator/trim 측정 | 명령 PWM과 실제 링각을 함께 기록, 중립·양쪽 끝·부하/지연 확인. −10° 제한이 줄인 복원 여유와 모델 오차를 분리 |
| 4 | 이륙·ALT/GPS/LAND 전환 | 초기 위치·속도를 잇는 bounded reference와 bumpless transfer 검증. 바닥에서 큰 ALT 목표를 바로 주는 상황, 수동 override와 LAND 진입 상태를 별도 시험 |
| 5 | 기록 종료·보존 | rosbag 종료 완료/footer, CSV 종료 시각, 기록 장치/커널 오류와 전원 이력을 대조. 17개 불완전 bag의 정확한 생성 원인은 아직 미확정. 정상 종료·flush 정책을 검증 |
| 6 | 동일 조건 A/B 비행 시험 | 동일 gains/limits/reference/initial state/배터리 범위와 기록 부하. angular·vertical ESO를 고정한 horizontal-only FF ablation, PI/full ESO/LQR 비교. 비행 단위 반복과 순서 효과를 분리 |

`eso_channels: 2`는 horizontal만 끄는 스위치가 아니며 axial·vertical까지 빠진다. 진단용 ablation은 별도 수평 보상 스위치로 설계해야 한다. 현재 단계는 분석·수정 계획이며 이 세션에서 제어기 코드 수정·배포·새 비행은 하지 않았다.

## 8. 랩미팅 발표 흐름

### 발표할 가치가 큰 실제 비행 선정

아래 시각은 지상 녹화 식별자다. PI/ESO/LQR 이름만으로 서로 다른 설정·초기 조건을 동일 실험으로 묶지 않는다.

| 용도 | 비행 식별 / Controller | 보여줄 것 | Figure |
|---|---|---|---|
| 주 비교 | 11/29 16:13:52 PI+ESO + 16:39:50 LQR+ESO | 같은 4 m 사각형 88초. XY RMS 0.429/0.457 m와 링 명령 변화율 6.63/4.78 °/s. n=1, ESO 경로 안 125 ms 공백 표시 | 01·14 |
| 주 비교 | 11/29 16:46:40 PI + 16:48:31 PI+ESO + 16:39:50 LQR+ESO | 같은 0.6→1.0 m 입력의 추정 높이·climb·motor 응답. 1.0→1.5 m ESO에는 618 ms 공백이 있어 별도 취급 | 05·13·24 |
| baseline 경로 성능 | 11/29 15:50:20 PI + 16:10:31 PI | circle_2m RMS 0.296 m, figure_eight_2m 0.384 m. 실제 reference/XY 궤적. 서로 다른 경로라 제어기 비교는 아님 | 04 |
| 모델/보상 진단 | 12/4 17:28:25 PI+ESO | forward/right return, programmed ALT pulse, ESO–GPS 상쇄와 LAND 진입 전후. FF ON/OFF 인과 비교는 없음 | 04·06·15·16 |
| 같은 baseline의 조건부 변동 | 12/5 01:04:49·01:16:50·01:18:22·01:19:29 PI | 네 ARM와 동일 0.8 m ALT ON 사건. 초기 높이/기울기와 고도·자세 응답의 관계; 동일 조건 반복성 입증은 아님 | 17·23 |
| 실패 순서 진단 | 12/4 17:34:18 PI+ESO 추정 분류 | native 속도·PWM 포화·idle·45° tilt stop·DISARM. 마지막 ESO 내부 원인은 미기록 | 08·21 |
| 보조 운용 진단 | 11/29 16:17:49·16:19:12·16:19:53·16:20:56·16:22:15 LQR+ESO | 다섯 시도의 PX4 Hold 전환과 제어권 상실. 이를 LQR-law 불안정으로 세지 않는 근거 | 22 |

핵심 결과는 사각형 비교, 같은 고도 입력, ESO–GPS 상쇄의 세 묶음으로 구성하고 baseline 경로를 플랫폼의 실제 수행 예로 쓴다. 명령 공백과 추락 순서는 해석 범위를 규정하는 진단 결과다.

1. **자료·시험 정의:** 32기록→벤치 3·무추력 1 제외→28 유추력 시험/시도. 29 ARM의 native 연결, 72 시험 사건. Fig. 13·14 및 원본 커버리지.
2. **실측 컨트롤러 비교:** 같은 4 m 사각형의 command activity/XY tradeoff, 같은 고도 입력의 초기 상태와 runtime 조건. Fig. 01·14·23·24.
3. **새 진단 결과:** 다섯 LQR 시도의 Hold 전환, 마지막 추락의 native 순서, 상태가 계속 오는데 명령이 멈춘 구간. Fig. 21·22·24.
4. **연구 가설과 다음 검증:** ESO의 목적을 유지하면서 model/compensation map·제약·시간 실행을 일관되게 만드는 설계. 미측정 실제 링각과 독립 높이/XY를 명시.

이 구성은 성공률·최적 제어기·실제 위치 정밀도를 과장하지 않고도 발표할 수 있는 결과다.

## 9. 위 채팅 질문별 답

| 질문 | 답과 근거 |
|---|---|
| 최근 데이터 다 받았나 | 완료된 Pi 스냅샷 560파일 누락 0. 최근 29 ARM의 ULog 확보. 원래 소실된 Pi tail과 독립 물리 측정은 별개. §1 |
| 11/18 이후 시험을 나열할 수 있나 | 아래 컨트롤러별 전 기록 표, 72개 사건 CSV, 32기록 소스 커버리지 |
| 발표할 결과가 있나 | matched-test tradeoff, mode interruption, command gap, native crash sequence. §8 |
| 참조 채팅에서 controller에 관해 무엇을 토론했나 | battery LAND 도입/제거, ESO–GPS 상쇄, bias 학습, inner −10°와 보정 분리. 지금 증거와 과거 해석의 한계는 §4–6 |
| 실제 controller 비교 plot이 있나 | Fig. 01·13·14·18·23·24. 설정·입력·초기 상태와 표본수를 함께 표시 |
| 여러 figure를 만들었나 | PNG/SVG 24쌍. 아래 전체 목록 |
| 같은 controller의 반복성은 | 0.8 m PI 사건 등에서 조건부 변동을 제시. 같은 이름에도 설정·초기 상태가 달라 독립 동일 조건 재현성은 미입증. §2·5 |
| baseline에 ESO/LQR를 더해 개선됐나 | 4 m 시험 LQR 명령 활동 약 28% 감소, XY RMS 개선 없음. 고도는 일관된 우월성 없음. n=1과 초기 상태/공백 조건을 보존. §2 |
| 전체 구간보다 시험 중심이어야 하지 않나 | 72개 사건, 고정 3초, 사각형 변별 점수와 applied reference를 사용. 전체 ARM·PSD는 맥락 자료 |
| drift는 software fix가 필요한가 | 현재 model/compensation map·최종 제한·runtime 갱신 공백은 수정 대상. 실제 actuator 오차도 분리 필요. §3·6·7 |
| ESO 가정 무엇이 틀렸나 | nominal 입력 map 일치, 충분한 actuator 권한, 상태/시간 신뢰성, 결합 동역학의 유효성을 자동으로 가정할 수 없음. §6 |
| 모델 불확실도를 흡수하는 게 ESO 아닌가 | 맞는 목적. 총 동역학 잔차 보상이지 각 물리값의 개별 식별 또는 고장난 기구의 권한 복구는 아님. §6 |
| 왜 GPS가 ESO에 들어가나 | 수평 채널의 fused-velocity 관측과 위치 reference에 사용. angular ESO의 정의상 필수는 아님. §6 |
| 수평 ESO를 빼야 하나 | 목적상 유지할 수 있음. 일관된 힘 보상과 독립 ablation으로 검증하며 현재 채널 수 2는 horizontal-only OFF가 아님. §6·7 |
| Adaptive와 ESO가 본질적으로 같은가 | 둘 다 온라인 갱신을 할 수 있으나 대상이 다름. 현재 adaptive는 12개 잔차 계수, ESO는 남은 총외란. 물리 파라미터 갱신·실비행 동등성은 미입증 |
| 내 목적을 유지하는 해결법은 | 학습/잔차의 총 보상 보존, 공통 force map, coupled feasible allocation, 최종 제약과 bumpless transition. §6·7 |
| 기존에는 물리식이 없었나 | 있었다. 관측기의 gimballed-force nominal과 body-tilt 보상의 nominal을 일치시키는 것이 문제. §6 |
| 고치면 급발진·추락이 없어지나 | 보장 불가. PX4 제어권 전환·외부 DISARM·포화/실제 기구·이륙 reference·runtime가 별개 고장 경로. §3·4·7 |
| 데이터를 더 받아야 하나 | 이번 스냅샷의 미수신 파일은 없음. 실제 링각·독립 높이/XY·정확한 실행 source snapshot 등은 새 측정/계측이 필요. 같은 비행 반복만으로 자동 해결되지는 않음 |
| Pi 날짜가 틀려도 자동 수집하나 | `python3 tools/pi/fetch_flight_logs.py`는 내용 기반 선택, 변경 없는 검증 파일을 다시 해시/수신하지 않음. 벤치·미분류도 이유를 기록 |

## 10. 범위와 재현

원본 수집·CRC·스키마 해독은 데이터 신뢰성 확인이고 독립적인 물리 정확도 검증이 아니다. PNG/SVG는 기록된 상태·요청·출력을 그린다. PWM→실제 링각, 배터리 전력→실제 추력, estimator→ground truth를 동일시하지 않았다. 이번 분석에 연결된 동기화 영상·독립 측정이 없어 손 접촉·지상 접촉·바람·기계 바이어스를 전부 분리할 수 없다. dirty commit 표식은 실행한 전체 source hash가 아니다.

```sh
python3 tools/pi/fetch_flight_logs.py                # Pi 연결 시, 기본은 증분 수집
python3 tools/analysis/flight_reanalysis_20261209.py  # Mac, 오프라인 재분석
```

분석에는 NumPy, SciPy, Matplotlib, PyYAML, pyulog 및 `mcap-ros2-support`가 필요하다. MCAP 1.7.0 / ROS2 support 0.7.0으로 embedded schema를 해독했으며 [공식 방식](https://mcap.dev/docs/python/ros2_noenv_example)을 따랐다. 불완전 bag은 원본을 고치지 않고 완전한 메시지 prefix를 읽었다. 이전 16개 그림은 원본 소스/시험 점수를 재현하고 12/5 identity·회수 상태 캡션을 갱신한 뒤 이번 출력에 넣었다. 새 그림 17–24는 회수 자료를 사용한다.

기존 보고서 [12/08 비교](controller_flight_comparison_20261208.md)의 당시 ‘미수신/미분류’ 상태는 이 문서로 갱신한다. 이전 깊이 분석은 [11/28](flight_session_20261128.md), [12/4](flight_session_20261204.md), [U139](u139_hold_review_20261106.md)를 함께 보되 서로 다른 설정·시대를 합친 성능 평균은 만들지 않는다.

## 부록 A. 컨트롤러별 전 시험/시도

아래는 유추력 비교 대상으로 분류한 28기록이다. 시각은 지상 기록 표기이며 native 연결은 GNSS 시각으로 교차 확인했다. 요청 목록은 지상 accepted events의 요약이므로 같은 요청의 반복은 축약했다.

| Controller / gains | 지상 녹화 식별 시각 | 요청·시험 | 내부 CSV |
|---|---|---|---|
| `pi` / fast_plus | 11/28 19:28:19 | ALT 0.7 m; ALT→1.0 m; ALT→0.7 m; LAND | 연결됨 |
| `pi` / fast_plus | 11/28 19:38:28 | ALT 0.7 m; ALT→1.0 m; forward_2m | 연결됨 |
| `pi` / sim_tuned | 11/29 15:45:27 | 수동/기본 유지, 조작·중단 기록 | 연결됨 |
| `pi` / sim_tuned | 11/29 15:47:38 | ALT 0.7 m; ALT→1.2 m; square_2m; LAND | 연결됨 |
| `pi` / sim_tuned | 11/29 15:50:20 | ALT 1.0 m; ALT→1.3 m; ALT→1.5 m; circle_2m; LAND | 연결됨 |
| `pi` / sim_tuned | 11/29 16:10:31 | ALT 1.0 m; ALT→0.7 m; ALT→0.6 m; figure_eight_2m; LAND | 연결됨 |
| `pi` / sim_tuned | 11/29 16:46:40 | ALT 1.5 m; ALT→0.6 m; ALT→1.0 m; ALT→1.5 m | 연결됨 |
| `pi` / fast_plus | 12/04 17:08:51 | ALT 0.8 m; LAND | 연결됨 |
| `pi` / fast_plus | 12/04 17:11:10 | ALT 0.8 m | 연결됨 |
| `pi` / fast_plus | 12/04 17:11:48 | ALT 0.8 m; ALT 1.4 m | 연결됨 |
| `pi` / fast_plus | 12/05 01:04:49 | ALT 0.8 m | 연결됨 |
| `pi` / fast_plus | 12/05 01:16:50 | ALT 0.8 m; ALT→0.6 m; LAND | 연결됨 |
| `pi` / fast_plus | 12/05 01:18:22 | ALT 0.6 m; ALT→1.0 m; ALT 1.0 m; ALT→1.4 m; ALT→1.6 m; ALT→2.0 m | 연결됨 |
| `pi` / fast_plus | 12/05 01:19:29 | ALT 1.0 m; LAND | 연결됨 |
| `pi_eso` / sim_tuned | 11/29 16:13:52 | ALT 0.6 m; square_4m; LAND | 연결됨 |
| `pi_eso` / sim_tuned | 11/29 16:48:31 | ALT 0.6 m; ALT→1.0 m; ALT→1.5 m; ALT→0.6 m; LAND | 연결됨 |
| `pi_eso` / fast_plus | 12/03 18:43:13 | ALT 0.7 m; ALT→1.0 m; ALT→1.5 m; ALT→1.3 m; forward_2m; ALT→1.4 m | 연결됨 |
| `pi_eso` / fast_plus | 12/04 17:28:25 | ALT 0.8 m; forward_2m_ff; right_2m_ff; ALT→1.0 m; stop; ALT→1.2 m; ALT→1.4 m; alt_step; LAND | 연결됨 |
| `pi_eso` / fast_plus | 12/04 17:32:36 | ALT 0.8 m | 연결됨 |
| `pi_eso` / fast_plus | 12/04 17:33:24 | ALT 0.8 m | 연결됨 |
| `pi_eso` / fast_plus | 12/04 17:34:18 | ALT 1.0 m; ALT→1.2 m | 마지막 ARM 미기록; native/GS |
| `lqr_eso` / sim_tuned | 11/29 16:17:49 | 수동/기본 유지, 조작·중단 기록 | 연결됨 |
| `lqr_eso` / sim_tuned | 11/29 16:19:12 | 수동/기본 유지, 조작·중단 기록 | 연결됨 |
| `lqr_eso` / sim_tuned | 11/29 16:19:53 | 수동/기본 유지, 조작·중단 기록 | 연결됨 |
| `lqr_eso` / sim_tuned | 11/29 16:20:56 | 수동/기본 유지, 조작·중단 기록 | 연결됨 |
| `lqr_eso` / sim_tuned | 11/29 16:22:15 | ALT 0.6 m | 연결됨 |
| `lqr_eso` / sim_tuned | 11/29 16:35:52 | ALT 0.6 m; forward_2m; LAND | 연결됨 |
| `lqr_eso` / sim_tuned | 11/29 16:39:50 | ALT 0.6 m; ALT→1.0 m; square_4m; ALT→1.5 m; LAND | 연결됨 |

제외 기록: 12/4 17:02:13·17:03:48·17:05:30 모터 비활성 벤치, 11/29 15:52:51 무추력 ARM. 원시 기록과 제외 사유는 32기록 census에 남겼다.

## 부록 B. 모든 그림

Fig. 13·14·18·23·24는 시험 입력/관측 창을 중심으로 읽는다. 전체 ARM와 PSD는 조건 차이를 보여 주는 맥락 자료다.

| Figure | 원본 PNG / SVG |
|---|---|
| fig01_square4m_controllers | [PNG](../../out/flight_reanalysis_20261209/figures/fig01_square4m_controllers.png) · [SVG](../../out/flight_reanalysis_20261209/figures/fig01_square4m_controllers.svg) |
| fig02_controller_spectra | [PNG](../../out/flight_reanalysis_20261209/figures/fig02_controller_spectra.png) · [SVG](../../out/flight_reanalysis_20261209/figures/fig02_controller_spectra.svg) |
| fig03_pi_vs_eso_hover | [PNG](../../out/flight_reanalysis_20261209/figures/fig03_pi_vs_eso_hover.png) · [SVG](../../out/flight_reanalysis_20261209/figures/fig03_pi_vs_eso_hover.svg) |
| fig04_actual_flight_paths | [PNG](../../out/flight_reanalysis_20261209/figures/fig04_actual_flight_paths.png) · [SVG](../../out/flight_reanalysis_20261209/figures/fig04_actual_flight_paths.svg) |
| fig05_altitude_response_and_reference | [PNG](../../out/flight_reanalysis_20261209/figures/fig05_altitude_response_and_reference.png) · [SVG](../../out/flight_reanalysis_20261209/figures/fig05_altitude_response_and_reference.svg) |
| fig06_eso_position_conflict | [PNG](../../out/flight_reanalysis_20261209/figures/fig06_eso_position_conflict.png) · [SVG](../../out/flight_reanalysis_20261209/figures/fig06_eso_position_conflict.svg) |
| fig07_trim_and_model_residual | [PNG](../../out/flight_reanalysis_20261209/figures/fig07_trim_and_model_residual.png) · [SVG](../../out/flight_reanalysis_20261209/figures/fig07_trim_and_model_residual.svg) |
| fig08_dec04_crash | [PNG](../../out/flight_reanalysis_20261209/figures/fig08_dec04_crash.png) · [SVG](../../out/flight_reanalysis_20261209/figures/fig08_dec04_crash.svg) |
| fig09_latest_ground_records | [PNG](../../out/flight_reanalysis_20261209/figures/fig09_latest_ground_records.png) · [SVG](../../out/flight_reanalysis_20261209/figures/fig09_latest_ground_records.svg) |
| fig10_all_eligible_flight_intervals | [PNG](../../out/flight_reanalysis_20261209/figures/fig10_all_eligible_flight_intervals.png) · [SVG](../../out/flight_reanalysis_20261209/figures/fig10_all_eligible_flight_intervals.svg) |
| fig11_within_controller_step_responses | [PNG](../../out/flight_reanalysis_20261209/figures/fig11_within_controller_step_responses.png) · [SVG](../../out/flight_reanalysis_20261209/figures/fig11_within_controller_step_responses.svg) |
| fig12_landing_consistency | [PNG](../../out/flight_reanalysis_20261209/figures/fig12_landing_consistency.png) · [SVG](../../out/flight_reanalysis_20261209/figures/fig12_landing_consistency.svg) |
| fig13_matched_height_tests | [PNG](../../out/flight_reanalysis_20261209/figures/fig13_matched_height_tests.png) · [SVG](../../out/flight_reanalysis_20261209/figures/fig13_matched_height_tests.svg) |
| fig14_square_leg_tests | [PNG](../../out/flight_reanalysis_20261209/figures/fig14_square_leg_tests.png) · [SVG](../../out/flight_reanalysis_20261209/figures/fig14_square_leg_tests.svg) |
| fig15_land_fixed_3s | [PNG](../../out/flight_reanalysis_20261209/figures/fig15_land_fixed_3s.png) · [SVG](../../out/flight_reanalysis_20261209/figures/fig15_land_fixed_3s.svg) |
| fig16_programmed_alt_step | [PNG](../../out/flight_reanalysis_20261209/figures/fig16_programmed_alt_step.png) · [SVG](../../out/flight_reanalysis_20261209/figures/fig16_programmed_alt_step.svg) |
| fig17_dec05_pi_four_flights | [PNG](../../out/flight_reanalysis_20261209/figures/fig17_dec05_pi_four_flights.png) · [SVG](../../out/flight_reanalysis_20261209/figures/fig17_dec05_pi_four_flights.svg) |
| fig18_land_fixed_horizon_all | [PNG](../../out/flight_reanalysis_20261209/figures/fig18_land_fixed_horizon_all.png) · [SVG](../../out/flight_reanalysis_20261209/figures/fig18_land_fixed_horizon_all.svg) |
| fig19_height_test_initial_states | [PNG](../../out/flight_reanalysis_20261209/figures/fig19_height_test_initial_states.png) · [SVG](../../out/flight_reanalysis_20261209/figures/fig19_height_test_initial_states.svg) |
| fig20_timing_all_recent | [PNG](../../out/flight_reanalysis_20261209/figures/fig20_timing_all_recent.png) · [SVG](../../out/flight_reanalysis_20261209/figures/fig20_timing_all_recent.svg) |
| fig21_dec04_crash_native | [PNG](../../out/flight_reanalysis_20261209/figures/fig21_dec04_crash_native.png) · [SVG](../../out/flight_reanalysis_20261209/figures/fig21_dec04_crash_native.svg) |
| fig22_lqr_five_interrupted_attempts | [PNG](../../out/flight_reanalysis_20261209/figures/fig22_lqr_five_interrupted_attempts.png) · [SVG](../../out/flight_reanalysis_20261209/figures/fig22_lqr_five_interrupted_attempts.svg) |
| fig23_pi_same_08m_command | [PNG](../../out/flight_reanalysis_20261209/figures/fig23_pi_same_08m_command.png) · [SVG](../../out/flight_reanalysis_20261209/figures/fig23_pi_same_08m_command.svg) |
| fig24_command_gaps_and_recovered_step | [PNG](../../out/flight_reanalysis_20261209/figures/fig24_command_gaps_and_recovered_step.png) · [SVG](../../out/flight_reanalysis_20261209/figures/fig24_command_gaps_and_recovered_step.svg) |
