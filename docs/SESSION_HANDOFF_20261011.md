# 2026-10-11 세션 인계 — 조종기 기울기 응답 시험부터 재개

> **2026-10-15 보관 주석:** 이 문서는 R2–R11 이전의 인계 기록입니다. 최신 상태는 [bringup_log](bringup_log.md#current-state), 성공 비행 구간·영상·마지막 배터리 이벤트와 누락 데이터는 [연구 아카이브](vehicle/research_archive_20261011.md)를 보세요. 아래 재개 지시문을 현재 시험 계획으로 사용하지 마세요.


**2026-10-11 02:00 추가.** 아래 §3의 코드 작업(낮은 추력에서 조종기 기울기 입력 허용)은 완료·배포했고, 후보 게인도 실행 인자로 고를 수 있다. 배터리는 재충전했다. 이후 상태와 변경 내용은 [bringup_log의 해당 기록](bringup_log.md#2026-10-11-0121-to-0200-records-audit-stick-input-and-candidate-gains-deployed), 시험 순서 R0–R4는 [FLIGHT_TEST](FLIGHT_TEST.md#restrained-rc-target-response)를 따른다. 아래 본문은 01:21 시점의 기록이며, `session.json`은 00:42까지만 갱신됐고 `handoff_pwm_final.txt`에는 출력값이 들어 있지 않다.

이 문서는 10-10 23:49 KST에 시작한 실험을 다른 대화에서 이어가기 위한 작업 지시서다. 종료 시점의 실제 상태는 [bringup_log의 Current state](bringup_log.md#current-state), 결과의 근거는 [방향·지연 보고서 §9–12](vehicle/frame_and_delay_validation.md#9-2026-10-11-새-배치의-센서서보-방향-실측), 시험 절차는 [FLIGHT_TEST](FLIGHT_TEST.md)가 소유한다. 아래 명령을 한꺼번에 실행하는 자동 아밍 스크립트가 아니다.

## 새 대화에 붙여 넣을 지시문

```text
C:\Users\tae06\CODE\tvc-testbed에서 이전 TVC 실험을 이어가 줘.
AGENTS.md → docs/bringup_log.md → docs/SESSION_HANDOFF_20261011.md를 먼저 읽고,
CONTROL_DEVELOPMENT.md와 FLIGHT_TEST.md의 해당 절차를 확인해.

내가 선택한 다음 시험은 실에 매달린 기체에 낮은 추력을 주면서,
조종기로 작은 기울기 명령을 줬다가 중립으로 돌리는 자세 응답 시험이야.
그 다음 같은 입력으로 게인을 비교하고, 실제 기록으로 모델·제어 개선안을 검증하려고 해.
조종기 목표 변경과 외력에 대한 복원 시험을 구별해서 설명해 줘.

중요: 현재 코드에서는 50% 추력일 때 hold_integrators와 묶인 조건 때문에
조종기의 기울기 목표가 0으로 고정된다. 먼저 이 문제를 재현하고,
시험용 기울기 입력 허용과 적분기 허용을 분리해서 검증해.
이 조건을 넘기려고 추력을 90% 이상으로 올리거나 적분기 임계값을 낮추지 마.

이미 확인한 센서 큰 방향·두 링의 +/- 방향·기존 서보 응답 측정은 문서와 데이터를 재사용해.
임시 +/-2도 링 제한은 해제됐고 원래 보정 범위로 복원됐어.
기계/PWM 끝점 제한을 없애라는 뜻은 아니야.
프로펠러는 마지막 확인 때 장착돼 있었고, 제어 실행은 종료·아밍 해제 상태야.
실제 상태를 새로 읽고 현장 상태와 이번 추력 시험 진행 의사를 한 번에 확인해.
답을 기다리는 동안 코드 검증·분석·실행 준비를 진행해.
필요한 순간에 짧게 질문하고, 테스트마다 시작·종료와 결과를 알려줘.
기록을 계속 업데이트하고, 새 게인이 이미 검증됐다고 말하지 마.
커밋·푸시는 하지 마.
```

## 1. 마지막에 무엇까지 했나

- 센서 수평 보정 완료. 새 배치의 큰 방향과 두 링의 양/음 명령 방향을 실물 관찰로 확인했다. 두 서보 환산 기울기의 부호를 수정해 배포했다.
- 프로펠러 없는 손 기울임 기록을 기존 PID·필터·배분기로 재생했다. 몸체 움직임이 작아진 구간에서는 반대 방향 명령이 나왔다. 돌아오는 중에는 속도를 줄이려고 같은 방향 명령이 나올 수 있다. 실제 링 각도를 측정하지 않아 서보가 즉시 따라갔다고는 말할 수 없다.
- 프로펠러 장착 후 두 모터 1200 us, 4초, disarmed 시험을 완료했다. 팀은 두 모터의 정상 정지, 빠른 비틀림·줄 당김 없음을 확인했다.
- 이어서 팀의 명시적 요청으로 기존 천장 줄에 매달린 상태의 짧은 armed 추력 자세 제어를 한 번 완료했다. 최대 몸체 기울기 1.19도, 임시 ±2도 링 제한에 걸린 표본 없음. 외란이나 조종기 목표를 넣은 시험은 아니었다.
- 원래 링 범위로 복원한 다음 실행은 **한 번도 아밍하지 않고 종료**했다. 조종기 자극 시험과 게인 변경은 아직 하지 않았다.

2026-10-11 01:21 KST 읽기 결과: disarmed, 모터 1000/1000 us, 링 1524/1525 us. `vehicle.launch.py`, bridge, controller, bench command는 모두 종료했다. DDS agent와 sleeping helper, GUI용 telemetry는 남아 있다. Pi는 종료하지 않았으며 전원이 켜져 있다. 전원을 제거할 예정이면 AGENTS의 정상 종료 절차를 따른다.

## 2. 현재 설정에서 기억할 것

| 항목 | 재개 기준 |
|---|---|
| 실제 배치 | 옛 호버 뒤 물리적으로 변경. Pixhawk/GPS 화살표는 2·3번 다리 사이 |
| 몸체 축 | +x: 2·3번 사이, +y: 그림 오른쪽, +z: 위. 프로젝트 mount 0도 |
| 아래쪽 모터 이동 | 내측 +: 1번 다리, 내측 −: 2·3번 사이. 외측 +: 그림 오른쪽/3번 쪽, 외측 −: 왼쪽/2번 쪽 |
| 복원된 링 범위 | 내측 −6.98…+6.46도, 외측 −6.86…+6.77도. 각도 크기/끝점은 옛 환산값이며 이번에 실제 각도를 재측정하지 않음 |
| 서보 환산 | inner −0.037375 deg/us, neutral 1524.1 us; outer −0.059912 deg/us, neutral 1525.3 us |
| PWM 제한 | inner 1352…1710 us, outer 1413…1639 us. 유지 |
| 기준 제어 | 각도 P 1.6 / 속도 P 4.0 / 속도 I 4.8, 옆 방향 필터 3.5 Hz, 추력축 회전 필터 5 Hz |
| 무게중심 보정 | 파일 기반 선행 보정과 level-thrust 기울기 목표는 꺼짐. 잔여 2×2 모멘트 행렬은 단위행렬 |
| 개선 후보 | `control/experimental.py`는 비교용. 실제 launch는 기존 제어기 사용. 강한 게인·노치·맞춤 행렬을 채택하지 않음 |
| 직전 추력 실행 | `vertical:=fraction thrust_fraction:=0.5 motor_limit:=0.45 hold_s:=5.0`. 추력은 모델 요청값이며 측정값 아님 |
| 적분기 | 0.5 추력에서 정지. 이 시험으로 이륙 시 무게중심 오차 제거 능력을 검증할 수 없음 |
| 실 | 천장→상부 중앙 고정 배터리 홀더/프레임 1줄, 발 높이 20 cm 미만, 다리의 느슨한 보조 줄 3개. 주 줄 길이 미측정 |

복원된 `vehicle.yaml` SHA-256:
`49751b48c4feef9ef18292ae851bfaf207effaf1c1be704efb0326168e043290`.
직전 배터리는 약 11.49 V였다. Pi `throttled=0x50000`은 기록된 과거 저전압/제한 비트이며 측정 시 활성 비트는 없었다. 전원 문제가 해결됐다는 뜻은 아니다. 상태와 전압을 다시 읽는다.

## 3. 다음 세션의 첫 코드 작업 — 조종기 입력이 막히는 조건

[control/flight.py](../src/tvc_control/tvc_control/control/flight.py)의 `FlightController.step`:

```python
airborne = not seq.hold_integrators
target = self.pilot_lean * clamp(stick, -1.0, 1.0) if airborne else 0.0
```

[sequence.py](../src/tvc_control/tvc_control/control/sequence.py)는 요청 추력이 무게의 0.9보다 작으면 적분기를 멈춘다. 그러므로 0.5 추력 매달림에서는 조종기 목표도 0이다. 정지 상태를 넣고 forward=0.2로 10초 계산한 로컬 재현 결과:

| 요청 추력 비율 | 적분 정지 | 기울기 목표 |
|---|---|---|
| 0.5 | true | 0도 |
| 0.95 | false | 1도 |

원본: `logs/bench/20261010_reframe/pilot_gate_reproduction.json`. 두 번째 줄은 소프트웨어 대조 계산이며 하드웨어 시험 제안이 아니다. 이 문제는 발견·재현만 했고 코드는 아직 수정하지 않았다.

수정할 때는 낮은 추력의 명시적 시험 모드에서 조종기 기울기를 허용하는 조건을 적분기 조건과 분리한다. 기본 비행·바닥 구간의 동작은 유지하고, idle/spool/disarm/stop에서 입력과 내부 상태가 초기화되는지 검사한다. 적분기 임계값을 낮추는 편법은 지지 줄의 힘까지 적분하므로 피한다. 새 옵션의 이름·구현은 아직 정해지지 않았다.

검증 순서:

1. `tests/test_control.py` 중심으로 낮은 추력에서 양/음 입력, 중립 복귀, 적분 정지 유지, 비활성 단계 초기화를 확인한다. 수정 전 실패/후 통과가 분명한 검사를 만든다.
2. 실제 사용 설정으로 계산해 목표 각도·링 요청·적분 상태를 확인한다. 새 파라미터 전달과 기본값도 검사한다.
3. 필요한 전체 Python 검사 및 차량 프로그램 변경에 따른 PX4 SITL을 실행한다. SITL은 domain 28과 localhost 격리를 유지하며 실물 domain 0에 연결하지 않는다.
4. 배포 전 Pi 원본을 보관하고 바뀐 파일·설정의 해시를 확인한다. 프로펠러가 장착된 상태에서 단독 서보 시험을 추가하지 않는다.

## 4. 조종기 시험 진행안

[FLIGHT_TEST의 조종기 응답 절차](FLIGHT_TEST.md#restrained-rc-target-response)에서 계획·시작 조건을 확인한다. 위 입력 조건을 고치기 전에는 실행하지 않는다.

- 먼저 추력 없이 RC 입력만 읽어 오른쪽 스틱의 앞/뒤·좌/우와 실제 `stick_forward/right`가 맞는지 확인한다. 스로틀 최저점과 읽힌 값이 안 맞았던 문제는 남아 있다. `fraction`은 스로틀로 추력을 정하지 않는다.
- 직전 0.5 추력·0.45 모터 제한·기존 게인/필터를 기준으로 한다. 임시 작은 링 제한은 재도입하지 않되 보정된 기계/PWM 범위는 유지한다.
- 첫 입력은 한 축만, 목표 약 1도에서 2초 유지 후 중립으로 되돌려 회복을 기록하는 안이다. 전체 스틱의 20%는 코드상 약 1도지만 실제 입력 열과 목표를 확인해야 한다. 입력 평활화 시간상수는 0.15초다.
- 반복 구간이 ramp-down과 겹치지 않도록 hold 시간을 먼저 정한다. 예: 첫 단일 펄스는 20초 hold 안에서 실행하고, 분석 뒤 반대 방향·다른 축으로 진행한다. 정확한 순서와 사람이 멈출 기준은 실행 직전 run card에 적는다.
- 프로펠러가 도는 동안 손으로 기체를 밀지 않는다. 사용자가 선택한 것은 **목표 기울기 추종 시험**이며, 외부 힘을 가한 뒤 복원하는 시험과 구별한다.
- 목표/실제 두 방향 기울기, 세 방향 각속도, 양쪽 링 요청, 모터 요청과 가능한 실제 출력, 전압/전류, 포화, 시각/상태 지연을 함께 기록한다. 실제 링 각도는 아직 측정할 수 없으므로 지연은 전체 응답 지연으로 부른다.
- 게인 비교는 동일 입력·추력·줄 조건으로 기준→후보→기준을 반복한다. 모델을 맞춘 기록과 평가할 기록을 나눈다. 단순히 조용하다는 이유로 게인을 올리지 않는다.

## 5. 연결과 읽기 전용 시작 명령

작업 경로는 `C:\Users\tae06\CODE\tvc-testbed`, SSH는 `ugrp3-wifi`다. 아래 helper 이름은 마지막 세션 값이므로 실행 여부부터 확인한다. 명령을 위해 새 Compose 컨테이너를 반복해서 만들지 않는다.

```powershell
# 먼저 컨테이너와 실제 프로세스 확인. 출력에 다른 실행이 있으면 그 명령을 식별한다.
$script = @'
date -Is
docker ps --no-trunc --format '{{.Names}} {{.Command}}'
ps -eo pid,args | grep -E 'vehicle.launch.py|px4_bridge_node|controller_node|bench_command' | grep -v grep || true
vcgencmd get_throttled
vcgencmd pmic_read_adc EXT5V_V
'@
$script | ssh -o BatchMode=yes -o ConnectTimeout=8 ugrp3-wifi "tr -d '\r' | bash"

# 위에서 tvc-bench-20261010이 살아 있음을 확인한 경우만 사용.
$script = @'
docker exec tvc-bench-20261010 bash -c 'source install/setup.bash; ros2 run tvc_control px4_status'
'@
$script | ssh -o BatchMode=yes ugrp3-wifi "tr -d '\r' | bash"
```

아밍/액추에이터 명령은 이 인계 문서에 자동 실행 블록으로 넣지 않았다. 새 세션에서는 AGENTS rule 4의 현장 상태·추력 시험 확인을 한 번에 받는다. 이전에 사용자가 실 매달기 추력 시험을 명시적으로 원했다는 사실은 유지하되, 과거 상태 확인을 현재 현장 확인으로 대신하지 않는다. 기존 검사를 이유 없이 처음부터 반복하지 않는다.

GUI는 `http://localhost:8770`, 마지막 Windows PID 58608이었다. Pi-only로 실행되어 COM4를 점유하지 않는다. 이미 살아 있으면 재사용한다. 필요할 때 시작 명령:

```powershell
python -m ground_station --pi ugrp3-wifi --container tvc-bench-20261010 --no-browser
```

QGC와 GUI의 radio 입력이 COM4를 점유하지 않을 때 읽기 전용 PWM 확인:

```powershell
python tools/px4/px4_mavlink.py COM4 57600 "sh:pwm_out status"
```

## 6. 기록 위치와 해석 주의

- 닫힌 최종 CSV·rosbag·설정·run.txt: `logs/pi/<run>/` (2026-10-15 최종본 통합; 정리 전 위치는 cleanup ledger에 기록). 그 아래 실행 폴더 이름과 결과는 [보고서 §11](vehicle/frame_and_delay_validation.md#11-같은-세션의-프로펠러-장착-추력-시험)에 있다. Pi 원본도 보존했다.
- 묶음 `logs/bench/20261010_reframe/20261011_handoff_records.tar.gz`, 파일 해시 `handoff_records_manifest.json`. 이전 `logs/pi/<run>/` 일부는 실행 중 복사본과 내용이 달라 최종본을 별도 경로에 보관했다. 오래된 부분 복사본으로 분석하지 않는다.
- 전체 세션 인덱스: `logs/bench/20261010_reframe/session.json`. 원본 배포 archive/manifest, PX4 수평 보정, 개별 서보 ACK도 같은 폴더에 있다.
- 방향 그림 `out/direction_audit/direction_check.png`, 재생 `replay.csv`, 수치 `summary.json`; 사용한 분석은 같은 bench 폴더의 `direction_quick_audit.py`. 초기 그림/일부 요약은 별도 도구 호출로 만들었으므로 이 스크립트 하나가 모든 출력 파일을 재생성한다고 주장하지 않는다.
- 과거 서보 시험은 `C:\Users\tae06\CODE\tvc-data\gimbal`, 과거 호버 모델 비교는 `tools/analysis/hover_*.py`와 `out/hover_compare/`. 기존 측정을 재사용한다.
- 낮은 추력의 매달림은 줄의 복원력과 정지된 적분기가 포함된 상태다. 새 기체의 자유 비행 모델이나 무게중심 오차 허용 범위를 검증한 것으로 쓰지 않는다.
- 4.43도 개선 예측은 옛 호버에 맞춘 특정 결합 모델의 결과다. 긴 지연의 대안 모델에서는 실패했으며, 새 기체의 검증된 성능이 아니다.
- 요청한 킬 시험 전에 정상 시퀀스가 종료된 기록은 킬 통과가 아니다. 잘못된 부호를 감추거나 시험 실패를 삭제하지 않는다.
- 큰 미커밋 변경 트리가 있다. 최신 세션에서 커밋/푸시하지 않았다. 삭제·정리·일괄 되돌리기를 하지 않는다.

이 인계 작업 자체는 기록 복사·읽기 전용 검사·대기 실행 종료·문서 작성만 수행했다. 제어 코드 수정, 새 아밍, 새 추력 시험은 하지 않았다.
