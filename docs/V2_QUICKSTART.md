# D2-V2 — Pi 실행

V2는 실차 개발 중인 후보다. 25초/3랩 완주 보장 없음. 현재 실제 명령은 사용자가 실행한다.
기존 D1/V6 폴더를 덮어쓰지 않고 새 폴더에서 실행한다. 원본 측정 JSON은 수정하지 않는다.

## 첫 실차 로그 반영

- 추정 유효성과 실제 벽 재관측으로 탈출 전환을 검사한다. 추정 실패를 코너 완료로 선언하지 않는다.
- 초기 후보 템플릿을 사전에 생성하고 한 제어 스텝당 최신 관측 하나만 갱신한다.
- 새 좌측 개방 관측에서 제한적으로 재추정하고, 안전한 전방/외측 실측이 있을 때만 짧게 선제 조향한다. 기존 정지 명령은 무시하지 않는다.
- 기존 D2의 코너 내측 벽 접근 완화 조향을 V2 fallback에 적용한다. 기존 속도/안전/시간 초과 게이트는 유지한다.
- 실차 경로 개선은 재시험이 필요하다. 관측 로그 재생은 폐루프 주행이나 충돌 검증이 아니다.

## V2.2 FAST 속도 보조

- 기존 FAST/MAX 명령에서만 활성화한다. FIRST의 기존 명령, S자 제어, 조향 및 안전 정지 조건은 유지한다.
- 일반 좌회전의 기존 저속 명령은 실제 front/inner/outer echo, 독립 관측, D2 곡률·외측 여유, 기존 front 예산이 모두 허용할 때만 최대 50%까지 보조한다. TIMEOUT은 가속 근거가 아니다. 명시적 접근 감속, preview, recovery, near-wall, stop은 변경하지 않는다.
- 기존 straight_boost에 한해 실제 양측/전방 여유와 작은 조향을 확인하면 V2 slew 100%p/s를 125%p/s로 올린다. 기존 150%p/s 상한 이내이며 straight cap과 동적 정지 예산은 변경하지 않는다.
- `speed_assist_reason`, `speed_assist_target_pct`, `speed_assist_veto`, `straight_accel_pct_s`로 작동/거부 조건을 기록한다. 고정 관측 재생은 실제 가속 및 랩타임 검증이 아니다. 이전 FAST 완주 버전 `backup/v21-fast-3lap`을 유지한다.

## 프로파일

| CLI profile | Entry | Straight | Corner | 단계 |
|---|---:|---:|---:|---|
| V2-FIRST |30|60|50|첫 실차 목표|
| V2-FAST |50|80|60|FIRST 3랩 완료 로그 확인 후|
| V2-MAX |50|100|80|FAST 3랩 완료 로그 확인 후|
| V2-DEBUG |30|30|30|실패 원인 분리|

cap은 실제 속도/항상 유지하는 PWM이 아니다. 80/100% 속도 및 고속 coast는 추정값이다.
FIRST 이상에는 --accept-estimated가 필요하다. 모든 프로파일에서 genuine input/측정 설정/steering mapping/
preflight 계산32ms/동적 front stopping reserve/실행50ms/150ms watchdog이 작동한다.
실측되지 않은 제동 성능이 보장된다고 표시하지 않는다. 안전 veto를 profile로 끌 수 없다.

## 배포와 기존 코드 보존

Mac에서 배포 tar를 Pi로 복사한다(PI_HOST는 실제 접속 주소로 설정).

```sh
PI_HOST='meca18@실제_Pi_IP'
scp artifacts/v2/me203-v2.tar.gz "$PI_HOST:~/me203-v2.tar.gz"
```

Pi에서 새 폴더에만 해제한다. `me203-v2`가 이미 있으면 다른 이름으로 보존한 뒤 해제한다.

```sh
cd "$HOME"
tar -xzf me203-v2.tar.gz
cd "$HOME/me203-v2"
python3 scripts/verify_v2_bundle.py
python3 scripts/preserve_pi_trial.py "$HOME/Desktop/me203-adaptive-racing" "$HOME/me203-safe-frozen"
python3 scripts/preserve_pi_trial.py "$HOME/me203-safe-frozen" --verify
```

이미 `me203-safe-frozen`이 있으면 보존 도구는 거절한다. 검증된 기존 사본을 유지하고 새로 만들 필요 없다.
도구는 dirty/untracked 코드·설정을 복사하고 해시 검사한다. Git SHA만으로 과거 dirty V6를 복원한 게 아니다.

이하 `MEAS`는 **Pi에서 실제 사용 중인 최신 측정 파일**이다. 패키지 기본 config는 미완성일 수 있다.

```sh
MEAS="$HOME/Desktop/me203-adaptive-racing/config/field_measurements.json"
OPENBLAS_NUM_THREADS=1 python3 -m racing.field.v2_trial \
  --profile V2-FIRST --measurements "$MEAS" --preflight
```

preflight는 motor=False/camera=False로 센서만 열고 실제 servo 출력은 하지 않는다.
조향 mapping 왕복/현 하드웨어 상수 일치, 실제 echo와 timestamp, 출발 pair, front reserve,
M3 inference 실제 실행 시간을 검사한다. PC 성공을 Pi 통과로 대신하지 않는다.
실패하면 출력이 열리지 않는다. 센서 검사 실패 시 모터 OFF 상태에서 최대 3회, 새 관측으로 전체 검사를 다시 수행한다. 마지막 상태·거리·age와 실패 이유를 출력하며, 지속 실패는 차단한다. clock/mapping/계산시간 실패는 즉시 차단한다. 배선/측정파일/servo 상수/계산시간을 먼저 해결한다.

## 첫 실차: 전체 레이싱 출발 위치

출발 위치는 기존 D1과 같다. 코너 번호/pose/heading/path 입력은 없다.

```sh
OPENBLAS_NUM_THREADS=1 python3 -m racing.field.v2_trial \
  --profile V2-FIRST --drive --accept-estimated --measurements "$MEAS" \
  --seconds 120 --label V2-FIRST-01
```

시작 전에 motor-off preflight가 다시 실행된다. GO 입력은 출발 전에 한 번이다.
차량이 움직인 뒤 외부 입력 없이 진입→직선→코너→다음 구간으로 진행한다.

실패 분리용:

```sh
OPENBLAS_NUM_THREADS=1 python3 -m racing.field.v2_trial \
  --profile V2-DEBUG --drive --measurements "$MEAS" --seconds 120 --label V2-DEBUG-01
```

DEBUG 반복은 필수가 아니다. FIRST가 정상 완주하면 다음 단계로 간다.

## FIRST 완료 후 FAST, FAST 완료 후 MAX

종료 메시지의 LOG 경로를 사용한다. 다음 명령은 사용자가 실제 3랩을 확인한 경우에만 실행한다.
완료 확인은 사용자 보고이며 자동 lap detector나 영상 검증으로 표시하지 않는다.
안전 terminal로 종료한 로그는 완료 확인 대상으로 허용하지 않는다.

```sh
FIRST_RUN='logs/field/실제_FIRST_로그_폴더'
python3 -m racing.field.v2_trial --record-completion "$FIRST_RUN" --laps 3
OPENBLAS_NUM_THREADS=1 python3 -m racing.field.v2_trial \
  --profile V2-FAST --drive --accept-estimated --measurements "$MEAS" \
  --evidence "$FIRST_RUN" --seconds 120 --label V2-FAST-01
```

```sh
FAST_RUN='logs/field/실제_FAST_로그_폴더'
python3 -m racing.field.v2_trial --record-completion "$FAST_RUN" --laps 3
OPENBLAS_NUM_THREADS=1 python3 -m racing.field.v2_trial \
  --profile V2-MAX --drive --accept-estimated --measurements "$MEAS" \
  --evidence "$FAST_RUN" --seconds 120 --label V2-MAX-01
```

측정 JSON이 달라지면 기존 evidence를 재사용할 수 없다. CLI로 `--entry`, `--straight`, `--corner`를
각각 조절할 수 있지만 FIRST 상한을 초과하면 이전 단계 완료 evidence 검사는 그대로 적용된다.
예: FIRST 명령에 `--straight 55 --corner 45`를 추가하면 해당 두 cap만 변경한다.

## 라인·신호등 자동 연동

```sh
OPENBLAS_NUM_THREADS=1 python3 -m racing.field.v2_trial \
  --from-line --profile V2-FIRST --drive --accept-estimated \
  --measurements "$MEAS" --seconds 120 --label V2-FULL-01
```

기존 팀원 `line_tracing_low_mount.main(on_green=...)`을 그대로 호출한다. 라인 카메라는 기존 코드가
종료하고, 모터0 뒤 같은 Car 객체를 V2에 넘긴다. Racing camera는 열지 않는다. 녹색 뒤 GO를 다시 묻지 않는다.
초기 preflight는 line 시작 위치에 레이싱 벽이 있다고 가정하지 않고 센서 stream/설정/계산을 확인한다.
레이싱 출발 pair는 녹색 후 기존 EntrySync가 모터0 상태에서 확인한다.
소프트웨어 callback 및 자원 소유권 테스트는 통과했지만 Pi에서 line→V2 전체 전환은 아직 미실행이다.
패키지의 팀원 line/traffic 버전이 현재 Pi의 성공 버전과 같은지 확인해야 한다. 알고리즘은 수정하지 않았다.

## 로그 압축·전송

```sh
RUN='logs/field/실제_실패_로그_폴더'
tar -czf "$HOME/v2-latest.tar.gz" "$RUN"
```

Mac에서:

```sh
scp "$PI_HOST:~/v2-latest.tar.gz" ./v2-latest.tar.gz
```

control.csv/detail: corner cue, pose/confidence/support, local 여부, target/mapped steering,
target/applied PWM, fallback/safety reason, compute_ms. 측정되지 않은 실제 wheel angle로 표시하지 않는다.
actuator/command/ultrasonic/events/config/summary는 D1 recorder 재사용이다.
실패 시 전체 tar와 관찰 위치/벽 접근 방향만 전달하면 된다. 코너별 초기 pose 측정은 요구하지 않는다.

## 즉시 SAFE 복귀 / 평가 3회

SAFE는 **실제로 성공했던 보존 폴더와 명령**이다. 아래 V6 명령은 과거 로그의 예시이며,
보존한 성공 폴더의 당시 설정이 우선이다. V2가 V6 완주 코드를 정확히 복원했다고 주장하지 않는다.

```sh
cd "$HOME/me203-safe-frozen"
OPENBLAS_NUM_THREADS=1 python3 -m racing.field.angled_pace \
  --drive --fast --early-turn --straight 80 --corner 50 \
  --accept-estimated --battery 11.9 --seconds 120 --label SAFE-V6
```

평가용 선택: SAFE=실제 성공 폴더, RACE=실차 완주한 V2-FIRST 또는 FAST, FAST=실차 완주한 상위 프로파일.
1분 사이에는 코드 편집 대신 폴더/profile/evidence만 선택한다. 평가 시작 후 외부 조작은 하지 않는다.
새 V2가 실차에서 미검증이면 평가에서 처음 쓰는 고속 설정을 택하지 않는다.

## 구현상 주의

M3 pose-first/soft prior/.5s/기존 .485/.18 ramp를 재사용했다. 새 PF/MPC/action-first/S자 최적화 없음.
일반 좌회전은 관측 cue로 자동 시작하고, 새 distinct pair와 상대 heading/progress로 탈출한다.
관측으로 확인한 회전 종료를 세는 순서 hint에서 C4/C5는 sonar fallback으로 넘기고, right opening은 순서와 무관하게 fallback을 우선한다. 순서 hint는 실제 코너 번호 보증이 아니며 회전 방향을 강제하지 않는다. Local→sonar reset 시 좌회전 완료·최근 우회전 정보를 보존한다.
C6 wide echo에서도 local fit이 유효하면 추종 가능하며 fit 불충분+sonar TURN_EVIDENCE_LOST는 정지한다.
과거 LOW 로그의 종료 프레임까지 재생한 결과도 해당 정지가 남았다. Local 활성 110프레임이며,
이 재생은 기록된 이동을 사용하는 open-loop다. C6 통과 개선이나 폐루프 완주 증거가 아니다.
S 우측 opening 이후 새 좌측 opening+front closing 두 distinct 관측으로 C6 hint 복귀를 허용한다.
고정 시간 연장이나 강제 최대 좌조향으로 C6를 통과시키지 않는다. 실제 C6 개선은 실차 로그로 확인해야 한다.

배포 파일에는 live source만 포함하며 기존 원본 로그·그림·오프라인 보고서·.git은 포함하지 않는다.
실차 성능/25초/3랩 완주를 검증했다고 표시하지 않는다.

## 로컬 핵심 검증

V2 핵심19개, 기존 M3 회귀13개, Entry runtime41개 통과. PC fake FIRST/DEBUG time_limit 정상 종료.
Motor-off fake preflight에서 servo/motor 미개방, mapping 왕복, distinct echo, M3 compute 확인.
예외/Ctrl+C/계산 초과/PWM0, watchdog latch, raw contact/front budget, C6 wide local fit 및 fit 없는 정지,
S자 fallback, line callback 동일 Car 전달, 완료 evidence gate를 검증했다. 실제 Pi preflight와 실차 완주는 미확인이다.
기존 전체 테스트의 알려진2개 실패 파일과 기존 D1/V6 코드는 이번에 수정하지 않았다. 전체 테스트 반복은 하지 않았다.

## V2.1: ordinary left corner exit steering relief

The three-lap baseline is preserved on `backup/v2-first-3lap` (`b7c4488`).
V2.1 reduces nominal positive curvature only on a retained ordinary left turn,
with a recent genuine wide inner echo, distinct clear front and outer echoes,
and a bounded outer trend. It does not use timeout as clearance, alter the
S handoff or local path command, increase PWM, confirm a turn exit, or change
raw contact/near/stale/watchdog gates. `exit_taper_relief` logs the curvature
reduction (0 to 0.40). Test FIRST at the same caps before any speed upgrade.
Replay on previous observations is command comparison, not closed-loop proof.

## V2.3: coast calibration and MAX approach pacing

Current authority: [COAST_CALIBRATION.md](COAST_CALIBRATION.md). Historical V2 backup branches may contain superseded values.

V3 branch correction (2026-12-07): operator clarified coast at 30% is
0.00037 m, while the earlier 0.0037 m refers to 100%. The raw measurement
file and digest are untouched. 80% coast is unconfirmed; use 0.0037 m as a
provisional planning allowance, not a measured upper bound. High-duty speed estimates and the 0.5 s recent-duty envelope
remain unchanged. Measure braking at the intended cap in a clear controlled
area before authorizing high-speed runs. Never lower the raw collision gate
based on a PWM command alone.

The stopped front recheck's arbitrary 0.52 m terminal threshold becomes
max(0.40 m, current raw braking budget + 0.02 m) for V2.3 only; recovery still
requires the existing genuine >0.55 m echoes, elapsed wait, and raw gates.
V2.3.2 restores the front approach horizon to 0.18 s for DEBUG/FIRST/FAST,
while MAX (or effective caps above 80% straight or 60% corner) retains 0.30 s.
Only this preview setting changes; braking budgets, recheck and contact gates
remain unchanged. MAX caps the internal C3 approach hint
at 70% (not a guaranteed physical corner ID), and only allows >80% on
clear centred paired fresh echoes with low steering and no opening/closing
cue. The cap never increases PWM or bypasses safety. Side contact, watchdog,
raw front stop, and freshness rules are unchanged. The prior V2.2 branch is
preserved separately. Revalidate FAST after the coast correction.

Fixed-observation replay is not closed-loop or measured stopping-distance proof. Physical testing is still required.
