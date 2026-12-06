# Racing Experiment Runner (`python3 -m racing.field.experiment`)

연습 주행용 통합 실행기다. 점검 → 빠진 측정 → dry run → 연습 주행 → 분석을 한 명령으로 진행한다.
**실제 하드웨어는 사용자가 직접 실행한다.** 이 도구는 PC fake와 unit test로만 검증했다(아래 "미확인").

## 1. Pi에서 쓸 명령 (저장소 루트에서)

```bash
git fetch origin && git checkout feat/field-day-kit && git pull
python3 -m unittest discover -s tests            # Pi에서 한 번 (cv2 없으면 일부 skip)

python3 -m racing.field.experiment status        # 측정값(실측/추정/없음), checks, 프로파일별 blocker
python3 -m racing.field.experiment --dry         # 1차: 모터·서보 출력 없음. 센서 점검 + 초음파 측정 + dry race
python3 -m racing.field.experiment               # 전체 흐름 (기본 프로파일 slow-08)
python3 -m racing.field.experiment --resume      # 중단·실패한 세션 이어서 (완료 단계는 건너뜀)
python3 -m racing.field.experiment --profile base-08          # 34 % 상한 (34 % 속도·정지거리 측정 필요)
python3 -m racing.field.experiment --record-video             # 카메라 녹화 추가 (제어에는 쓰지 않음)
python3 -m racing.field.experiment --max-run-s 60             # 연습 주행 1회 최대 시간 (기본 30 s, 최대 120 s)

python3 -m racing.field.experiment analyze logs/field/sessions/<세션>/<run>     # 분석 다시 만들기
python3 -m racing.field.experiment observe logs/field/sessions/<세션>/<run> --laps 2 --collisions 0 --note "C3 접촉"
```

PC 리허설: `python3 -m racing.field.experiment --pc-fake` (가짜 세계, 자동 응답, 측정 파일은 세션 폴더의 **복사본**만 바뀜. 값은 차량 데이터가 아님).

옵션: `--battery-v`, `--track-id`, `--operator`, `--bench-duty 30`(바퀴 띄운 모터/Ctrl+C 시험), `--circle-duty 30`, `--circle-seconds 8`, `--range-target-m 1.5`, `--video-every N`, `--dry-seconds 15`, `--measurements config/field_measurements.json`, `--out-base logs/field/sessions`.

## 2. 사용자가 해야 할 일 (프로그램이 단계마다 묻는다)

| 단계 | 준비 | 프로그램 동작 | 확정 후 기록 |
|---|---|---|---|
| preflight | Pi, 배터리 전압 입력, 트랙 ID | git SHA/dirty, RPi.GPIO·cv2·numpy import, 디스크, 핀(초음파 L 5/6, F 23/24, R 17/27, 모터 DIR 16 / PWM 12, 서보 13) 충돌 검사, 다른 실행기 lock | session `state.json` |
| wiring | 차를 넓은 곳에, 판자를 각 센서 10 cm 앞에 차례로 | 3개 센서 median 자동 판정(해당 센서 ≤ 0.20 m, 나머지 10 cm 이상 멀거나 TIMEOUT) | 사용자 `y` → `checks.sensor_wiring_verified` |
| steer | **앞바퀴 띄움** | Car.steer 0, ±0.5, ±한계(서보 요청/적용 각 표시) | 직진·부호·걸림 없음 + `y` → `checks.steering_direction_verified` |
| motor | **구동 바퀴 띄움** | 30 % 1.5 s, PWM 0 후 정지까지 시간 질문 | 전진 `y` → `checks.motor_direction_verified` |
| ctrl-c | 바퀴 띄움 | 30 %로 최대 6 s 회전, 그 사이 **Ctrl+C** | 정지 확인 `y` → `checks.safety_stop_verified` |
| sonar-cycle | 트랙 통로(양쪽 벽 40 cm 이내), 모터 OFF | 3개 순차 10 s 기록 | `ultrasonic.cycle_period_s`, `read_ms_p95`, rate (자동 저장) |
| sonar-range | 판자를 전방 센서 면에서 1.5 m(줄자) | 5 s 기록, ok ≥ 95 %·오차 ≤ 5 cm | `ultrasonic.max_range_m` (자동 저장) |
| min-duty | 벽 1.5–3 m 앞, 경로 비움 | 18→36 % 램프 2회(3 cm 이동 시 즉시 PWM 0), 큰 값 채택 | 확인 `y` → `motor.min_moving_duty_pct`, `checks.min_moving_duty_measured` |
| speed | 평평한 벽 2.0–2.5 m 앞(수직), 부드러운 정지 블록 | 프로파일 상한 duty로 2회(최대 8 s), 0.8 m에서 PWM 0, 관성 거리 분석 | 확인 `y` → `motor.speed_table`, `checks.stop_distance_measured` |
| circle (*-10만) | 주변 1.5 m 이상 빈 바닥 | Car.steer ±1.0, 30 %, 8 s | 회전 방향·뒤축 원 **지름(mm)** 입력 |
| dry | 차를 통로에 | B race 루프 + FusionController + supervisor, 출력 OFF 15 s, 요약 | 문제 없으면 다음 |
| race | 출발선, 트랙 비움, 회수 담당 | **GO 입력** 후 연습 주행 | 주행 후 랩 수·접촉 수·메모 입력 |

- 이미 `true`인 check는 "그 뒤로 배선·서보 혼·모터·배터리/ESC 변경 없음?"에 `y`일 때만 재사용한다. ±0.8에서 확인한 조향 check는 ±1.0 프로파일에 재사용하지 않는다.
- 측정값이 이미 있고 check만 false이면 "이 차에서 현재 모터/배터리로 측정했나?"를 묻는다. `n`이면 다시 측정한다.
- check는 **단계 통과 + 사용자 확인**일 때만 `true`가 된다. 근거는 `check_log`에 남는다. 실패하면 `false`로 되돌린다.

## 3. 흐름과 안전 게이트

```
Phase 0 preflight → wiring → steer → motor → ctrl-c
Phase 1 (프로파일에 빠진 것만) sonar-cycle → sonar-range → min-duty → speed@상한 → circle ±1.0
gate    open checks + measurements.check() blocking + profile blocker → 하나라도 있으면 주행 거부
Phase 2 dry run (출력 OFF) → 센서 ok율·연속 오류·제어 주기 P95 검사 → GO
Phase 3 연습 주행 (반복 가능, 매 회 gate 재평가·배터리 재입력)
Phase 5 run마다 analysis.json / run_report.md / merged.csv, 관측 입력
```

프로파일(`racing/field/profiles.py`)

| 이름 | 조향 한계 | duty 상한 | 조건 |
|---|---|---|---|
| `slow-08` (기본) | Car.steer ±0.8 (12/03 실측) | max(30, 최소 duty+2) 이상 중 측정된 가장 낮은 duty | 최소 duty, 그 duty의 속도·관성 거리 |
| `base-08` | ±0.8 | 34 % (B 직선 duty) | 34 % 측정 |
| `slow-10` / `base-10` | ±1.0 (B 12/03) | 위와 같음 | ±1.0 원 주행 측정. 그전에는 **추정값(0.397 rad)이라 거부** |

- duty 상한과 정지거리 계산 duty는 **같은 값**이다. `front_stop_m = max(B 값, 관성 + 속도×(주기+읽기 P95) + 0.05 m)`이므로 줄어들지 않는다.
- 최소 duty가 상한보다 크면 시작하지 않는다. 상한 이하인 B 명령(corner/creep 0.30 등)이 최소 duty로 올려지는 것은 `command.csv duty_floor_raised`에 기록된다. 이 경우 실제 감속이 없다는 경고가 나온다.
- 조향: 좌우 별도 곡선이다(12/03: 좌 R 0.5475 m → 18.2°, 우 R 0.465 m → 21.2°). 제어기 최대각 = 약한 쪽(좌 0.318 rad)이다. 같은 각을 내려면 우측은 Car.steer +0.69면 된다. 제어기가 최대각을 요구하면(B 초음파 코너) 양쪽 모두 ±0.8 full lock이다. `HardwareParams.steer_at_max`와 `max_steering_rad`는 항상 함께 바뀐다.
- Car.steer +1.0은 서보 139°를 요청하지만 SERVO_LIMIT으로 135°(+0.911)가 된다. 요청·적용 각을 모두 기록한다.

Supervisor(`racing/field/supervisor.py`): B 제어기를 수정하지 않고 감싼다. **모터 출력을 끄기만 하고 늘리지는 않는다.**
- 측면 TIMEOUT 1회는 "열림"이 아니다. 2회 연속까지는 직전 OK 샘플(원래 시각)을 넘긴다.
- 초음파 코너 진입은 그쪽이 열렸다는 근거(확정된 TIMEOUT, 또는 반대쪽보다 10 cm 이상 넓음)가 있어야 한다.
- 양쪽 벽이 보여도 전방이 확인되지 않으면 정지한다. 전방 TIMEOUT은 **측정된** 신뢰 거리(`ultrasonic.max_range_m`)가 있을 때만 "그 너머"로 인정한다. 그 외에는 마지막 전방 거리 − 최악 속도×경과 시간으로 판단한다.
- INVALID/MISSING 4회 연속이면 latch 정지한다. 모든 센서가 stale이거나 제어 주기가 0.25 s를 넘으면 정지하고, 3회 반복이면 latch한다.
- 측면 3 cm 미만이면 정지한다. 정지 상태가 2 s 지속되면 run을 끝낸다. 모든 종료 경로에서 motor 0이다.

## 4. 로그 위치

`logs/field/sessions/<YYYYmmdd_HHMMSS>_session/`
- `state.json`: 단계별 상태·근거·run 목록 (`--resume` 기준)
- `<시각>_<단계>/`: 측정 단계마다 하나 (`wiring`, `steer-check`, `motor-bench`, `ctrl-c`, `sonar-cycle`, `sonar-range`, `min-duty-1/2`, `speed-d30-1/2`, `circle-0.8` …)
- `<시각>_dry/`, `<시각>_race1/` …:
  - `config.json`: run ID, git SHA/dirty, 프로파일, 배터리, 트랙, 측정 파일 sha, 전체 params, B 기본값 대비 차이, 이전 run 대비 변경
  - `ultrasonic.csv`: 송신 시각, read 시작/끝, 상태
  - `control.csv`: B와 supervisor debug(JSON). mode, turn_dir/source, offset, lr_skew, front bound, 속도 추정과 방법·신뢰도
  - `command.csv`: 요청/적용 PWM, 서보 요청/적용 각, 포화, full lock, 바퀴각 출처
  - `actuator.csv`, `events.csv`, `frames.csv`/`video.*` (`--record-video`)
  - `b/race.csv`: B 자체 로그 (상대 시각이라 merge 대상에서 제외)
  - `summary.json`: 행 수, drop 수, 종료 사유
  - `analysis.json`, `run_report.md`, `merged.csv`(B `merge_run`), `observations.json`
- 측정 파일 백업: 쓸 때마다 `config/field_measurements.backup-<시각>.json`(git 제외), `update_log`에 이유 기록

## 5. 오류 처리와 반복

- 단계가 실패하면 원인과 다음 조치를 출력하고 종료 코드 2로 끝난다. 원인을 고친 뒤 `--resume`으로 이어간다.
- Ctrl+C를 누르면 진행 중인 단계가 PWM 0, GPIO 정리를 하고 종료 코드 130으로 끝난다. `--resume`으로 이어간다.
- 예외가 나도 `run_race`와 하드웨어 close가 motor 0 → 카메라 → 초음파 → GPIO cleanup 순서로 정리한다. 하드웨어 소유자는 단계마다 하나다.
- 카메라 오류(열기 실패, 프레임 없음)는 `camera_error` 이벤트만 남기고 주행을 막지 않는다.
- 반복 주행은 같은 세션에서 "Another practice run?"에 `y`로 한다. 파라미터를 바꾸려면 세션을 끝내고 직접 수정한다. 그다음 `--resume`하면 `changed_since_previous_run`에 전/후가 기록된다. **분석 결과로 파라미터를 자동 변경하지 않는다.** `candidates`는 제안일 뿐이다.
- 랩 수와 충돌 수는 자동으로 추정하지 않는다. 사용자가 입력한 값만 남는다.
- 이 도구는 **연습용**이다. 주행 사이에 질문을 한다. 공식 평가는 B의 `run_course`(시작 후 입력 없음)로 한다.

## 6. 미확인 (실차에서 확인할 것)

- Pi, RPi.GPIO, Picamera2에서 실행한 적이 없다. 첫 실행은 `--dry`, 그다음 바퀴를 띄운 단계부터 한다.
- 순차 3센서 읽기의 좌우 skew(fake 0.064 s)와 실제 제어 주기, 녹화 부하.
- 최소 duty, 속도, 관성 정지거리, 초음파 주기·유효 거리는 모두 미측정이다. 30 %는 "주행한 적 있음"이지 최소 duty가 아니다.
- ±1.0 조향각(추정 0.397 rad)과 우측 135° 클리핑 시 실제 바퀴각.
- supervisor 임계값(2회 확인, 4회 latch, 0.25 s, 0.45 s stale, 3 cm, 2 s)은 PC에서 고른 값이다. dry/연습 로그로 다시 판단한다.
- 전방 초음파 기반 속도 추정은 직선·벽 수직일 때만 의미가 있다. 그 외에는 null이다.
- 12/04 최종 브래킷(B dd45316): 렌즈 높이 25 mm, 좌측 5 mm, 하향각 11.8°(영상 보정 추정), VFOV 41.4°(사양), 후륜→렌즈 210 mm(기존 기준 유도, 장착 변화 시 확인). 측정 JSON과 템플릿에 반영했다. Yaw 0 가정, Roll·실제 FPS·지연 미검증. 연습 실행기는 여전히 초음파 전용이며 카메라 녹화는 선택 사항이다. 카메라 제어는 실제 영상 검증 후 별도로 진행한다.
