# 현장 5시간 가이드 (A1 실측 · Line/신호등 · Racing · 데이터 확보)

브랜치 `feat/field-day-kit` = B `feat/b-fusion-racing`(`dcc98ab`) + A2 `feat/a2-v2`(`10dfb6c`) + 현장 도구 `racing/field/`.
B의 하드웨어·Fusion 코드는 **수정하지 않았다**. 도구는 B의 `Car` / `PiCam` / `UltrasonicReader` / `run_course.main`을 import하거나 감싸서 쓴다.

**목표 우선순위**
1. 실측값 확보와 안전 확인 (G0)
2. 기본 주행 성공
3. 로그·영상 데이터 확보

새 알고리즘 개발과 튜닝 실험은 하지 않는다.

## 0. 절대 규칙

- 실차 제한은 그대로 유지한다.
  - A2(`racing/control`)는 `execution='offline'`만 가능하다. 실차에서는 B의 fusion runner만 구동한다. A2는 기록된 데이터로 오프라인 replay만 한다.
  - B runner는 `[MEASURE]` 값(`max_steering_rad` 등)이 비어 있으면 `--dry`에서도 시작하지 않는다. 그래서 **회전반경 측정이 dry 기록 주행보다 먼저**다.
  - `run_logged`로 주행 기록(`--dry` 없이)을 하려면 측정 파일의 `checks` 6개가 모두 `true`여야 한다. 6개는 조향 방향, 모터 방향, 최소 duty, 정지거리, 센서 배선, 안전 정지다. 이 체크는 **직접 확인한 사람만** 바꾼다.
- 모든 주행 도구는 다음을 지킨다.
  - Enter 확인 후 시작하고, 종료 경로마다 PWM 0을 보낸다.
  - duty는 10–40%로 제한한다. `steering_circle`은 25–35%다.
  - `drive_test`는 차단거리 ≥ 0.3m, 주행 시간 제한, 전방 초음파 오류 4회 연속이면 모터를 끈다.
- PWM 0은 검증된 제동이 아니다. 정지거리 측정 대상이 바로 이것이다. 벽 앞에는 부드러운 정지 블록(박스나 폼)을 둔다.
- 사람 손은 차 근처에. Ctrl+C는 벤치·연습용이다. 공식 평가 중에는 외부 입력이 금지된다.
- 원본 영상과 로그(`logs/`, `racing/*/logs/`)는 git에 커밋하지 않는다. 노트북으로 복사하고 팀 공유 드라이브에 올린다.

## 1. 전날 밤 / 현장 도착 전 (PC)

```sh
git fetch && git switch feat/field-day-kit
python3 -m unittest discover -s tests -v          # 176 tests, numpy/cv2 없으면 영상 관련 10개 skip
# 명령 리허설 (가짜 하드웨어, 결과는 차량 값 아님)
python3 -m racing.field.drive_test run --pc-fake --duty 34 --cut-m 0.8 --out-base /tmp/rehearsal
python3 -m racing.field.sonar_test record --pc-fake --seconds 2 --out-base /tmp/rehearsal
python3 -m racing.field.camera_record --pc-fake --seconds 2 --with-sonar --out-base /tmp/rehearsal
python3 -m racing.field.run_logged --pc-fake --measurements tests/fixtures/field_measurements_fake.json \
    --out-base /tmp/rehearsal -- --max-run-s 2
cp config/field_measurements.template.json config/field_measurements.json
```

**준비물**
- 줄자 2개, 마스킹 테이프, 네임펜
- 평평한 판이나 박스: 초음파 표적 겸 정지 블록
- 직각자, 휴대폰(외부 영상 교차검증), 배터리 전압계, 노트북과 랜선/와이파이
- 신호등 소품(가능하면)

## 2. Pi 준비 (0–15분)

```sh
cd ~/me203-adaptive-racing && git fetch && git switch feat/field-day-kit && git log -1 --oneline
python3 -c "import cv2, numpy, picamera2, RPi.GPIO; print('ok')"
python3 -m unittest discover -s tests 2>&1 | tail -3
```

- 배터리 전압을 기록한다. 측정할 때마다 `--battery-v`로 넘긴다.
- 피니언 고정, 배선, 초음파 Echo 5V 보호(분압)를 눈으로 확인한다.
- **G0-a 센서 배선 확인**: 각 센서를 손이나 판으로 가리면서 해당 센서 값만 바뀌는지 본다.

```sh
python3 -m racing.field.sonar_test record --sensors left --seconds 5 --label wiring-left
python3 -m racing.field.sonar_test record --sensors front --seconds 5 --label wiring-front
python3 -m racing.field.sonar_test record --sensors right --seconds 5 --label wiring-right
```

좌·우·전이 바뀌어 있으면 **멈추고** B의 `HardwareParams` 핀을 확인한다. 핀을 추측해서 바꾸지 않는다.

## 3. A1 차량 실측 (15–120분)

### 3-1. 치수 (15–25분, 차량 정지)

기준점은 **후륜축 중심**, x는 전방, y는 왼쪽이다.

| 항목 | 현재 값 | 할 일 |
|---|---|---|
| wheelbase | 180mm (측정) | 유지 |
| 차체 / 범퍼 길이 | 250 / 310mm | 측정 대상이 다르다. 차체 250은 돌출부 제외, 310은 앞 중앙 돌출부(폭 50mm) 포함 |
| 후륜축 → 앞 범퍼 끝 / 뒤 범퍼 | 0.27 / 0.04m | 렌즈 기준 12/02 측정값에서 유도했다. 0.27 + 0.04 = 0.31로 일치. 줄자로 직접 확인 |
| 후륜축 → 차체 앞면(돌출부 제외) | 0.21m (유도) | 직접 측정 |
| 전방 초음파 면 x | 0.261m (유도) | **직접 측정**. 돌출부가 센서 하우징이면 범퍼 끝과 거의 같다 |
| 측면 초음파 x, y | 0.18, ±0.075m (유도) | 직접 측정. 센서 면 기준, 각도(수직 여부) 확인 |
| 렌즈 x / y / 높이 / 하향각 | 0.24 / 0 / 0.024m / 8° | 높이와 하향각은 추정값이다. 측정 |
| 최대 폭(바퀴 포함) | 0.15m | 최대 조향에서 바퀴가 튀어나오는지 확인 |

측정한 값은 `config/field_measurements.json`에 넣는다. `sources`의 해당 항목도 `"measured 12/03 tape (이름)"`처럼 고친다. `derived`나 `VERIFY` 문구가 남아 있으면 A2 export의 provenance가 `simulation`으로 남는다.

### 3-2. 모터 방향 · 정지 (25–35분, **바퀴를 띄운 상태**)

```sh
python3 -m racing.field.drive_test bench --duties 20 25 30 35 --hold-s 2 --battery-v 7.9
```

- duty마다 질문에 답한다. 바퀴가 전진 방향으로 돌았는지, PWM 0 후 몇 초 만에 멈췄는지.
- 모든 출력은 `actuator.csv`에 기록된다.
- 전진이 맞으면 `checks.motor_direction_verified = true`
- **안전 정지 확인**: bench 실행 중 Ctrl+C를 눌러 즉시 PWM 0이 되는지 본다. 프로그램 종료 후 모터가 멈춰 있는지도 본다.
  - 둘 다 확인되면 `checks.safety_stop_verified = true`
  - 전원 차단 절차도 한 번 연습한다.

### 3-3. 조향 방향 · 중심 (35–45분, 앞바퀴가 자유로운 상태)

```sh
python3 -m racing.field.drive_test steer-check
```

- 규약은 `Car.steer(+0.5)` = 오른쪽이다. 반대로 돌면 **B가** `line_tracing_low_mount.STEER_DIR = -1`로 고친 뒤 다시 확인한다.
- 중심이 틀어져 있으면 B가 `SERVO_CENTER`를 조정한다.
- 확인되면 `checks.steering_direction_verified = true`

### 3-4. 회전반경 → 최대 조향각 (45–75분, 기존 `steering_circle.py` 사용)

넓은 바닥에서 차량 주변 1.5m 이상을 비운다. 휴대폰으로 위에서 촬영하면 교차검증에 쓸 수 있다.

```sh
python3 -m racing.fusion.steering_circle --dry --angle 54     # 계획만 출력 (Car.steer -0.8, 좌회전 예상)
python3 -m racing.fusion.steering_circle --angle 54 --duty 30 --seconds 8
python3 -m racing.fusion.steering_circle --angle 126 --duty 30 --seconds 8   # Car.steer +0.8, 우회전
python3 -m racing.fusion.steering_circle --angle 72 --duty 30 --seconds 8    # 선형성 확인 (steer -0.4)
python3 -m racing.fusion.steering_circle --angle 108 --duty 30 --seconds 8   # steer +0.4
python3 -m racing.fusion.steering_circle --radius-cm 40       # 측정 R(cm) -> 바퀴각
```

**R 측정 방법**
1. 반 바퀴 이후 정상 원주행 상태에서, 후륜축 중심 아래 바닥을 원의 정반대 두 지점에 표시한다.
2. R = 두 표시 사이 거리 / 2. 또는 안쪽·바깥 뒷바퀴 궤적 반지름의 평균으로 구한다.
3. 각 방향을 2회 측정한다.

**입력할 값**
- `steering.circle_tests[*].rear_axle_radius_m`
- `steering.circle_tests[*].observed_turn`: 실제로 돈 방향, `"left"` 또는 `"right"`

`max_steering_rad`는 좌우 ±0.8 중 **작은 쪽**이다. 측정 파일이 이를 계산하고 STEER_DIR 불일치와 비선형성(0.4 / 0.8 비율)도 경고한다.

30%로 움직이지 않으면 바로 3-5의 min-duty를 먼저 한다. 그런 다음 `--duty`를 그 값으로 하되 35% 이하로 둔다.

### 3-5. 최소 구동 duty · 속도 · 가속 · PWM 0 정지거리 (75–110분)

준비: 평평한 벽(또는 판) 정면에 직선 주행로를 두고, 벽 앞에 정지 블록을 놓는다. 차는 벽과 수직으로 둔다.

```sh
# 정지 마찰을 넘는 duty: 벽 1.5m 이상, 1%씩 증가, 3cm 움직이면 즉시 PWM 0 (3회)
python3 -m racing.field.drive_test min-duty --start 18 --stop 36 --battery-v 7.9
# 일정 duty로 주행하고 0.8m에서 PWM 0, 정지까지 초음파 기록. 벽 >= cut + 1.0m에서 출발
python3 -m racing.field.drive_test run --duty 30 --cut-m 0.8 --battery-v 7.9 --surface lobby
python3 -m racing.field.drive_test run --duty 34 --cut-m 0.8
python3 -m racing.field.drive_test run --duty 40 --cut-m 1.0       # 빠른 duty일수록 cut을 크게
# duty마다 3회 반복 후 오프라인 분석 (run마다 완료 직후 요약도 출력됨)
python3 -m racing.field.drive_test analyze logs/field/*_run-d* --json logs/field/speed_analysis.json
```

**분석 출력**
- `speed_mps`: 후반 50% 구간의 선형 fit
- `accel_mps2`: 정상속도 90%까지 걸린 시간 기준
- `coast_stop_m`: PWM 0 명령 시점의 fit 거리에서 정지 거리를 뺀 값
- `coast_decel_mps2`

`speed_table`에는 `analyze`가 출력한 행을 붙인다. 정지거리는 같은 duty의 run 중 **가장 긴 값**이다.

**필수 교차검증**
- 휴대폰 영상과 바닥 테이프 눈금으로 정지 위치를 1회 이상 확인한다.
- 초음파 최대 거리 근처(> 1.5m)에서 출발하면 TIMEOUT 때문에 측정이 끊길 수 있다.

**중단 기준**
- 다음 run은 쓰지 않는다. 도구가 `error`/`warning`으로 표시하고 `speed_table`에서 자동으로 뺀다.
  - `cut_reason`이 `cut_distance`가 아닌 run(Ctrl+C·예외 포함)
  - 기록 끝까지 차가 멈추지 않은 run(마지막 5개 측정 편차 > 1cm)
  - coast 거리가 0 이하인 run
- 정지 블록에 닿으면 cut을 0.2m 늘린다.

모두 측정되면 다음을 `true`로 바꾼다.
- `checks.min_moving_duty_measured`
- `checks.stop_distance_measured`

### 3-6. 초음파 특성 (110–120분, 짧게)

```sh
python3 -m racing.field.sonar_test record --sensors front --seconds 10 --truth-m front=0.30 --label front-30
python3 -m racing.field.sonar_test record --sensors front --seconds 10 --truth-m front=1.00 --label front-100
python3 -m racing.field.sonar_test record --sensors front --seconds 10 --label front-2m       # 최대 거리 확인
python3 -m racing.field.sonar_test record --sensors left front right --seconds 20 --label all-in-track   # 트랙 안 직선
python3 -m racing.field.sonar_test record --sensors left front right --motor-duty 30 --seconds 10 --label motor-on  # 바퀴 띄움
```

**`ultrasonic`에 넣을 값**
- `max_range_m`: TIMEOUT 없이 안정적인 최대 거리
- `cycle_period_s`: 3센서 `period_mean_s`
- `read_ms_p95`, `timeout_rate`, `invalid_rate`

벽 각도를 바꾼 측정(측면 yaw ±15°)은 시간이 남을 때만 한다.

**A2 관련 확인**: 3센서 순차 주기에서 좌우 timestamp 차이(약 2/3 주기)가 A2 `max_pair_skew_s` 0.05s보다 크면, A2는 replay에서 계속 정지한다. 측정 주기를 그대로 기록하고 A2 임계값은 오프라인에서 근거와 함께 재결정한다.

## 4. 측정 반영 (120–135분)

```sh
python3 -m racing.field.measurements check config/field_measurements.json
python3 -m racing.field.measurements export config/field_measurements.json --out logs/field/export-1
```

- `check`의 Missing / Not verified / Open checks / Warnings를 모두 읽는다.
- `export-1`에 생기는 파일
  - `a2_controller.json`: A2 오프라인용
  - `fusion_overrides.json`: B가 `racing/fusion/params.py`에 반영할 값
  - `simulation_suite.json`: 실측 plant 시뮬레이터
  - `export_report.md`
- `run_logged --measurements`는 이 값들을 **실행 시점에만** fusion params에 적용하고, 적용한 값을 출력한다. B의 params.py 커밋은 B가 리뷰한 뒤 한다.
- 카메라 기하(`lens_x_m` 등)는 기본적으로 적용하지 않는다. 적용하면 실영상에서 검증되지 않은 B의 레이싱 카메라가 켜지기 때문이다. B가 §5 영상으로 확인한 뒤에만 `--camera-params`를 붙인다.
- 정지거리는 늘어나기만 한다.
  - 필요 정지거리 = coast 거리 + 속도 × (초음파 주기 + read p95) + 0.05m
  - 기준 duty는 실제로 적용될 수 있는 **최대 duty**다. fusion은 B의 speed 설정 최대값과 최소 구동 duty를 비교해 정하고 `max_duty`로 상한을 둔다. A2는 `max_pwm`이다.
  - 그 duty 이상에서 측정한 coast 행이 없으면 주행이 차단된다.
- 다음 경우 `BLOCKING`으로 표시되고 주행이 차단된다.
  - 회전 방향이 규약과 반대
  - 측정 파일의 `steer_dir`/`servo_center_deg`가 B 코드의 `STEER_DIR`/`SERVO_CENTER`와 다름
  - coast 거리나 속도가 0 이하
  - `checks`의 값이 JSON `true`가 아님

## 5. 카메라 데이터 (135–155분, 차량을 손으로 이동, 모터 OFF)

```sh
python3 -m racing.field.camera_record --seconds 90 --with-sonar --label lap-hand-1          # 트랙 한 바퀴 천천히
python3 -m racing.field.camera_record --seconds 10 --stills-every 15 --label floor-grid      # 바닥 기준점(테이프 격자) 정지 촬영
python3 -m racing.field.camera_record --seconds 20 --stills-every 10 --label light-red      # 신호등 적/녹, 정지선 위치
```

- 영상은 PiCam 원본 방향(상하 반전)으로 저장된다. 파이프라인은 180° 회전해서 쓴다.
- `summary.json`의 `frames_dropped`를 확인한다. drop이 많으면 `--video-every 2`를 쓴다.
- 바닥 격자: 렌즈 앞 10/20/30/50cm에 테이프 십자를 붙이고 실제 거리를 사진 이름이나 메모에 기록한다. 카메라 높이, 하향각, FOV 보정에 쓴다.

## 6. Line tracing · 신호등 (155–200분, B 주도)

B의 기존 실행법을 그대로 쓴다. 조정은 B가 한다.

```sh
python3 racing/course/line_tracing_low_mount.py --dry --show                  # 출력 없음, 오버레이 확인
python3 racing/course/line_tracing_low_mount.py --no-light --save-every 10    # 라인만
python3 racing/course/line_tracing_low_mount.py --save-every 10               # 신호등 정지·정렬·대기 포함
```

- 녹색 이후 Racing으로 넘어가는 handoff를 기록과 함께 확인하려면 `run_logged`를 쓴다(§7).
- 저장 영상 오프라인 확인:

```sh
python3 -m racing.field.replay frames logs/field/<run> --out logs/field/<run>_frames --every 2
python3 racing/course/line_tracing_low_mount.py --images logs/field/<run>_frames --images-raw --save-every 1
```

- 체크할 것
  - 정지 위치에서 바퀴나 차체가 신호등 영역을 넘지 않는가
  - 임시벽에 닿지 않는가
  - 녹색 인식 지연
  - 라인 이탈 여부

## 7. Racing 실차 (200–270분)

전제: §3의 `checks` 6개가 모두 `true`이고, `measurements check`가 `ALLOWED`를 출력해야 한다.

```sh
# (a) 센서·카메라·제어 판단만 기록, 모터·서보 OFF. 손으로 트랙을 천천히 이동
python3 -m racing.field.run_logged --measurements config/field_measurements.json --label dry-race -- --dry --max-run-s 120
# (b) 저속 Racing (B의 기본 duty 30–34%), 1랩부터. 카메라 기하는 B 확인 후에만 --camera-params
python3 -m racing.field.run_logged --measurements config/field_measurements.json --label race-1 --battery-v 7.8 -- --max-run-s 120
# (c) 카메라 없이 초음파만 (비교용)
python3 -m racing.field.run_logged --measurements config/field_measurements.json --label race-us -- --no-camera --max-run-s 120
# (d) 전체 코스: line -> 신호등 -> green -> racing
python3 -m racing.field.run_logged --measurements config/field_measurements.json --label course-1 -- --from-line --max-run-s 180
```

**순서**: (a) → (b) 1회 → 로그 확인 → (b) 반복 → (d).
- 충돌, 벽 접촉, 반복 정지가 있으면 그 자리에서 튜닝하지 않는다. 로그만 남기고 다음 항목으로 넘어간다.
- 매 run 뒤 확인할 것
  - `summary.json`의 `rows_dropped`와 `frames_dropped`
  - `control.csv`의 `stop_reason`
  - 기록 위치는 `logs/field/<time>_<label>/`이다. B의 `racing/fusion/logs/`도 계속 생긴다.

**G1 목표**: 저속 무충돌 완주. 미달이면 속도를 올리지 않는다.

## 8. 백업과 정리 (270–300분)

```sh
# 노트북에서 (Pi 주소는 현장 확인)
rsync -av pi@<pi-host>:~/me203-adaptive-racing/logs/field/ ./field-logs-1203/
rsync -av pi@<pi-host>:~/me203-adaptive-racing/racing/course/logs/ ./field-logs-1203/course/
rsync -av pi@<pi-host>:~/me203-adaptive-racing/racing/fusion/logs/ ./field-logs-1203/fusion/
```

- `config/field_measurements.json`은 실측값이라 커밋 대상이다. 영상과 로그는 커밋하지 않는다.
- 실패한 run도 지우지 않는다. 원인 메모를 run 폴더 이름이나 `--note`로 남긴다.

## 9. 현장 이후 오프라인 작업

```sh
# 기록 재현(fusion 명령 일치 확인) + 같은 입력으로 A2 offline 비교
python3 -m racing.field.replay control logs/field/<run> --out logs/field/<run>_replay \
    --a2-config logs/field/export-1/a2_controller.json
# 손으로 이동한 lap: 영상에 B의 perception을 다시 실행해 두 제어기에 입력
python3 -m racing.field.replay control logs/field/<lap-hand-1> --out logs/field/lap-hand-1_replay \
    --track perception --measurements config/field_measurements.json
# 실측 plant 시뮬레이터
python3 -m racing.simulation --suite logs/field/export-1/simulation_suite.json \
    --controller-config logs/field/export-1/a2_controller.json --output logs/sim-measured
```

## 로그 형식 (docs/TESTING.md 계약 기준)

`logs/field/<YYYYmmdd_HHMMSS>_<label>/`에 생기는 파일이다. 모든 시간은 같은 프로세스의 `time.monotonic()` 초 단위다.

| 파일 | 내용 |
|---|---|
| config.json | git SHA·dirty, argv, 측정 파일 전체, 적용된 fusion/hardware/perception params |
| ultrasonic.csv | 모든 read: sensor, status(ok/timeout/invalid/missing), distance, `captured_at_s`(ping 송신 시각), read 시작/끝, `read_ms`(ping 간격 대기 포함 차단 시간) |
| control.csv | 모든 제어 step: 입력 센서 3개(값, 상태, 시각), TrackState 전체(centerline JSON 포함), 명령, mode/stop_reason, 계산 시간 |
| actuator.csv | 모든 `Car.steer`/`Car.drive`: 요청값, 실제 servo 각도와 duty(%), duty, 방향, dry 여부 |
| line.csv / events.csv | line 검출, 신호등 비율, FSM 상태 전이, phase(LINE→RACE), abort, 질문 응답 |
| frames.csv / video.mp4 | frame id, read 전후 시각, video index, drop/skip |
| summary.json | 행 수, drop 수, 영상 상태, 종료 상태 |

- 기록 큐는 유한하다(행 4096개, frame 8개). 가득 차면 버리고 수를 센다. 제어 루프는 기다리지 않는다.
- 카메라 시각은 `PiCam.read()` 전후의 시각이다. 센서 노출 시각이 아니다.

## 미확인 / 한계

- 이 도구들은 PC fake와 unit test로만 검증했다. 실제 Pi, GPIO, Picamera2에서는 내일 처음 실행한다. 첫 실행은 반드시 `--dry`나 바퀴를 띄운 상태에서 한다.
- **Pi의 영상 인코딩 부하**(mp4v 640×480 30fps)가 제어 루프에 미치는 영향은 모른다. 실험 순서는 이렇다.
  1. `run_logged -- --dry`에서 `control.csv`의 step 간격과 `frames_dropped`를 확인한다.
  2. 문제가 있으면 `--video-every 2` 또는 `--no-video`를 쓴다.
- 속도 측정은 전방 초음파 거리 미분에 의존한다. 벽에 수직이고 평평해야 정확하다. 휴대폰 영상 교차검증이 필요하다.
- 측정되는 정지거리는 PWM 0(DIR 유지)일 때의 거리다. 역전 제동은 다루지 않는다.
- `run_logged`는 B의 모듈 속성을 실행 중에만 기록용 subclass로 바꾼다. B 코드 구조가 바뀌면 `tests/test_field.py`가 실패하므로 먼저 확인한다.
- A2는 실차에 연결되지 않는다. 실측 후에도 A2 PWM 정책과 임계값(skew, age, front timeout)은 synthetic이다. 재결정은 오프라인에서 근거를 남기고 한다.
