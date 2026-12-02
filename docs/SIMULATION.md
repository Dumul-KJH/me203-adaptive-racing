# A2 경량 2D 시뮬레이터

## 기준과 경계

기준 A2 HEAD는 `5b8483bc4c7f88f55639c02576379051ae81f876`이다. `feat/a2-racing-simulator`를 이 커밋에서 생성했다. A2 control과 공통 interfaces, 공통 config, B의 perception/hardware/course/logging은 변경하지 않았다. 실제 `RacingController`와 그 진단용 `steering`, `wall_geometry` 함수를 import한다. 별도 제어기를 복제하지 않는다.

모든 기본 차량·센서·트랙·동역학 값은 **synthetic**이다. 실제 하드웨어 접근은 없으며 A2의 `execution='offline'`만 사용한다. 이번 실험은 고정 A2 정책의 실패를 관찰하는 일이며 안전 조건/제어 파라미터를 느슨하게 만들어 성공시키지 않았다.

## 실행 및 산출물

Python 3.9 이상, 표준 라이브러리만 필요하다. 저장소 루트에서:

```sh
python3 -m unittest discover -s tests -v
python3 -m racing.simulation --output logs/simulation --seeds 7 19 41
# 필요한 시나리오만 동일한 세 제어 방식으로 비교
python3 -m racing.simulation --output logs/timeout-check --seeds 7 --scenarios long_front_timeout
# 나중에 측정/추정 설정을 별도 파일로 입력. 하드웨어는 여전히 사용하지 않음.
python3 -m racing.simulation --suite /path/to/offline-suite.json --controller-config /path/to/a2-config.json --output logs/measured-offline
```

기존 산출물을 덮어쓰지 않도록 출력 폴더가 비어 있지 않으면 거부한다. `logs/`는 기존 gitignore 대상이다. 원본 로그는 commit하지 않는다.

| 산출물 | 내용 |
|---|---|
| index.html | 전체 run 비교표, SVG 경로, 각 run의 근거 링크 |
| plots/*.svg | 모든 seed의 경로, 실제 외곽 snapshot, 시작/종료/충돌, 1m scale bar |
| summary.json | 모든 성공·실패, 실행 SHA/dirty 상태, A2 소스와 설정 SHA-256, seed |
| REPORT.md | 시나리오별 집계 및 재현 정보 |
| runs/*/trajectory.csv | tick별 pose/speed, 명령, 정지 사유, 센서 status/capture/age, 경로 진단, 외곽 여유거리, 충돌 |
| runs/*/events.json | 정지 요청 진입, 재출발, 물리적 정지, 충돌, 완주 |
| runs/*/config.json | 실제 사용한 plant/sensor/controller 설정과 track geometry |
| runs/*/summary.json | 해당 run의 지표와 capture/drop/delivery 횟수 |

## 모델

- 후륜 중심 bicycle: `xdot=v*cos(yaw)`, `ydot=v*sin(yaw)`, `yawdot=v*tan(delta)/wheelbase`. 좌측 y와 좌회전이 양수다. 조향은 plant 한계로 제한하며 조향 액추에이터 지연은 아직 모델링하지 않는다.
- 목표 속도는 `max(0, PWM-deadzone)*speed_per_pwm`, 최대 속도로 제한한다. 양의 가속/감속 한계로 속도가 연속 변화한다. PWM 0에서 순간 정지하지 않는다. substep 내 평균 속도와 일정 곡률 원호로 적분한다. 후진 동작은 모델 범위 밖이다.
- 트랙은 중심 polyline과 일정 폭의 miter offset 벽이다. 직선, 원호 좌/우회전, 연속 코너, closed loop, 사용자 points를 지원한다. open track 양 끝에는 벽을 둔다. 자기 교차/겹침 없는 단순 corridor만 지원한다. 자의적 복잡한 track offset의 유효성을 보장하는 CAD 도구는 아니다.
- 각 초음파는 설정된 차체 x/y/yaw에서 벽 선분으로 ray를 발사한다. 최대 거리 안의 가장 가까운 반사만 사용한다. 범위 밖/무교차/설정 incidence 미달은 TIMEOUT이며 거리 None이다. 모터 성능값/핀은 추정하지 않는다.
- 카메라는 ground-truth 중심선의 전방 표본을 capture 당시 차량 좌표로 변환하고, FOV/거리/벽 가림으로 잘라 TrackState를 만든다. 선택적 heading/curvature는 제공하지 않는다. 이는 이상적인 경로 인식 surrogate이며 실제 이미지 생성/인식이나 SLAM이 아니다.
- 센서마다 period/delay/noise/drop를 설정한다. 측정 시각을 보존한 queue로 지연 전달한다. drop은 전달 자체를 생략하여 이전 샘플의 age가 증가한다. MISSING/TIMEOUT은 별도의 새 측정 상태다. 카메라 invalid도 별도 설정이다.
- 센서 period는 dt의 정수배여야 한다. delay 전달은 simulation tick에서 이루어져 최대 dt만큼 추가 양자화된다. 제어·물리 루프 dt는 기본 0.05s이다.
- 전체 차체 직사각형을 검사한다. 초기 corridor 밖 배치도 충돌로 판정한다. 이동 시 외곽 두 pose의 convex hull과 회전 원호 sagitta 여유를 사용해 보수적인 swept 충돌 검사와 벽거리 하한을 구한다. 접촉 시 run을 종료한다. 충돌 시각·자세는 최대 substep 오차가 있고 rigid-body 접촉/반발은 모델링하지 않는다.
- 폐곡선 완주는 nearest centerline 진행거리의 seam unwrap 누적이 한 바퀴에 도달해야 한다. 단순히 시작선 부근에 있다고 완료하지 않는다. open track은 끝에서 finish_margin 앞의 진행거리로 판정한다. 충돌이 완주보다 우선한다.

## 설정 및 공정한 비교

`racing/simulation/synthetic_suite.json`의 environment가 공통 환경이고 scenario.overrides가 해당 실험의 변동이다. 각 scenario 안에서 wall / pure_pursuit / pure_pursuit_fallback에 같은 환경·초기 자세·seed를 사용한다. controller의 mode와 allow_wall_fallback만 바꾸며 나머지 A2 가상 설정은 동일하다. 실제 A2 wall 모드도 카메라 코너 증거에 대한 안전 판단을 수행한다. 따라서 여기의 PD는 카메라를 제거한 별도 제어기가 아니다.

A2 자체 정책에서 wall은 cautious PWM, PP는 조건에 따라 cruise PWM을 사용하므로 이 결과는 동일 속도에서 조향 알고리즘만 비교한 실험이 아니다. 노이즈 없는 시나리오의 3 seed는 같은 결과를 반복하며 독립적인 3개 현실 환경을 의미하지 않는다.

센서별·capture index별 PRNG를 독립 초기화한다. 경로에 따라 난수 호출 수가 달라져도 다음 capture의 fault/noise 표본 순서가 밀리지 않는다. 조기 완주/충돌로 짧게 끝나는 run은 동일한 시각의 표본 prefix를 공유한다.

| 설정 | 의미 |
|---|---|
| provenance | synthetic 또는 measured-offline. 어느 쪽도 실차 실행 권한이 아님 |
| dt_s / duration_s | 제어·물리 시간 간격 / 최대 실행 시간 |
| start_s_m / initial_lateral_m / initial_yaw_rad | 경로상 출발점과 횡/방향 오차 |
| finish_margin_m / stopped_speed_mps | open 종료 위치 / 물리적 정지 판정 속도 |
| vehicle | wheelbase, 폭, 길이, 후륜 원점→앞끝, 최대 조향, PWM 기울기/deadzone, 속도/가감속, substep 한계 |
| sensors.left/front/right | x/y/yaw, period, delay, noise 표준편차, max_range, incidence, timeout/missing/drop 확률 및 시간창 |
| sensors.camera | period, delay, noise, FOV, range, 표본 간격, invalid/drop 확률 및 시간창 |
| scenario.track | width, closed, straight/turn/radius/arc step 또는 사용자 points |
| --controller-config | 변경하지 않은 A2 ControllerConfig schema의 별도 JSON |

가상 plant와 controller의 치수/센서 위치는 독립 설정이다. 이후 A1 데이터를 두 설정에 명시적으로 넣어 모델 오차도 평가할 수 있다. 기본 plant의 측방 센서는 전방 x=0.15m에서 측정한다. A2 wall model은 이를 parallel-wall 가정으로 해석하므로 코너에서 정상적인 관측 차이가 발생할 수 있다.

## 지표 정의

- completed / completion_time_s: 완주 여부와 성공했을 때만 기록하는 시간. 실패 시 completion_time은 null이다.
- elapsed_s: 충돌/완주/시간 제한까지 실제 적분된 simulation 시간. 실패가 빨리 끝났다고 빠른 알고리즘으로 순위를 매기지 않는다.
- collision_count: 첫 충돌 종료 정책으로 run당 0 또는 1. 정지로 인한 미완주도 반드시 함께 본다.
- stop_count: STOP 명령 상태로 진입한 횟수. 최초 tick의 정지도 1회에 포함한다.
- restart_count: 이전에 주행 명령이 있었던 차량이 STOP 상태에서 주행 명령으로 복귀한 횟수.
- physical_stop_count: 속도가 stopped_speed 이하로 내려간 실제 모형 상태 전이. 명령 chatter와 구분한다.
- min_wall_clearance_m: 전체 외곽 swept 검사 기반 보수적 최소 벽거리. ray 거리나 차량 중심 거리와 다르다.
- stop_reason_ticks: A2 last_reason별 정지 tick 수. CSV의 camera_path_diagnostic은 실제 A2 Pure Pursuit 함수가 반환한 예외 설명이다.

## 검증 및 한계

기존 35개 + 시뮬레이터 25개 = 60개 unittest를 실행한다. 기하/좌표 부호, nearest ray, 외곽/edge/swept 충돌, 원운동 해, 가감속/coast, 센서 지연·누락, deterministic seed, 실 A2 직선/폐곡선, normal disagreement, 실제 coast 충돌, 반복 정지/재출발, 잘못된 설정과 보고서 근거를 검사한다.

시뮬레이션은 타이어 미끄럼, 전원/배터리, 모터·조향 동특성의 정밀 모델, 빔 폭/다중반사, 실제 perception 오류를 검증하지 않는다. 측정 전 값으로 실차 성능/안전/완주를 주장할 수 없다. 실제 제동·센서·조향 계측 후 모델과 로그를 대조해야 한다.
