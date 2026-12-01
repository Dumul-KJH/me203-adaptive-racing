# A2 P0 — 하드웨어 없는 Baseline / Safety

관련 Issue: #2. 구현 기준 main: `13d0329`. A1 실측은 보류, A2는 실차 검증 전 미완료다. 이 문서는 오프라인 구현 결과이며 차량 성능/제동/안전 인증이 아니다.

## 범위와 소유권

A 담당 `racing/control/`와 A 전용 테스트/가상 fixture만 구현했다. `racing/interfaces.py`, 공통 `config/example.json`, B의 perception/hardware/course/logging은 변경하지 않았다. 다른 원격 브랜치의 line-tracing 원본은 가져오거나 수정하지 않았다. GPIO/모터/카메라 접근, A3/A4, RL, SLAM은 없다.

## 실행

Python 3.9 이상, 표준 라이브러리만 사용한다. 저장소 루트에서:

```sh
python3 -m unittest discover -s tests -v
```

```python
from racing.control.config import ControllerConfig
from racing.control.controller import RacingController
from racing.interfaces import RangeSample, RangeStatus, SensorData, TrackState

cfg = ControllerConfig.from_json('tests/fixtures/a2_simulation.json')
controller = RacingController(cfg, execution='offline')
sample = RangeSample(1.0, RangeStatus.OK, 0.3)
front = RangeSample(1.0, RangeStatus.OK, 1.0)
command = controller.step(SensorData(sample, front, sample), TrackState(1.0), 1.0)
print(command, controller.last_reason)
```

위 숫자는 전부 가상 값이다. 반환 명령을 actuator로 전달하지 않는다. `RacingController()`는 기존처럼 항상 STOP_REQUEST를 반환한다. `execution='hardware'`와 `require_hardware_ready()`는 현재 모든 설정에서 오류를 발생시킨다. `provenance='measured'` 라벨만으로 이 제한을 해제할 수 없다. 이 API 밖에서 외부 코드가 명령을 actuator에 전달하는 것을 통제할 수는 없으므로 B 통합에서도 실행 구분과 기존 hardware_enabled gate를 지켜야 한다.

실차 설정은 기존 `config/example.json`의 미설정 상태를 유지한다. A2 전용 schema와 공통 schema를 암묵적으로 섞지 않는다. 가상 fixture는 `tests/fixtures/`에만 있으며 실차 기본값이 아니다. 미완성/잘못된 설정은 로드 단계에서 ValueError, 설정 없는 controller는 정지 요청으로 처리한다.

## 알고리즘과 좌표

원점 후륜 차축 중심, x 전방, y 왼쪽, 좌회전 양수, 단위 m/rad/s다.

- Wall Following: 측벽이 평행하고 센서가 좌/우 측방을 보는 경우에 한정한다. 왼쪽 벽 y = left_sensor_y_m + left range, 오른쪽 벽 y = right_sensor_y_m - right range. 두 벽 중점 + target_lateral_m이 조향 오차다. 좌우 y 장착 오프셋이 달라도 보정된다. target_lateral_m은 복도 중앙에서 원하는 좌측 변위다. 종방향 장착 차이/센서 yaw/차량 heading이 만드는 코너 오차까지 복원하는 모델은 아니다. 실측 장착이 이 가정에 맞는지 A1에서 확인해야 한다.
- PD: 두 측면 센서가 모두 갱신된 경우에만 미분을 갱신한다. 시간 간격은 두 센서의 갱신 간격 중 작은 값, 미분 저역통과 필터는 tau 설정을 사용한다. 반복 샘플은 출력을 유지하되 freshness gate를 계속 통과해야 한다. reset/정지/모드 전환 시 미분 이력을 초기화한다.
- Pure Pursuit: metric centerline의 관측된 선분과 lookahead 원의 교점을 사용한다. `atan2(2 * wheelbase * y, x*x + y*y)`를 계산하고 조향 범위를 제한한다. 시작점이 lookahead 밖이거나 경로가 짧거나 뒤로 꺾이거나 2점 미만이면 거부한다. 경로를 임의 외삽하지 않는다. optional heading/curvature는 없어도 된다.
- 측면 보정: 차체 폭과 센서 오프셋으로 측벽 여유거리를 구한다. warning 영역에서는 감속하고, 가까운 벽 쪽으로 향하는 명령은 정지로 대체한다. 반대 방향 조향만 허용한다. hard-stop 거리에서는 방향에 관계없이 정지한다. 경로를 무시하는 강제 반대 조향은 넣지 않았다.

## 안전과 fallback

모든 모드에서 세 초음파가 각각 OK이고 freshness를 충족해야 한다. TIMEOUT/INVALID/MISSING을 빈 공간으로 취급하지 않는다. 미래 timestamp, 측면 시간 차 초과, 센서 시간 역행, 제어 시계 역행/반복/긴 공백은 정지한다. 고정된 안전거리는 가상 시험 조건이며 실제 속도 기반 제동거리 보장은 없다.

| 조건 | 동작 |
|---|---|
| 미설정, 잘못된 입력/계산, 초음파 하나라도 사용 불가 | STOP_REQUEST |
| 정면/측면 hard-stop 여유거리 이하 | STOP_REQUEST |
| 정면/측면 warning 영역 | cautious_pwm 상한, 위험 측벽 방향 조향은 정지 |
| wall 모드에서 전방 여유 부족/복도 과도하게 넓음/횡오차 과대 | 방향 불명으로 정지 |
| fresh 카메라가 큰 회전을 요구하나 wall 제어 선택 | 정지 |
| PP 카메라 stale/invalid/경로 부족 | 기본 정지. allow_wall_fallback일 때만 wall 조건 재검사 |
| 카메라 근거리 횡위치와 초음파 횡오차 불일치 | 정지, wall fallback으로 회피하지 않음 |
| 후진 또는 0 PWM 요청 | STOP_REQUEST |

카메라 불일치는 optional lateral_error_m 또는 충분히 가까운 첫 centerline 점을 사용한다. 원거리 코너 점을 횡오차로 간주하지 않는다. 이 휴리스틱은 코너에서 보수적으로 정지할 수 있어 실측 튜닝이 필요하다. 카메라가 없고 전방이 멀다는 사실만으로 직선임을 보장할 수 없으므로 wall fallback 역시 실차 코너 안전을 보장하지 않는다.

정지 요청은 `(motor_pwm=0, steering_rad=0)`이며 물리적 brake가 아니다. 실제 stop/brake 동작, 조향 응답, watchdog, swept footprint, 동적 정지거리 검증이 남아 있다. 현재 PWM은 고정 저속 제안 및 상한으로만 사용하며 PWM-속도/가감속 모델을 발명하지 않았다.

## 설정 항목

모든 구현 파라미터는 JSON으로 변경 가능하며 실제 측정값으로 하드코딩하지 않았다.

| 그룹 | 항목 |
|---|---|
| 실행 성격 | provenance, mode(wall/pure_pursuit), allow_wall_fallback |
| 기하 | wheelbase_m, width_m, length_m, front_overhang_m(후륜 원점→차체 앞끝), left_sensor_y_m, right_sensor_y_m, front_sensor_x_m |
| 조향 | max_steering_rad, lookahead_m, kp, kd, derivative_filter_tau_s, target_lateral_m |
| 시간 | left/front/right_max_age_s, camera_max_age_s, max_pair_skew_s, max_step_s |
| 안전 | front_stop_m, front_slow_m, side_stop_m, side_warn_m (모두 차체 기준 여유거리) |
| 판단 | wall_front_clear_m, wall_max_width_m, wall_max_error_m, max_camera_disagreement_m, comparison_max_x_m |
| 출력 | cruise_pwm, cautious_pwm, max_pwm (정규화, 후진 불가) |

공통 설정/인터페이스의 신규 필드 제안은 B와 별도 합의한다. A2 전용 설정은 기존 API 자료형 변경을 요구하지 않는다.

## 검증 결과

로컬 Python에서 기존 5개 + A2 신규 30개 = 35개 unittest 통과. git diff --check 통과. 최초 원격 CI는 ubuntu-latest가 Ubuntu 26.04로 선택되어 Python 3.9 설치 단계에서 실패(테스트 미실행)했다. 최소 지원 Python 검증을 유지하도록 CI runner를 ubuntu-22.04로 고정했다. 테스트는 정상 직선/좌우 치우침, 비대칭 장착/목표 위치, PD 미분과 반복 샘플, 좌우 경로/급커브/관측 범위, 장애물 접근, 각 센서 상태·age·skew, 카메라 실패/불일치, 출력 한계/후진, 설정 오류, reset/재시작을 검증한다. 시험 함수 내 subTest로 센서별·모드별 조합도 확인한다. Pi/실차/주행 성능 시험은 실행하지 않았다.

## 내일 12월 2일 필요한 실측과 연결 작업

- A1: wheelbase, 전체 폭/길이/돌출부, 후륜 기준 센서 x/y/yaw 및 카메라 extrinsic. 측방 센서 가정이 성립하지 않으면 geometry adapter/모델을 합의한다.
- 조향: 중립, 좌우 부호, 명령-실제 각도/반경, 최대각/응답 지연/좌우 비대칭.
- 구동: PWM API와 범위, dead zone, PWM-속도 표, 배터리 조건, 가속/coast/brake의 시간·거리. 제동 확인 전 고정 safety threshold를 실차용으로 승인하지 않는다.
- 센서: 모델, 개별 주기/지연, 순차 trigger skew, timeout/간섭, 영상 capture timestamp/지연. 이 결과로 age·skew·loop gap을 설정한다.
- B1: 원본 TA 코드/드라이버 확인, 단일 actuator owner, dry-run, stop/cleanup/watchdog 검증. 이 PR은 이 파일들을 변경하지 않는다.
- B2/B3: 기존 TrackState와 SensorData를 같은 monotonic 시간축으로 전달. 실제 영상 replay로 centerline/부호/근거리 불일치 임계값을 검증하고 last_reason을 로그에 기록한다.
- J1: A1 측정 기반 실차 프로파일 및 hardware-ready 조건을 공동 검토한 별도 변경에서 활성화한다. mock 성공만으로 활성화하지 않는다.
- 현장: 바퀴를 든 제한 출력/정지 → 저속 직선·양방향 코너·센서 실패 → G1(저속 3랩 무충돌 3회 목표). 실차 검증 전 Issue #2 완료 처리/main 병합 금지.
