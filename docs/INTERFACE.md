# 공통 인터페이스 v0 (제안, 팀 합의 필요)

`racing/interfaces.py`는 두 작업자의 계약이다. 내부 구현은 독립적. 기존 팀원 코드에 adapter를 붙이고 불필요한 재작성은 하지 않는다.

## 단위/좌표
- 후륜 차축 중심 원점, x 전방, y 왼쪽, m. 좌회전 yaw/steering 양수, rad. 카메라 extrinsic 및 센서 위치를 이 좌표로 기록. 좌우 경계 점열은 가까운→먼 순서. centerline은 실제 바닥 위 경로; 비어있으면 unavailable.
- heading_error_rad = 목표 경로 방향 - 차량 방향, 좌회전 양수. lateral_error_m = 목표 경로의 국소 좌측 변위(차량 기준, 목표 왼쪽 양수). 컨트롤러 내부 Frenet 정의와 혼용하지 말 것. curvature 양수 좌회전, 1/m; 코너 거리는 경로 진행거리(근사 시 명시).
- SensorData는 세 range sample을 포함. 각각 monotonic seconds capture timestamp 및 상태; 시간축은 동일 프로세스 monotonic. 영상 timestamp는 실제 capture 시점(가능한 경우). 로그는 상대시간/프레임 ID도 기록. UTC는 run metadata만.
- Range status OK, TIMEOUT, INVALID, MISSING. OK에만 유한 양의 거리. TIMEOUT은 먼 벽과 실패를 구별하지 못하는 경우 포함. 0 또는 infinity를 대체 거리로 사용 금지. age 계산/허용치는 실측 및 config. 오래된 값을 새 측정처럼 표시하지 않음.
- TrackState는 metric boundary/centerline, 선택적 heading/lateral/curvature/corner distance, confidence [0,1]. confidence는 휴리스틱이며 확률로 해석하지 않는다. 검출 실패 시 빈 배열/None, valid=False. 반환된 점의 가시 범위 밖 경로를 임의 외삽하지 않음.
- ControlCommand motor_pwm: -1..1 정규화(음수 후진), steering_rad 좌회전 양수. 실제 드라이버 명령/중립/방향/최대치/데드존은 adapter에서 실측 매핑. 0 PWM이 실제로 brake인지 coast인지 미확인; stop 동작 별도 검증. Racing 후진 기본 금지.

## 함수 계약
`perception.process(frame, captured_at_s) -> TrackState` (B)
`racing_controller.step(sensors, track, now_s) -> ControlCommand` (A, 하드웨어 접근 없음)
`actuator.apply(command)` (B, 단일 소유, safety gate 이후만)

A는 가상 TrackState/센서로 테스트 가능. B는 저장 영상으로 검증 가능. 카메라가 늦어도 제어 루프를 막지 않고 최신 유효 프레임을 참조. 초음파는 순차 trigger/timeout/간섭 실험. GPIO 방식/라이브러리는 기존 코드 확인 후 결정.

## 통합
INIT → LINE → ALIGN_AND_APPROACH → WAIT_GREEN → RACING → FINISH/SAFE_STOP.
모드 전환은 내부 센서만. 기존 B 코드에서 녹색과 전방 안전 확인 후 Racing controller reset/start, 이전 모드 모터 명령 폐기, 한 tick에 한 제어기만 명령 생성. 정렬 실패 시 규정 내 안전 정지 우선. 최종 정지 시점 이후 재정렬 가정 금지. 비정상/예외는 안전 종료, 실제 드라이버 watchdog 검증. 종료선 이후 안전한 장소에서 정지할 방법 확인. B는 기존 코드 구조를 먼저 공유하고 A와 계약 합의.

## 초기 마일스톤
B는 centerline, validity, timestamp만 먼저 제공 가능. 선택적 필드는 None. A는 없을 때 안전한 속도/제어로 fallback. 계약 변경은 PR에서 양쪽 합의 및 fixture/test 갱신 후 병합.

Sensor angle convention: the hardware sketch labels left -90°, right +90° using clockwise drawing angles. Software `config/example.json` uses mathematical yaw (left +90°, right -90°). Physical orientation is identical. Convert only once at adapter boundary.
