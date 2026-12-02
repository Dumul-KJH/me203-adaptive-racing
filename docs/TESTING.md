# 검증 및 데이터

## 다음 현장 세션 (5시간) 확보 우선순위

기본 기하/형상은 [PROJECT.md](PROJECT.md)에 갱신했다. 남은 핵심은 중립/좌우 회전반경, 최소 구동 duty, PWM-속도, PWM 0 정지거리/시간, 초음파 갱신/오류 및 실제 영상이다. 상세 시간표는 [PLAN.md](PLAN.md). B의 steering_circle.py는 기존 측정 프로그램으로 활용하되 dry-run, 배선, 출력 방향/정지 검증 후 사용. 명령 PWM과 실제 adapter duty를 구분한다. 기존 30%는 최소 구동 duty로 확정하지 않는다.

- TA racing 코드 및 팀원 기존 코드, Pi OS/Python/카메라 API/핀·배선. 기존 실행법 먼저 확인.
- 차량 폭·길이·wheelbase·전체 footprint·좌우 센서 좌표/각도, 카메라 높이/pitch/FOV; 피니언 고정, 중립/최대 steering 확인.
- 저속 직선 PWM별 거리/시간, 가속·coast/brake 거리(스마트폰 외부 영상), 좌우 원회전 반경. 무리한 최고속 시험 금지. 개발 단계 외부 계측만.
- 실제 카메라 영상(직선/좌우/급커브/조명/신호등 정지 위치), 바닥 평면 기준점과 실제 치수, 트랙 개요 사진. 자율주행 불가 시 차량을 손으로 이동해 영상 확보.
- 초음파 센서 모델 확인, 단독/순차 측정, 5–50cm 및 yaw 변화, 벽/코너, 모터 on/off, timeout/age/간섭 실측. HC-SR04라면 60ms 권장 주기 자료를 모델별 확인, 고정 180ms 전체 주기를 무조건 적용하지 않음.

## 로그 계약
현재 B runner의 race.csv는 기본 거리/status·명령·카메라 pose 등을 기록하지만 센서별 capture/delivery timestamp, 원본 영상/프레임 동기화, full TrackState와 replay 증거는 아직 확인되지 않았다. 기록 기능 보완을 #7에서 추적한다. 아래는 목표 계약이다.
logs/run_ID/{video.mp4, frames.csv, ultrasonic.csv, control.csv, events.csv, config.json, summary.json}. 공통 monotonic time, frame ID, capture time, 거리별 timestamp/status, steering/motor 명령 및 실제 adapter 출력, 추정 속도/heading/curvature(없으면 null), control latency, run mode, lap/collision/finish event, git SHA, 배터리 상태 및 트랙 조립 ID. 로깅은 비동기/유한 큐; drop 수 기록, 제어 지연 금지. 영상/로그 raw는 git 제외, 팀 내부 공유 경로 사용. 출처/권한 제한 자료 공개 금지.

## 비교 기준
동일 트랙/프로파일/배터리 조건 기록. 주행 3랩 시간, 충돌 횟수, 페널티 시간, 완주율, 최소 벽거리(센서 유효 구간), 조향 진동, latency P95/P99, sensor invalid/age, 구간 인식 오류. 타이밍 기점은 TA 확인. 3회 반복 목표, 실패한 시도도 저장. 평가 자체의 타이밍은 TA VAR.

## 테스트 순서
1. PC unit tests 및 영상 replay/mock. 2. Pi dry-run(출력 금지), 벤치에서 바퀴 들고 제한 출력/정지 검증. 3. 저속 직선 및 양방향 코너, 센서 누락/카메라 실패 시 감속/정지. 4. baseline 3랩 반복. 5. 예측 속도 A/B, 고속은 작은 단계로 올림. 6. 연습 트랙 재조립/초기 위치·heading 변화/구간 인식 실패. 7. 전체 자동 모드 및 red/green/temporary wall/finish. 평가 중 외부 입력 절대 금지.

## 안전
초음파 5V Echo GPIO 보호, 배터리/전원/드라이버 범위 확인, 피니언/브래킷 고정, 안전한 공간 확보. 벤치 테스트 외부 중단 방법 확보(공식 평가 중 사용 금지/비상시 안전 우선). 미검증 모터 구동 금지. 0 PWM과 실제 정지는 다름. 전원 차단 및 실제 제동 동작 검증. 차량 전체 footprint가 벽을 넘지 않아야 함.
