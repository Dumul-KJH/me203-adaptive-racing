# 통합 주행 검증과 실차 피팅 절차

## 현재 상태: OFFLINE / 실차 적용 HOLD

목표는 시뮬레이터의 랩타임 최적화가 아니라 구조적 실패 해결과 실차 반복 개선이다.
기존 라인/신호등, 하드웨어, 안전 supervisor와 slow-08 프로파일은 변경하지 않는다.
IntegratedFusion은 아직 실제 race_session에 연결되지 않았다.

### 1. PC: 구조 검증

```sh
python3 -m unittest discover -s tests -v
git diff --check
python3 -m racing.simulation.integrated_benchmark --duration 120
python3 -m racing.simulation.integrated_benchmark --duration 120 --mounted-camera
```

두 카메라 모델은 모두 합성 기하 관측이며 실제 픽셀 인식이 아니다.
기존 rear-axle surrogate와 렌즈 위치 기반 surrogate를 같은 설정으로 비교한다.
기본 front TIMEOUT은 unknown. 별도 `--field-timeout-assumption` 비교는
기존 field 가정과의 비교용일 뿐 TIMEOUT이 안전하다는 검증이 아니다.
큰 문제: 좌/우 코너, S자, 진입/탈출, 구간 오류, 센서 누락, 저속 3랩.
성공 기준은 기준 트랙 저속 3랩 모델 무충돌; 변형 환경에서는 결과와 실패 원인 기록,
고장 시 안전 정지. 센서 오류가 발생해도 항상 완주해야 한다는 조건은 아니다.
기본 시험이 실패하면 고속 최적화/실차 구동 변경 HOLD.

### 2. 이미 확보한 실제 주행 로그로 shadow 분석

```sh
python3 -m racing.simulation.integrated_replay logs/field/<run_id> --trace > shadow.jsonl
```

위 경로는 예시이며 실제 run ID로 교체한다. 기존 control.csv, command.csv,
config.json이 필요하다. 원래 적용된 명령의 시각을 사용하며 제안 명령으로
차량이 움직였다고 가정하지 않는다. 한 control 행마다 다음 control 행 전의
실제 command 행이 하나일 때만 처리한다. shadow 분석은 실제 궤적 개선 증명이 아니다.

### 3. 파라미터 피팅

```json
{
  "right_bias_m": 0.03,
  "approach_m": 0.65,
  "turn_angle_rad": 0.16,
  "turn_hold_s": 4.0,
  "confirm_frames": 2,
  "exit_front_m": 0.65
}
```

별도 로컬 파일(예: fit.json)에 저장하고 `--config fit.json`으로 shadow replay.
위 수치는 초기 가설이고 실차 최적값이 아니다. 한 번에 하나의 의미 있는 항목만
변경하고 기존 성공 구간의 회귀 및 정지 근거를 비교한다. 안전거리, 최대 PWM,
조향 하드웨어 한계는 이 설정에서 변경할 수 없다.

### 4. 실차 시험 (통합 제어기 배포 전제 미충족)

구조 검증 후에만 기존 experiment/race_session의 opt-in 통합과 dry gate를 별도 검증한다.
그 전에는 기존 slow-08만 사용 가능하며 통합 제어기가 실행된다고 주장하지 않는다.
통합 후 시험 순서: dry(모터 0) → 제한 저속 단일 랩 → 저속 3랩 → 반복 완주
→ 속도 한 단계 증가. 회귀 시 직전 검증 설정 복귀. 평가 중 외부 입력 금지.
기존 세션/실측 파일은 유지한다. 새 수동 측정은 필수 정보가 부족할 때만 요청한다.

수집 항목: 기존 영상/센서/명령/actuator/안전 정지 로그와 추가 strategy state,
direction, post_s_candidate, approach_hint, reason, 설정 스냅샷.
실차 통합 시 이 추가 항목의 기록 자체도 검증해야 한다.
모든 비교에서 충돌, 완주 랩, 최소 관측 거리, 잘못된 회전, 정지 원인을 먼저 평가하고
그 다음에 시간 비교. 로그/영상 원본은 Git에 커밋하지 않는다.

### 5. 센서 전용 정지 상태 shadow 시험 (새 명령)

```sh
python3 -m racing.field.strategy_dry --seconds 10
```

기존 slow-08 측정 파일과 카메라 보정값을 읽기만 한다. 모터/서보 객체를 열지
않으며 기존 주행기와 통합 주행기의 판단을 동일 센서 입력에서 비교한다.
명령을 실제 움직임으로 누적하지 않는다. 이때 차량은 정지 상태로 둔다.
다른 GPIO/카메라 사용 프로그램을 먼저 종료한다. 필요하면 물리적으로 모터
전원을 차단한다. 기존 측정값을 재측정하거나 GO를 입력할 필요는 없다.
기록은 logs/field/*_strategy-shadow/control.csv(detail의 baseline,
integrated, strategy), 영상 및 센서 로그와 summary.json에 남는다.
정지 시험 성공은 실제 S자 통과 또는 주행 승인과 무관하다.
이 도구의 control.csv에는 실제 command.csv 행이 없으므로 integrated_replay에
입력하지 않는다. 기존 자율주행 로그에 대해서만 integrated_replay를 사용한다.
통합 제어기의 모터 연결은 아직 HOLD.
