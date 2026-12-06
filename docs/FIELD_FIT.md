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
  "scope": "post_s",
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

### 6. 최종 사전 준비: S자 이후 전용 전략 및 기존 주행 shadow

통합 전략 기본값은 `scope=post_s`이다. 일반 코너와 S자에서는 기존 명령을
유지한다. `all_corners`는 이전 연구 비교 전용이며 현장 shadow에는 허용하지 않는다.

기존 4개 실제 주행 기록 1,596 tick의 로컬 비교 결과: baseline 재구성본은
원래 PWM/조향 명령 1,596/1,596 일치(1e-10 허용오차).
기존 all-corner 통합은 1,173 tick 평가 후 두 기록에서 중도 정지.
post-S 전용은 1,596 tick 평가, 새 정지/기존 정지 해제 각각 0,
조향 차이 >0.05 rad 17 tick (S자 통과 7, 전체 주행 10).
이는 원래 적용 명령을 입력한 기록 재생이며 실제 새 궤적은 검증하지 않는다.
핵심 전략 파일은 GitHub blob SHA 일치; 로컬 기반 제어기/감독기 재구성본 사용.
전체 저장소 동일 HEAD의 재생 실행으로 주장하지 않는다.

조건부 마지막 코너 비교 (위치 가설을 시험 시작 시 부여):
```sh
python3 -m racing.simulation.integrated_benchmark --post-s-trial --mounted-camera --field-timeout-assumption --duration 12
```
기준 및 재조립 트랙 모두 camera unavailable로 중단, 충돌 0, 통과 0.
기존/통합 이동거리 각각 0.788/0.951m 및 0.861/0.965m.
실차 완주/구동 승인 아님.

내일 순서:
1. 검증된 SHA로 fast-forward만 하고 기존 측정 파일 및 로그 유지.
2. 다른 주행/카메라 프로그램 종료, 모터 전원 분리 가능 시 분리, 차량 정지.
   `python3 -m racing.field.strategy_dry --seconds 10`
   sensor_gate_pass=true 여부 확인. 이는 구동 승인 아님.
3. 센서 정상 후, 기존 연습 주행을 다시 수행하는 경우에만(기존 GO/안전 gate 유지)
   다음 opt-in으로 후보 전략 판단도 한 번에 기록할 수 있다.

```sh
python3 -m racing.field.experiment --resume --profile slow-08 --camera-control --camera-fixed-pitch --camera-lookahead-m 0.55 --camera-side-near-m 0.10 --record-video --video-every 2 --max-run-s 30 --strategy-shadow
```

실제 주행은 기존 baseline 제어기만 출력한다. 새 전략은 events.csv의
strategy_shadow_tick 및 summary의 strategy_shadow에 비교 결과만 기록한다.
S자 이후 전체 구간을 관찰하려면 기존 정해진 출발 위치/방향을 사용한다.
실패 시 Ctrl+C, 전원 차단 등 기존 연습 안전 절차를 따른다. 공식 평가용이 아니다.
shadow 진단의 추가 계산은 지연을 유발할 수 있으므로 Pi timing 확인 필수.
새 전략을 모터에 직접 연결하는 것은 여전히 HOLD. CI 미확인 SHA 실행 금지.

### 7. 12/05: 첫 코너 실패 및 별도 C1 한정 시험

정지 센서 gate PASS: 311 tick, camera 100%, compute p95 0.825ms, loop p95 35.11ms.
실제 기존 제어 shadow 주행 첫 코너 실패 (20261205_140851_race1, 201 control rows).
원인은 카메라 경로점의 불연속 및 부호 뒤집힘과 코너 대응의 불안정성.
새 `CoursePathGuard`는 분리된 경로 후보의 연속성, 예상 회전 부호,
독립적인 최신 관측, 최대 0.15s 기억, command yaw 기반 탈출 가설을 사용한다.
정확한 위치/실제 yaw/통과는 증명되지 않았다.

로컬 핵심 모듈과 GitHub blob 49c06dfe9424c522b30d47257c38d7ad85054568 일치.
기록 재생 201 tick: 3.120s 활성화, 활성 좌회전 중 반대 조향 11 -> 0
(0.08rad 임계, moving only), 조향 차이 >0.05rad 16 tick, 새 정지 8,
기존 정지 해제 0. 이전 4개 partial 기록은 known_start=False로 변경 0;
잘못 known_start=True를 주면 기존 S 통과 기록에서 각각 71/58 새 정지
(독립적인 전체 트랙 회귀 검증 아님). 시작 위치 가설을 강제 적용하지 않는다.
C1 한정 모드는 고정 기록에서 첫 추가 terminal 4.078s (left timeout);
실제 새로운 궤적의 결과는 알 수 없다.

```sh
python3 -m racing.field.experiment --resume --profile slow-08 --camera-control --camera-fixed-pitch --camera-lookahead-m 0.55 --camera-side-near-m 0.10 --record-video --video-every 2 --max-run-s 8 --first-corner-trial
```

이는 기존 전체 통합 전략의 LIVE HOLD를 해제하지 않는 별도 실험이다.
최신 코드 CI 성공 후, 기존 레이싱 출발 위치/방향이 맞고 트랙/배선/비상 정지
확인 및 기존 dry gate PASS인 경우에만 사용자가 GO로 1회 실행한다.
기존 안전 supervisor, 조향 제한/변화율, duty cap <=30%, 카메라 필수 유지.
실제 C1 경로 선택이 출력에 반영되며 기존 shadow와 다르다.
최대 8초, 첫 코너 탈출 후보/관측 불확실/near wall/안전 정지 시 종료.
실험 중 위험 시 즉시 Ctrl+C, 재시도 없이 로그 확인. 완료/공식 평가/고속 승인 아님.
logs의 first_corner_tick, first_corner_terminal, summary.first_corner_trial을 분석한다.
라이트/라인/공식 main 및 카메라 하드웨어는 변경하지 않는다.
