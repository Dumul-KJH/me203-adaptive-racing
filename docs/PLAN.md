# 역할 분담 및 현장 일정

현장 가용 시간: 오늘 1시간 + 3일 각 3–4시간 = 10–13시간. PC 사전 개발 시간은 별도, 길이 미확정. 실제 평가 트랙은 전날 설치; DAY3과 일치하는지는 확인 필요. 날짜보다 단계 완료 우선.

## A — 사용자 (Planning & Control)
- P0: TA racing 코드 분석/재사용, 차량 치수/조향/PWM-속도/제동 실측, PD baseline, camera heading 또는 Pure Pursuit, 센서 유효성/제동 거리 safety, mock fixture test.
- P1: 전방 곡률/거리 기반 속도, 구간별 속도/감속/조향 개선, 첫 연습 로그 기반 track memory; 출발 오차 내성. SAFE/FAST/ATTACK 검증.
- P2: 시간 남을 때 경량 sim, 파라미터 탐색, min-curvature racing line, 측정 기반 randomization. 실제 시험을 늦추면 중단. RL/MPC/정밀 SLAM 보류.

## B — 팀원 (Perception & Integration)
- P0: 거의 완성됐다고 보고된 기존 line/traffic 코드 백업 및 import(아직 검증 아님), 실제 출발 전 중앙·heading 정렬, 전체 FSM, camera/ultrasonic/actuator 공통 adapter, 데이터 logging/replay.
- P0: 실제 영상 캘리브레이션, 벽-바닥 경계 및 metric centerline, valid/timestamp; 저장 영상에 오버레이로 검증.
- P1: heading/curvature/corner distance/confidence 보강, 고속 인식 실패/지연 개선, 완전 자동 모드 전환 및 통합 시험.
- P2: optical flow, 정교한 인식 등은 필요할 때만.

## 공통
인터페이스/부호/단위/기존 코드 구조 합의, 실제 데이터와 로그 공유. A는 control/planning/simulation, B는 perception/hardware/course/logging/integration. interfaces/config 변경은 합의. 실제 actuator는 한 모듈에서만 소유. 한 차량이므로 현장 물리 테스트는 직렬, 데이터 분석/코딩은 병렬.

| 단계 | 현장 (최소 시간) | 집에서 미리 준비/후속 |
|---|---|---|
| 오늘 60분 | 0–10 기존 코드/핀/기어/역할, 10–20 치수/조향/센서 위치, 20–35 저속 PWM/제동 영상, 35–45 초음파 응답/간섭, 45–55 실장 카메라 한 바퀴 영상/바닥 기준점/코너, 55–60 파일 백업 | A: 기존 코드/fixture, B: 영상 replay/캘리브레이션. 못 끝낸 측정은 DAY1, 안전 우선 |
| DAY1 180–240분 | 0–30 준비/남은 계측, 30–90 저속 baseline/코너, 90–140 vision+control 연결, 140–180 반복 완주/로그, 추가시간 안정화 | A: PD/Pure Pursuit/safety, B: metric centerline/adapter/logger. 이후 실패 프레임 분석과 속도 제어 |
| DAY2 180–240분 | 0–20 baseline 회귀, 20–75 사전 감속, 75–125 탈출 가속/속도 탐색, 125–180 반복 기록 비교, 추가시간 구간별 개선 | A: predictive speed와 간단 구간 설정, B: 고속 vision/지연 측정/정렬, 둘이 통합 smoke test |
| DAY3 180–240분 | 0–30 정찰 로그, 30–60 구간 갱신, 60–120 구간별 전략/프로파일 검증, 최소 마지막 60분 통합 테스트, 추가시간 회귀 | A: log 기반 segment tuning, B: 전체 FSM/line/traffic 안정화. 새 기능 금지 마지막 1시간 |
| 평가 전날 (가용 시간 확인) | 실제 트랙에서 정찰 및 검증, 필요시 지도/파라미터 갱신, 전체 코스 rehearsal | 불확실한 새 기능은 끄고 검증 설정만 배포. 별도 추가 현장 시간이 확정된 것은 아님 |

## Gate
- G0: 핀/전원/드라이버/정지/센서 timeout/데이터 기록 확인. 미확인 GPIO 사용 금지.
- G1: 저속 3랩 무충돌 3회 목표. ±90° 초음파 baseline만으로 코너 실패 시 즉시 카메라 보조. 미달이면 speed optimization 금지.
- G2: 동일 조건에서 기록 개선, 충돌/완주율 악화 없음. 비교 기록 저장. 미달 시 G1 설정.
- G3: 실제 구간 인식 안정 및 fallback 확인. 불확실하면 memory off. 마지막 한 시간은 전체 자동 주행 반복 검증.
- G4: 라인/신호등/정렬/green handoff/Racing 통합. 평가 중 외부 명령 없음. 확인된 설정과 commit SHA 기록. 공식 평가 시도별 선택은 시작 전만.

## 이슈 단위 (GitHub 생성용)
- A1 P0 실측/차량 모델, A2 P0 baseline/steering/safety, A3 P1 predictive speed, A4 P1 track memory & tuning.
- B1 P0 기존 코드 import & adapters, B2 P0 camera perception, B3 P0 log/replay, B4 P0 alignment/FSM/integration.
- J1 P0 shared contract/현장 체크리스트, J2 P0 통합·최종 검증.
