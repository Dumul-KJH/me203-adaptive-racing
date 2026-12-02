# 역할 분담 및 현장 일정

2026-12-02 갱신: 다음 현장 세션은 5시간 확보. 기존 1시간+3일(10–13시간)은 초기 계획으로 대체한다. 이후 추가 세션 시간은 미확정. 실제 평가 트랙은 전날 설치; 연습 가능 시간은 확인 필요. 단계 완료 우선.

## A — 사용자 (Planning & Control)
- P0: TA racing 코드 분석/재사용, 차량 치수/조향/PWM-속도/제동 실측, PD baseline, camera heading 또는 Pure Pursuit, 센서 유효성/제동 거리 safety, mock fixture test.
- P1: 전방 곡률/거리 기반 속도, 구간별 속도/감속/조향 개선, 첫 연습 로그 기반 track memory; 출발 오차 내성. SAFE/FAST/ATTACK 검증.
- P2: 시간 남을 때 경량 sim, 파라미터 탐색, min-curvature racing line, 측정 기반 randomization. 실제 시험을 늦추면 중단. RL/MPC/정밀 SLAM 보류.

## B — 팀원 (Perception & Integration)
- P0: 기존 line/traffic 코드 import 및 Fusion runner 구현(실차 검증 아님), 실제 출발 전 중앙·heading 정렬, 전체 FSM, camera/ultrasonic/actuator 공통 adapter, 데이터 logging/replay.
- P0: 실제 영상 캘리브레이션, 벽-바닥 경계 및 metric centerline, valid/timestamp; 저장 영상에 오버레이로 검증.
- P1: heading/curvature/corner distance/confidence 보강, 고속 인식 실패/지연 개선, 완전 자동 모드 전환 및 통합 시험.
- P2: optical flow, 정교한 인식 등은 필요할 때만.

## 공통
인터페이스/부호/단위/기존 코드 구조 합의, 실제 데이터와 로그 공유. A는 control/planning/simulation, B는 perception/hardware/course/logging/integration 및 Fusion 후보 구현. A2와 Fusion은 동일한 실측 조건에서 비교 후 하나의 제어기/단일 actuator로 통합. interfaces/config 변경은 합의. 실제 actuator는 한 모듈에서만 소유. 한 차량이므로 현장 물리 테스트는 직렬, 데이터 분석/코딩은 병렬.

## 다음 현장 세션 (5시간, 계획)

| 경과 | 작업 | 담당/완료 기준 |
|---|---|---|
| 00:00–00:15 | 배선/피니언/배터리/정지/Logger 점검 | 공동, dry-run 및 안전 확인 |
| 00:15–01:15 | 라인트레이싱 코드 수정/적색 정지/중앙·heading 정렬/녹색 전환 | B 주도, A 지원; 차체/바퀴 정지 영역 및 임시벽 규정 확인 |
| 01:15–01:35 | 중립/54°·126° 및 여유 시 72°·108° 회전반경 | A, 후륜 중심 반경과 실제 방향 기록 |
| 01:35–02:05 | 최소 구동 duty, PWM-속도/가속/PWM 0 정지거리 | A, 낮은 출력부터 안전 범위 내 2~3회 |
| 02:05–02:25 | 초음파 타이밍/오류 및 실차 카메라/트랙 자료 | 공동, 원본 영상과 센서별 시간축 기록 |
| 02:25–03:15 | 실측값 적용, Racing 직선·좌우 코너 | 공동, hardware-ready 검증 후 저속부터 |
| 03:15–04:15 | Racing 한 바퀴→3랩, 가능 시 A/B 비교 | 공동, 실패 포함 로그; 안전 기준 미충족 후보는 제외 |
| 04:15–04:50 | 전체 자동 코스 통합 | B 주도, A 지원; 외부 입력 없는 rehearsal |
| 04:50–05:00 | 영상/로그/측정값/SHA 백업 | 공동 |

필수 목표: 라인/신호등 동작, 회전반경, PWM-속도·정지거리, 초음파 갱신/실제 영상, 실제 Racing 로그. 가능하면 한 바퀴 무충돌 및 3랩 반복, 전체 자동 코스. 실패 시에도 영상과 원인을 남긴다. 시간 부족 시 고속/정밀 지도/추가 시뮬레이션보다 안전한 기본 주행과 데이터 확보 우선.

후속 세션은 실측 기반 simulator 보정·동일 조건 A/B 비교 → G1 달성 → G2 예측 속도 → G3 구간 기억/적응(선택) → G4 전체 자동 검증. 공식 평가 전 실제 조립 트랙에서 재검증한다. 마지막 검증 세션에는 최소 1시간 통합 회귀를 확보하는 것이 목표다.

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
