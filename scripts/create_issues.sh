#!/usr/bin/env bash
set -euo pipefail
repo=Dumul-KJH/me203-adaptive-racing
[ "$(gh api user --jq .login)" = Dumul-KJH ] || { echo 'Wrong account'; exit 1; }
[ "$(gh repo view "$repo" --json isPrivate --jq .isPrivate)" = true ] || { echo 'Repository must be private'; exit 1; }
[ "$(gh issue list --repo "$repo" --state all --limit 1 --json number --jq length)" = 0 ] || { echo 'Existing issues; stop to avoid duplicates'; exit 1; }
issue() { gh issue create --repo "$repo" --title "$1" --body "$2"; }
issue '[A1][P0] 차량 실측 및 모델' '담당 A. 치수, PWM/속도, 조향, 제동/피니언. docs/TESTING.md에 따라 측정 및 가정 분리.'
issue '[A2][P0] Baseline steering / safety' '담당 A. 기존 TA 코드 재사용, ultrasonic PD + vision corner assist / Pure Pursuit, age/invalid fallback. G1 목표.'
issue '[A3][P1] Predictive speed' '담당 A. 실측 제동, 코너 사전 감속/가속, 속도 상한, A/B 로그. G1 완료 후.'
issue '[A4][P1] Track memory / 반복 최적화' '담당 A. 연습 로그 구간 순서/속도/감속 설정, 불확실 시 fallback, G2 이후. 시뮬레이션은 선택.'
issue '[B1][P0] 기존 코드 import 및 hardware adapter' '담당 B. 원본 백업, 기존 실행환경, 단일 actuator, 안전 초기화. 실제 GPIO 확인 전 구동 금지.'
issue '[B2][P0] 카메라 perception' '담당 B. 실제 영상 replay, metric centerline/boundaries, timestamp/validity, 이후 heading/curvature/distance. docs/INTERFACE.md.'
issue '[B3][P0] Logger / replay' '담당 B. 영상·초음파·제어 로그 동기화, 저장 비동기, drop/age 기록. A와 fixture 공유.'
issue '[B4][P0] Line/traffic 정렬 및 FSM' '담당 B. 기존 코드 보존, 중앙/heading 정렬 후 최종 정지, green 및 임시벽 제거 확인, Racing handoff 자동화.'
issue '[J1][P0] 공통 계약 및 현장 측정' '공동. docs/INTERFACE.md 합의, coordinate sign / GPIO / driver / timestamps 확인, 오늘 1시간 측정.'
issue '[J2][P0] 전체 자동 평가 검증' '공동. G1/G2/G3/G4, 마지막 1시간 통합, SAFE/FAST/ATTACK 검증된 경우만, 원격 입력 없음. 규정 미확인 항목 확인.'
